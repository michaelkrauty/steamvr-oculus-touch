#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 michaelkrauty
"""Build and install cv1touch for the current user, or remove managed files."""

import argparse
from contextlib import contextmanager
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import secrets
import select
import shlex
import shutil
import signal
import subprocess
import time
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
LICENSE_FILES = ("LICENSE", "NOTICE", "THIRD_PARTY_NOTICES.md", "third_party/openhmd/LICENSE", "third_party/openhmd/LICENSE-OpenCV", "third_party/openhmd/src/drv_oculus_rift/rift-sensor-camera.c", "third_party/openhmd/src/drv_oculus_rift/rift-sensor-pose.c", "third_party/licenses/nxjson-MIT.txt", "third_party/openvr/LICENSE", "third_party/openvr/PROVENANCE.md")


SONAME = "libopenhmd.so.0"
LIBRARY_ALIAS = re.compile(r"^libopenhmd\.so(?:\.\d+)*$")
BUILD_TOOLS = ("cargo", "cc", "meson", "ninja", "pkg-config")
# meson.build selects hidapi's hidraw backend on Linux.
BUILD_LIBRARIES = (("libusb-1.0",), ("libjpeg",), ("hidapi-hidraw",))
OCULUS_USB_VENDOR = "2833"
GUI_MIN_RUST = (1, 95)
# Must match gui/src/desktop.rs (`files()`).
DESKTOP_FILES = (
    "icons/hicolor/32x32/apps/cv1touch-gui.png",
    "icons/hicolor/64x64/apps/cv1touch-gui.png",
    "icons/hicolor/128x128/apps/cv1touch-gui.png",
    "applications/cv1touch-gui.desktop",
)

# Directories udev reads rules from, local administrator's first.
UDEV_RULE_DIRS = (Path("/etc/udev/rules.d"), Path("/run/udev/rules.d"), Path("/usr/lib/udev/rules.d"), Path("/lib/udev/rules.d"))

# What `cv1touch steamvr install` prints when it turned the setting on.
ENABLED_MULTIPLE_DRIVERS = "activateMultipleDrivers enabled (previous settings kept as "


def run(args, **kwargs):
    # The output is kept for the error message: each stage prints one result line.
    return subprocess.run([str(a) for a in args], check=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                          text=True, **kwargs).stdout


def parse_rustc_version(text):
    match = re.search(r"\brustc\s+(\d+)\.(\d+)(?:\.\d+)?", text)
    return (int(match.group(1)), int(match.group(2))) if match else None


def rustc_version():
    try:
        output = subprocess.check_output([os.environ.get("RUSTC", "rustc"), "--version"], text=True, stderr=subprocess.STDOUT)
    except (OSError, subprocess.CalledProcessError):
        return None
    return parse_rustc_version(output)


def xdg(name, fallback):
    # As cv1touch resolves it: a relative value is ignored.
    value = os.environ.get(name)
    return Path(value) if value and Path(value).is_absolute() else Path(os.environ.get("HOME", "")) / fallback


def desktop_paths():
    data = xdg("XDG_DATA_HOME", ".local/share")
    return [data / relative for relative in DESKTOP_FILES]


def refresh_desktop_caches():
    data = xdg("XDG_DATA_HOME", ".local/share")
    for command in (
        ["gtk-update-icon-cache", "-f", "-t", str(data / "icons/hicolor")],
        ["update-desktop-database", str(data / "applications")],
        ["kbuildsycoca6"],
    ):
        try:
            subprocess.run(command, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except OSError:
            pass


def build_problems(no_service):
    """List what building from source and starting the service would lack, before compiling."""
    # bindgen reports a missing clang itself, honouring CLANG_PATH.
    problems = [f"{tool} is not installed" for tool in BUILD_TOOLS if shutil.which(tool) is None]
    if shutil.which("pkg-config"):
        for names in BUILD_LIBRARIES:
            if all(subprocess.run(["pkg-config", "--exists", name]).returncode for name in names):
                problems.append(f"the {names[0]} development files are not installed")
    if not no_service:
        try:
            session = subprocess.run(["systemctl", "--user", "show-environment"], stdout=subprocess.DEVNULL,
                                     stderr=subprocess.DEVNULL).returncode == 0
        except OSError:
            session = False
        if not session:
            problems.append("no systemd user session is reachable; log in to a desktop session or pass --no-service")
    return problems


def tray_pids(binary, proc=Path("/proc")):
    """Tray processes of this user running the installed cv1touch-gui, matched by executable path.

    Windows started with other arguments, such as pairing or setup, are left running."""
    pids = []
    for entry in proc.iterdir():
        try:
            if entry.name.isdigit() and entry.stat().st_uid == os.geteuid():
                arguments = (entry / "cmdline").read_bytes().split(b"\0")[1:-1]
                if os.readlink(entry / "exe").removesuffix(" (deleted)") == str(binary) and arguments in ([], [b"--open"]):
                    pids.append(int(entry.name))
        except OSError:
            continue
    return pids


def process_running(name, proc=Path("/proc")):
    """Whether any user's process has this name (comm, which the kernel cuts to 15 bytes)."""
    name = name.encode()[:15]
    for entry in proc.iterdir():
        if not entry.name.isdigit():
            continue
        try:
            comm = (entry / "comm").read_bytes()
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue  # exited during the scan, or hidden by /proc's access policy
        if comm.removesuffix(b"\n") == name:
            return True
    return False


SESSION_VARIABLES = (b"DBUS_SESSION_BUS_ADDRESS", b"DISPLAY", b"WAYLAND_DISPLAY")


def same_session(pid, proc=Path("/proc")):
    """Whether the process runs in the installer's desktop session; an unreadable environment does not."""
    try:
        environ = dict(item.partition(b"=")[::2] for item in (proc / str(pid) / "environ").read_bytes().split(b"\0") if item)
    except OSError:
        return False
    return all(environ.get(name) == os.environb.get(name) for name in SESSION_VARIABLES)


def restart_tray(binary, pids, wait=5.0, settle=1.0):
    """Stop the tray running the previous binary and start the new one in a graphical session.

    Returns False, leaving the restart to the user, when the new tray cannot be confirmed running."""
    # Without a session to start the new tray in, leave the old one running.
    if not (os.environ.get("WAYLAND_DISPLAY") or os.environ.get("DISPLAY")):
        return False
    # A tray in another session cannot be relaunched from here.
    if not all(same_session(pid) for pid in pids):
        return False
    # SIGTERM ends only the tray process; setup and pairing windows run as their own processes.
    # A pidfd taken before rechecking the match keeps a reused PID from being signalled.
    handles = []
    try:
        for pid in pids:
            try:
                handles.append(os.pidfd_open(pid))
            except ProcessLookupError:
                continue
            if pid not in tray_pids(binary):
                os.close(handles.pop())
        for handle in handles:
            try:
                signal.pidfd_send_signal(handle, signal.SIGTERM)
            except ProcessLookupError:
                pass
        deadline = time.monotonic() + wait
        for handle in handles:
            # A pidfd becomes readable when its process exits.
            if not select.select([handle], [], [], max(0.0, deadline - time.monotonic()))[0]:
                return False
        # The singleton is free now; a replacement that exits at once handed off to another tray.
        tray = subprocess.Popen([str(binary)], stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                                stderr=subprocess.DEVNULL, start_new_session=True)
        try:
            tray.wait(timeout=settle)
        except subprocess.TimeoutExpired:
            return True
        return False
    except (OSError, AttributeError):
        return False
    finally:
        for handle in handles:
            os.close(handle)


def steamvr_runtime():
    # Where `cv1touch steamvr check` looks (runtime_root in src/steamvr.rs), so that a missing
    # SteamVR is found before the build rather than after it.
    if (configured := os.environ.get("CV1TOUCH_STEAMVR")) is not None:
        return Path(configured)
    try:
        runtimes = json.loads((xdg("XDG_CONFIG_HOME", ".config") / "openvr/openvrpaths.vrpath").read_text())["runtime"]
    except (OSError, ValueError, KeyError, TypeError):
        runtimes = []
    for runtime in runtimes if isinstance(runtimes, list) else []:
        if isinstance(runtime, str) and Path(runtime).is_dir():
            return Path(runtime)
    steam = os.environ.get("CV1TOUCH_STEAM_ROOT")
    return (Path(steam) if steam is not None else Path(os.environ.get("HOME", "")) / ".steam/steam") / "steamapps/common/SteamVR"


@contextmanager
def stage(header):
    print(f"{header}...", end="", flush=True)
    try:
        yield
    except BaseException:
        print(" failed", flush=True)
        raise
    print(" done", flush=True)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def sync_directory(path):
    descriptor = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(descriptor)
    finally:
        os.close(descriptor)


def atomic_copy(source, destination):
    destination.parent.mkdir(parents=True, exist_ok=True)
    fd, name = tempfile.mkstemp(prefix=".cv1touch-", dir=destination.parent)
    os.close(fd)
    try:
        shutil.copy2(source, name)
        with open(name, "rb") as staged:
            os.fsync(staged.fileno())
        os.replace(name, destination)
        sync_directory(destination.parent)
    finally:
        Path(name).unlink(missing_ok=True)


def service_text(binary):
    if any(character in str(binary) for character in ("\n", "\r")):
        raise RuntimeError("service executable path contains a line break")
    # systemd expands percent specifiers even inside a quoted ExecStart.
    executable = str(binary).replace("\\", "\\\\").replace('"', '\\"').replace("%", "%%")
    return (
        "[Unit]\nDescription=Rift CV1 Touch controller tracking\n"
        "Documentation=https://github.com/michaelkrauty/steamvr-oculus-touch\n\n"
        f'[Service]\nExecStart=:"{executable}"\n'
        "Restart=on-failure\nRestartSec=2\nRestartPreventExitStatus=2\n\n[Install]\nWantedBy=default.target\n"
    )


def native_build(target, profile):
    marker = target / profile / "cv1touch-native-dir"
    if not marker.is_file():
        raise RuntimeError(f"missing {marker}; run cargo build --release first")
    native = Path(marker.read_text().strip())
    if not native.is_dir():
        raise RuntimeError(f"native build directory no longer exists: {native}")
    return native


def artifacts(args, staging, status=None):
    if args.artifacts:
        return args.artifacts.resolve()
    metadata = json.loads(subprocess.check_output(
        ["cargo", "metadata", "--format-version=1", "--no-deps"], cwd=ROOT, text=True))
    target = args.target_dir.resolve() if args.target_dir else Path(metadata["target_directory"])
    profile = None
    if not args.no_build:
        command = ["cargo", "build", "--locked", "--release", "--bins", "--message-format=json-render-diagnostics"]
        if args.target_dir:
            command += ["--target-dir", str(args.target_dir)]
        log = target / "cv1touch-install.log"
        with stage("Building cv1touch (this takes a few minutes)"):
            log.parent.mkdir(parents=True, exist_ok=True)
            with log.open("w") as diagnostics:
                build = subprocess.run(command, cwd=ROOT, text=True, stdout=subprocess.PIPE, stderr=diagnostics)
            if build.returncode:
                raise RuntimeError(f"the build failed; the compiler's messages are in {log}")
        for line in build.stdout.splitlines():
            message = json.loads(line)
            if message.get("reason") == "compiler-artifact" and message.get("target", {}).get("name") == "cv1touchd" and message.get("executable"):
                profile = Path(message["executable"]).parent
    if profile is None:
        markers = [p for p in [target / "release/cv1touch-native-dir", *target.glob("*/release/cv1touch-native-dir")] if p.is_file()]
        if len(markers) != 1:
            raise RuntimeError("cannot select one existing release build; omit --no-build or use --artifacts")
        profile = markers[0].parent
    native = native_build(profile.parent, "release")
    for name in ("cv1touch", "cv1touchd"):
        shutil.copy2(profile / name, staging / name)
    # Stage one copy of the SONAME file and relative links for the other library names.
    shutil.copy2(native / "third_party/openhmd" / SONAME, staging / SONAME)
    for library in (native / "third_party/openhmd").glob("libopenhmd.so*"):
        if library.name != SONAME and library.is_file() and LIBRARY_ALIAS.match(library.name):
            os.symlink(SONAME, staging / library.name)
    shutil.copy2(native / "driver/driver_cv1touch.so", staging / "driver_cv1touch.so")
    shutil.copy2(ROOT / "driver/cv1touch/driver.vrdrivermanifest", staging / "driver.vrdrivermanifest")
    for name in LICENSE_FILES:
        destination = staging / name
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(ROOT / name, destination)
    stage_gui(args, staging, status=status)
    return staging


def stage_gui(args, staging, status=None):
    if getattr(args, "no_gui", False):
        return
    gui_manifest = ROOT / "gui/Cargo.toml"
    if not gui_manifest.is_file():
        return
    if not args.no_build:
        version = rustc_version()
        if version is not None and version < GUI_MIN_RUST:
            if status is not None:
                status["gui_skipped_rust"] = version
            print(
                f"Skipping cv1touch-gui: requires Rust {GUI_MIN_RUST[0]}.{GUI_MIN_RUST[1]}+ "
                f"(found {version[0]}.{version[1]}); update Rust with rustup or pass --no-gui.",
                file=sys.stderr,
            )
            return
        if args.target_dir:
            gui_target = args.target_dir.resolve()
        else:
            gui_meta = json.loads(subprocess.check_output(
                ["cargo", "metadata", "--manifest-path", str(gui_manifest), "--format-version=1", "--no-deps"],
                cwd=ROOT, text=True))
            gui_target = Path(gui_meta["target_directory"])
        command = ["cargo", "build", "--manifest-path", str(gui_manifest), "--locked", "--release",
                   "--message-format=json-render-diagnostics"]
        if args.target_dir:
            command += ["--target-dir", str(args.target_dir)]
        log = gui_target / "cv1touch-gui-install.log"
        with stage("Building cv1touch-gui (this takes a few minutes)"):
            log.parent.mkdir(parents=True, exist_ok=True)
            with log.open("w") as diagnostics:
                build = subprocess.run(command, cwd=ROOT, text=True, stdout=subprocess.PIPE, stderr=diagnostics)
            if build.returncode:
                raise RuntimeError(f"the GUI build failed; the compiler's messages are in {log}")
        executable = None
        for line in build.stdout.splitlines():
            message = json.loads(line)
            if message.get("reason") == "compiler-artifact" and message.get("target", {}).get("name") == "cv1touch-gui" and message.get("executable"):
                executable = Path(message["executable"])
        if executable is None or not executable.is_file():
            raise RuntimeError(f"the GUI build did not produce cv1touch-gui; see {log}")
        shutil.copy2(executable, staging / "cv1touch-gui")
        return
    if args.target_dir:
        gui_target = args.target_dir.resolve()
    elif os.environ.get("CARGO_TARGET_DIR"):
        gui_target = Path(os.environ["CARGO_TARGET_DIR"]).resolve()
    else:
        gui_target = ROOT / "gui/target"
    candidates = [p for p in [gui_target / "release/cv1touch-gui", *gui_target.glob("*/release/cv1touch-gui")] if p.is_file()]
    if len(candidates) == 1:
        shutil.copy2(candidates[0], staging / "cv1touch-gui")


def manifest_path(prefix):
    return prefix / "lib/cv1touch/install-manifest.json"


def read_manifest(prefix):
    path = manifest_path(prefix)
    return json.loads(path.read_text()) if path.exists() else {"files": {}}


def write_manifest(prefix, record):
    with tempfile.TemporaryDirectory(prefix="cv1touch-manifest-") as temporary:
        source = Path(temporary) / "manifest"
        source.write_text(json.dumps(record, indent=2) + "\n")
        atomic_copy(source, manifest_path(prefix))


def recover_transaction(prefix):
    transaction = prefix / ".cv1touch-transaction"
    if not transaction.exists():
        return
    if transaction.is_symlink() or transaction.stat().st_uid != os.geteuid():
        raise RuntimeError(f"unsafe transaction directory: {transaction}")
    journal = transaction / "journal.json"
    if not journal.exists():
        # No destination is changed until the complete journal is durable.
        shutil.rmtree(transaction)
        return
    entries = json.loads(journal.read_text())
    for entry in reversed(entries):
        destination = Path(entry["destination"])
        if "link" in entry:
            if (os.readlink(destination) != entry["old_link"] if destination.is_symlink() else
                    destination.exists() and digest(destination) not in (entry["old_sha256"], entry.get("new_sha256"))):
                raise RuntimeError(f"modified during upgrade, recovery retained at {transaction}: {destination}")
            if entry["old_link"] is not None:
                publish_link(lambda staged: os.symlink(entry["old_link"], staged), destination)
            elif entry["backup"] is not None:
                atomic_copy(transaction / entry["backup"], destination)
            else:
                destination.unlink(missing_ok=True)
            continue
        if destination.is_symlink():
            raise RuntimeError(f"transaction destination changed, recovery retained at {transaction}")
        current = digest(destination) if destination.exists() else None
        if current not in (entry["old_sha256"], entry["new_sha256"], None):
            raise RuntimeError(f"modified during upgrade, recovery retained at {transaction}: {destination}")
        if entry["backup"] is None:
            destination.unlink(missing_ok=True)
        else:
            atomic_copy(transaction / entry["backup"], destination)
    shutil.rmtree(transaction)
    sync_directory(prefix)


def replace_transaction(prefix, sources, links=None):
    """Replace files with sources and make links (destination to target) as one recoverable change."""
    links = links or {}
    transaction = prefix / ".cv1touch-transaction"
    transaction.mkdir(mode=0o700)
    entries = []
    for index, (destination, source) in enumerate([*sources.items(), *links.items()]):
        backup = None
        old = None
        link = destination in links
        old_link = os.readlink(destination) if link and destination.is_symlink() else None
        if old_link is None and destination.exists():
            backup = f"backup-{index}"
            shutil.copy2(destination, transaction / backup)
            with (transaction / backup).open("rb") as saved:
                os.fsync(saved.fileno())
            old = digest(destination)
        if link:
            entries.append({"destination": str(destination), "link": source, "old_link": old_link, "backup": backup,
                            "old_sha256": old, "new_sha256": digest(sources[destination.parent / source])})
            continue
        entries.append({"destination": str(destination), "backup": backup, "old_sha256": old, "new_sha256": digest(source)})
    # Recovery must never see a partially written journal as a recovery marker.
    staged_journal = transaction / "journal.json.tmp"
    with staged_journal.open("w") as journal:
        json.dump(entries, journal)
        journal.flush()
        os.fsync(journal.fileno())
    os.replace(staged_journal, transaction / "journal.json")
    sync_directory(transaction)
    sync_directory(prefix)
    try:
        for destination, source in sources.items():
            atomic_copy(source, destination)
        for destination, target in links.items():
            publish_link(lambda staged: os.link(destination.parent / target, staged), destination)
    except Exception:
        recover_transaction(prefix)
        raise
    shutil.rmtree(transaction)
    sync_directory(prefix)


def publish_link(make, destination):
    """Create a link at a fresh name beside destination with make, then move it into place."""
    staged = destination.with_name(f".cv1touch-link-{secrets.token_hex(8)}")
    make(staged)
    try:
        os.replace(staged, destination)
    finally:
        staged.unlink(missing_ok=True)
    sync_directory(destination.parent)


def owned_destination(prefix, relative):
    path = Path(relative)
    if path.is_absolute() or ".." in path.parts:
        raise RuntimeError(f"invalid managed path: {relative}")
    destination = prefix / path
    # Do not follow a parent directory outside the selected install prefix.
    if not destination.parent.resolve().is_relative_to(prefix.resolve()):
        raise RuntimeError(f"managed directory escapes install prefix: {relative}")
    return destination


def install(args):
    prefix = args.prefix.resolve()
    recover_transaction(prefix)
    previous = read_manifest(prefix)
    unit_path = xdg("XDG_CONFIG_HOME", ".config") / "systemd/user/cv1touchd.service"
    unit = service_text(prefix / "bin/cv1touchd")
    if not args.no_service and (unit_path.exists() or unit_path.is_symlink()):
        expected = previous.get("service_sha256")
        if unit_path.is_symlink() or not expected or digest(unit_path) != expected:
            raise RuntimeError(f"refusing to replace an unmanaged service: {unit_path}; use --no-service or back it up")
    # Without SteamVR (with Monado, say) everything but its driver registration installs.
    skip_steamvr = args.no_steamvr
    if not skip_steamvr and not (steamvr_runtime() / "bin/vrpathreg.sh").is_file():
        skip_steamvr = True
        print(f"SteamVR was not found at {steamvr_runtime()}, so its driver was skipped (Monado needs none). If SteamVR "
              "is installed, start it once or set CV1TOUCH_STEAMVR to its folder, then run this installer again.")
    if not skip_steamvr:
        try:
            active = process_running("vrserver")
        except OSError:
            raise RuntimeError("could not check whether SteamVR is running") from None
        if active:
            raise RuntimeError("quit SteamVR before installing; it rewrites settings when exiting")
    if not args.artifacts and not args.no_build and (problems := build_problems(args.no_service)):
        raise RuntimeError("cannot build cv1touch: " + "; ".join(problems) + "; docs/setup.md lists the packages")
    # Stage inside the prefix: /tmp may be mounted noexec, and staged binaries run before publication.
    prefix.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=".cv1touch-staging-", dir=prefix) as temporary:
        gui_status = {}
        bundle = artifacts(args, Path(temporary), status=gui_status)
        no_gui = getattr(args, "no_gui", False)
        has_gui = not no_gui and (bundle / "cv1touch-gui").is_file()
        previous_desktop = previous.get("desktop_files", {})
        with stage(f"Installing in {prefix}"):
            names = ["cv1touch", "cv1touchd", "driver_cv1touch.so", "driver.vrdrivermanifest"]
            if not (bundle / SONAME).is_file():
                raise RuntimeError(f"bundle is missing the required {SONAME} SONAME")
            links = sorted(f"lib/cv1touch/{p.name}" for p in bundle.glob("libopenhmd.so*") if p.name != SONAME and p.is_file() and LIBRARY_ALIAS.match(p.name))
            sources = {f"bin/{name}": bundle / name for name in names[:2]}
            if has_gui:
                sources["bin/cv1touch-gui"] = bundle / "cv1touch-gui"
            sources.update({f"lib/cv1touch/{name}": bundle / name for name in names[2:]})
            sources[f"lib/cv1touch/{SONAME}"] = bundle / SONAME
            sources["lib/cv1touch/install.py"] = Path(__file__).resolve()
            for name in LICENSE_FILES:
                source = bundle / name if (bundle / name).is_file() else ROOT / name
                if not source.is_file():
                    raise RuntimeError(f"bundle is missing required licensing file: {name}")
                sources[f"share/cv1touch/{name}"] = source
            for relative, source in sources.items():
                if not source.is_file():
                    raise RuntimeError(f"bundle is missing {source.name}")
                destination = owned_destination(prefix, relative)
                if destination.exists() or destination.is_symlink():
                    expected = previous["files"].get(relative)
                    if not expected or destination.is_symlink() or digest(destination) != expected:
                        raise RuntimeError(f"refusing to replace an unmanaged or modified file: {destination}; "
                                               "move it aside or delete it, then run the installer again")
            for relative in links:
                destination = owned_destination(prefix, relative)
                if destination.is_symlink():
                    owned = relative in previous.get("links", {}) and os.readlink(destination) == SONAME
                elif destination.exists():
                    owned = previous["files"].get(relative) == digest(destination)
                else:
                    owned = True
                if not owned:
                    raise RuntimeError(f"refusing to replace an unmanaged or modified file: {destination}; "
                                       "move it aside or delete it, then run the installer again")
            if has_gui:
                for path in desktop_paths():
                    if path.exists() or path.is_symlink():
                        expected = previous_desktop.get(str(path))
                        if not expected or path.is_symlink() or digest(path) != expected:
                            raise RuntimeError(f"refusing to replace an unmanaged or modified desktop file: {path}; "
                                               "move it aside, delete it, or pass --no-gui")
            # Validate the registered copy before committing any prefix/service changes. Legacy
            # adoption must compare against the trusted OLD source assets, not the upgrade payload.
            legacy_args = []
            if not skip_steamvr:
                old_assets = ("lib/cv1touch/driver_cv1touch.so", "lib/cv1touch/driver.vrdrivermanifest")
                if all(relative in previous["files"] for relative in old_assets):
                    snapshots = []
                    for index, relative in enumerate(old_assets):
                        old = owned_destination(prefix, relative)
                        if not old.is_file() or old.is_symlink() or digest(old) != previous["files"][relative]:
                            raise RuntimeError(f"untrusted previous driver asset: {old}")
                        snapshot = Path(temporary) / f"previous-driver-{index}"
                        shutil.copy2(old, snapshot)
                        snapshots.append(str(snapshot))
                    legacy_args = ["--legacy-assets", *snapshots]
                check_env = dict(os.environ)
                check_env["LD_LIBRARY_PATH"] = str(bundle) + (":" + check_env["LD_LIBRARY_PATH"] if check_env.get("LD_LIBRARY_PATH") else "")
                # --install-script: cv1touch is not installed yet, so a failure must say to run
                # this installer again, not `cv1touch steamvr install`.
                run([bundle / "cv1touch", "steamvr", "check", *legacy_args, "--install-script"], env=check_env)
            # Keep old-only payloads owned for uninstall and later bundle rollback.
            # Preserve their original digests rather than adopting local changes.
            managed = dict(previous["files"])
            managed.update({relative: digest(source) for relative, source in sources.items()})
            # Alias names are hard links to the SONAME copy: regular files that earlier releases'
            # installers also accept as their own, so rolling back keeps working.
            managed.update({relative: digest(bundle / SONAME) for relative in links})
            replacements = {owned_destination(prefix, relative): source for relative, source in sources.items()}
            if not args.no_service:
                source = Path(temporary) / "cv1touchd.service"
                source.write_text(unit)
                replacements[unit_path] = source
            record = {
                "files": managed,
                "steamvr": previous.get("steamvr", False),
                "desktop": previous.get("desktop", False),
                "desktop_files": dict(previous_desktop),
                # Symbolic links an earlier install made stay owned until replaced.
                "links": {relative: target for relative, target in previous.get("links", {}).items()
                          if relative not in links and owned_destination(prefix, relative).is_symlink()
                          and os.readlink(owned_destination(prefix, relative)) == target},
            }
            # A failed/partial CLI attempt cannot establish ownership. Keep cleanup tools
            # until a retry succeeds, including when publication after CLI success fails.
            if previous.get("steamvr_pending") or (not skip_steamvr and not record["steamvr"]):
                record["steamvr_pending"] = True
            if not args.no_service:
                record.update(service=str(unit_path), service_sha256=hashlib.sha256(unit.encode()).hexdigest())
            elif previous.get("service"):
                record.update({key: previous[key] for key in ("service", "service_sha256")})
            manifest = Path(temporary) / "install-manifest.json"
            manifest.write_text(json.dumps(record, indent=2) + "\n")
            replacements[manifest_path(prefix)] = manifest
            prefix.mkdir(parents=True, exist_ok=True)
            tray = tray_pids(prefix / "bin/cv1touch-gui") if has_gui and previous.get("files") else []
            replace_transaction(prefix, replacements, {owned_destination(prefix, relative): SONAME for relative in links})
        if not skip_steamvr:
            with stage("Registering the driver with SteamVR"):
                registered = run([prefix / "bin/cv1touch", "steamvr", "install", *legacy_args])
            # The one change to the user's own settings: say it, with where the old ones are.
            for line in registered.splitlines():
                if line.startswith(ENABLED_MULTIPLE_DRIVERS):
                    print(f"SteamVR's activateMultipleDrivers setting is now on, so that SteamVR loads cv1touch's driver "
                          f"next to the headset's. Your settings as they were are kept in {line[len(ENABLED_MULTIPLE_DRIVERS):-1]}")
            record["steamvr"] = True
            record.pop("steamvr_pending", None)
            write_manifest(prefix, record)
        if has_gui:
            backup_dir = Path(temporary) / "desktop-backup"
            desktop_backups = {}
            for index, path in enumerate(desktop_paths()):
                if str(path) in previous_desktop and path.is_file() and not path.is_symlink():
                    backup_dir.mkdir(mode=0o700, exist_ok=True)
                    saved = backup_dir / f"file-{index}"
                    shutil.copy2(path, saved)
                    desktop_backups[path] = saved
            with stage("Installing desktop entry and icons"):
                try:
                    run([prefix / "bin/cv1touch-gui", "--install-desktop"])
                    written = {
                        str(path): digest(path)
                        for path in desktop_paths()
                        if path.is_file() and not path.is_symlink()
                    }
                    merged_desktop = dict(previous_desktop)
                    merged_desktop.update(written)
                    record["desktop"] = True
                    record["desktop_files"] = merged_desktop
                    write_manifest(prefix, record)
                except BaseException:
                    # Roll back newly written or overwritten desktop files if installation or
                    # manifest publication fails, leaving prior ownership state intact.
                    for path in desktop_paths():
                        if path in desktop_backups:
                            atomic_copy(desktop_backups[path], path)
                        elif str(path) not in previous_desktop and not path.is_symlink():
                            path.unlink(missing_ok=True)
                    refresh_desktop_caches()
                    raise
    restarted = restart_tray(prefix / "bin/cv1touch-gui", tray) if tray else None
    if not args.no_service:
        with stage("Restarting the cv1touchd service" if previous.get("service") else "Starting the cv1touchd service"):
            run(["systemctl", "--user", "daemon-reload"])
            run(["systemctl", "--user", "enable", "cv1touchd.service"])
            # `enable --now` leaves an already-running daemon on the old binary.
            run(["systemctl", "--user", "restart", "cv1touchd.service"])
    unit_state = "managed" if previous.get("service") else "own" if unit_path.exists() or unit_path.is_symlink() else None
    print("\n".join(next_steps(
        prefix,
        args.no_service,
        upgrade=bool(previous.get("files")),
        unit=unit_state,
        gui=has_gui and restarted is not True,
        gui_skipped_rust=gui_status.get("gui_skipped_rust"),
    )))


def rule_lines(text):
    return {line.strip() for line in text.splitlines() if line.strip() and not line.lstrip().startswith("#")}


def udev_rule_installed(directories=UDEV_RULE_DIRS):
    # cv1touch's own rule under any file name: a rule that only mentions the vendor may be a
    # comment or cover other products.
    wanted = rule_lines((ROOT / "udev/70-cv1touch.rules").read_text())
    for directory in directories:
        for rule in Path(directory).glob("*.rules"):
            try:
                if wanted <= rule_lines(rule.read_text(errors="replace")):
                    return True
            except OSError:
                continue
    return False


def devices_usable(sysfs=Path("/sys"), dev=Path("/dev"), usable=lambda node: os.access(node, os.R_OK | os.W_OK)):
    # Whether this user can open every connected Oculus USB device and its HID nodes, and every
    # FreeTouch dongle's serial port, now, as a rule other than cv1touch's may allow. False when
    # none is connected: nothing shows it then.
    nodes = []
    for device in (sysfs / "bus/usb/devices").glob("*"):
        try:
            if (device / "idVendor").read_text().strip() == OCULUS_USB_VENDOR:
                bus, number = (int((device / name).read_text()) for name in ("busnum", "devnum"))
                nodes.append(dev / f"bus/usb/{bus:03d}/{number:03d}")
        except (OSError, ValueError):
            continue

    for hid in (sysfs / "class/hidraw").glob("hidraw*"):
        if usb_attributes(hid, "idVendor") == (OCULUS_USB_VENDOR,):
            nodes.append(dev / hid.name)
    nodes += [dev / tty.name for tty in freetouch_ttys(sysfs)]
    return bool(nodes) and all(usable(node) for node in nodes)


def usb_attributes(node, *names):
    # The attributes of the USB device a sysfs class node belongs to, or None.
    parent = (node / "device").resolve()
    while parent != parent.parent and not (parent / "idVendor").is_file():
        parent = parent.parent
    try:
        return tuple((parent / name).read_text().strip() for name in names)
    except OSError:
        return None


def freetouch_ttys(sysfs=Path("/sys")):
    # The sysfs tty entries of connected FreeTouch dongles.
    return [tty for tty in (sysfs / "class/tty").glob("ttyACM*")
            if usb_attributes(tty, "idVendor", "idProduct", "product") == ("cafe", "4001", "FreeTouch dongle")]


def dongles_unshielded(sysfs=Path("/sys"), udev_data=Path("/run/udev/data")):
    # Whether a connected FreeTouch dongle lacks ID_MM_DEVICE_IGNORE, so ModemManager may probe it
    # as a modem. False when udev's database is absent (no udev, as in a container): unknown.
    if not udev_data.is_dir():
        return False
    for tty in freetouch_ttys(sysfs):
        try:
            number = (tty / "dev").read_text().strip()
            lines = (udev_data / f"c{number}").read_text().splitlines()
        except OSError:
            lines = []
        if "E:ID_MM_DEVICE_IGNORE=1" not in lines:
            return True
    return False


def limits_installed(root=Path("/etc/systemd")):
    # a user service cannot exceed its user manager's limits, so both are needed
    return all((root / unit / "cv1touch-limits.conf").is_file()
               for unit in ("user/cv1touchd.service.d", f"system/user@{os.getuid()}.service.d"))


def next_steps(prefix, no_service, upgrade=False, unit=None, path=None, rule_dirs=UDEV_RULE_DIRS, usable=devices_usable, unshielded=dongles_unshielded, limits=limits_installed, gui=False, gui_skipped_rust=None):
    lines = [""]
    binaries = prefix / "bin"
    path = os.environ.get("PATH", "") if path is None else path
    if str(binaries) not in path.split(os.pathsep):
        lines += [f"{binaries} is not on your PATH, so your shell will not find the cv1touch command.",
                  "Add this line to ~/.bashrc (or your shell's startup file), then open a new terminal:",
                  f'  export PATH={shlex.quote(str(binaries))}:"$PATH"', ""]
    if gui_skipped_rust is not None:
        lines += [
            f"The desktop app (cv1touch-gui) was not built because Rust {GUI_MIN_RUST[0]}.{GUI_MIN_RUST[1]}+ is required "
            f"(found {gui_skipped_rust[0]}.{gui_skipped_rust[1]}). Update Rust with rustup and rerun this installer to include it.",
            "",
        ]
    exposed = unshielded()
    if udev_rule_installed(rule_dirs):
        if exposed:
            lines += ["Unplug the FreeTouch dongle and plug it back in so the udev rule applies "
                      "(or run: sudo udevadm trigger --subsystem-match=tty).", ""]
    elif exposed or not usable():
        rule = ROOT / "udev/70-cv1touch.rules"
        lines += ["cv1touch needs permission to use the headset (or FreeTouch dongle) and sensors over USB.",
                  *(["The rule also keeps ModemManager from probing the FreeTouch dongle as a modem."] if exposed else []),
                  "Run these two commands once (they ask for your password):",
                  f"  sudo install -m 0644 {shlex.quote(str(rule))} /etc/udev/rules.d/70-cv1touch.rules",
                  "  sudo udevadm control --reload-rules",
                  "Then unplug the headset, FreeTouch dongle and sensors and plug them back in.", ""]
    daemon = shlex.quote(str(binaries / "cv1touchd"))
    if no_service and unit == "own":
        lines.append(f"The installer did not change your own cv1touchd service. Make it run {daemon}, "
                     "then restart it so that this version runs: systemctl --user restart cv1touchd")
    elif no_service and unit == "managed":
        lines.append("Restart cv1touchd yourself so that the new version runs: systemctl --user restart cv1touchd")
    elif no_service and upgrade:
        lines.append(f"If cv1touchd is running, stop it (Ctrl+C in its terminal), then run {daemon} again "
                     "so that the new version runs. It keeps running in that terminal; leave the terminal open.")
    elif no_service:
        lines.append(f"Setup needs cv1touchd running. Run {daemon} in a terminal of its own; "
                     "it keeps running there, so leave that terminal open while you use cv1touch.")
    if upgrade:
        lines.append("cv1touch is updated, and your calibration and settings are kept. "
                     "If something stops working, cv1touch doctor says what is wrong.")
        if gui:
            lines.append("If cv1touch-gui is open in the system tray, quit and reopen it to use the updated desktop app.")
        return lines
    if not no_service and not limits():
        user, service = (shlex.quote(str(ROOT / "systemd" / name)) for name in ("cv1touch-user-limits.conf", "cv1touchd-limits.conf"))
        lines += ["Optional: to let cv1touchd keep its priority and memory when the computer is busy, run these two commands",
                  "once (they ask for your password), then restart the computer:",
                  f'  sudo install -D -m 0644 {user} "/etc/systemd/system/user@$(id -u).service.d/cv1touch-limits.conf"',
                  f"  sudo install -D -m 0644 {service} /etc/systemd/user/cv1touchd.service.d/cv1touch-limits.conf", ""]
    if gui:
        lines.append("Next: open cv1touch from your application menu (or run cv1touch-gui --open) to pair controllers "
                     "and run guided setup. You can also run cv1touch setup or cv1touch doctor from the terminal.")
        return lines
    lines.append("Next: run cv1touch setup, which walks you through calibration. "
                 "If something stops working later, cv1touch doctor says what is wrong.")
    return lines


def uninstall(args):
    prefix = args.prefix.resolve()
    recover_transaction(prefix)
    manifest = manifest_path(prefix)
    if not manifest.exists():
        raise RuntimeError(f"no managed installation at {prefix}")
    record = read_manifest(prefix)
    if record.get("steamvr_pending"):
        raise RuntimeError("SteamVR registration ownership is unresolved; installation unchanged; "
                           "retry this installer without --no-steamvr before uninstalling")
    managed_dirs = {owned_destination(prefix, relative).parent for relative in [*record["files"], *record.get("links", {})]}
    owns_gui = "bin/cv1touch-gui" in record["files"]
    skipped = []
    if record.get("service") and args.no_service:
        skipped.append("--no-service")
    if record.get("steamvr") and args.no_steamvr:
        skipped.append("--no-steamvr")
    if record.get("desktop") and getattr(args, "no_gui", False):
        skipped.append("--no-gui")
    if skipped:
        raise RuntimeError(f"managed integrations remain; installation unchanged; omit {' and '.join(skipped)} to uninstall")
    if record.get("desktop") and not getattr(args, "no_gui", False):
        kept_desktop = {}
        for raw_path, expected in record.get("desktop_files", {}).items():
            path = Path(raw_path)
            if path.is_symlink() or (path.exists() and digest(path) != expected):
                kept_desktop[raw_path] = expected
                print(f"Keeping modified desktop file: {path}", file=sys.stderr)
            else:
                path.unlink(missing_ok=True)
        refresh_desktop_caches()
        if kept_desktop:
            record["desktop_files"] = kept_desktop
            write_manifest(prefix, record)
            raise RuntimeError("modified desktop files remain; installation manifest retained")
        record["desktop"] = False
        record.pop("desktop_files", None)
        write_manifest(prefix, record)
    if record.get("steamvr") and not args.no_steamvr:
        run([prefix / "bin/cv1touch", "steamvr", "uninstall"])
        record["steamvr"] = False
        write_manifest(prefix, record)
    if record.get("service") and not args.no_service:
        run(["systemctl", "--user", "disable", "--now", "cv1touchd.service"])
        unit = Path(record["service"])
        if unit.is_file() and not unit.is_symlink() and digest(unit) == record["service_sha256"]:
            unit.unlink()
        elif unit.exists():
            raise RuntimeError(f"service changed since installation, keeping it: {unit}")
        run(["systemctl", "--user", "daemon-reload"])
        record.pop("service", None)
        record.pop("service_sha256", None)
        write_manifest(prefix, record)
    for relative, target in record.get("links", {}).items():
        path = owned_destination(prefix, relative)
        if path.is_symlink() and os.readlink(path) == target:
            path.unlink()
    kept = {}
    for relative, expected in record["files"].items():
        path = owned_destination(prefix, relative)
        if path.is_symlink() or (path.exists() and digest(path) != expected):
            kept[relative] = expected
            print(f"Keeping modified file: {path}", file=sys.stderr)
        else:
            path.unlink(missing_ok=True)
    # The desktop app writes this entry when its start-at-login setting is on; remove it only if it starts the
    # desktop app this uninstall just removed, before a retained file can end the uninstall.
    autostart = xdg("XDG_CONFIG_HOME", ".config") / "autostart/cv1touch-gui.desktop"
    if owns_gui and "bin/cv1touch-gui" not in kept and autostart.is_file() and not autostart.is_symlink():
        try:
            entry = autostart.read_text().splitlines()
        except (OSError, UnicodeDecodeError) as error:
            print(f"warning: left {autostart} in place: {error}", file=sys.stderr)
            entry = []
        if f"Exec={exec_arg(prefix / 'bin/cv1touch-gui')}" in entry:
            autostart.unlink()
    if kept:
        record["files"] = kept
        write_manifest(prefix, record)
        raise RuntimeError("modified files remain; installation manifest retained")
    manifest.unlink()
    remove_empty(managed_dirs, prefix)
    print(f"cv1touch is removed. Your calibration and settings are kept in {xdg('XDG_CONFIG_HOME', '.config') / 'cv1touch'} "
          f"and your recordings in {xdg('XDG_STATE_HOME', '.local/state') / 'cv1touch'} (delete those folders to remove "
          "them too). If you installed the udev rule, it stays in /etc/udev/rules.d.")


def exec_arg(path):
    """path as one argument of a desktop entry's Exec key, escaped the way the desktop app writes it."""
    text = str(path)
    if not all(c.isascii() and (c.isalnum() or c in "/._-+") for c in text):
        text = '"' + "".join("\\" + c if c in '"`$\\' else c for c in text) + '"'
    return text.replace("\\", "\\\\").replace("%", "%%")


def remove_empty(directories, stop):
    """Remove each of directories and then its parents below stop, while they are empty."""
    for directory in sorted(directories, key=lambda path: len(path.parts), reverse=True):
        while directory != stop and directory.is_relative_to(stop) and not directory.is_symlink():
            try:
                directory.rmdir()
            except OSError:
                break
            directory = directory.parent


@contextmanager
def install_lock(prefix):
    """Hold the prefix's installation lock, yielding its path."""
    path = prefix / ".cv1touch-install.lock"
    while True:
        descriptor = os.open(path, os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
        with os.fdopen(descriptor, "r+") as lock:
            held = os.fstat(lock.fileno())
            if held.st_uid != os.geteuid():
                raise RuntimeError("installation lock is not owned by this user")
            fcntl.flock(lock, fcntl.LOCK_EX)
            # An uninstall may have removed the file while this process waited: lock the current one.
            try:
                current = os.stat(path, follow_symlinks=False)
            except FileNotFoundError:
                continue
            if (current.st_dev, current.st_ino) != (held.st_dev, held.st_ino):
                continue
            yield path
            return


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--prefix", type=Path, default=Path.home() / ".local")
    parser.add_argument("--no-build", action="store_true", help="install an existing release build")
    parser.add_argument("--target-dir", type=Path, help="Cargo target directory")
    parser.add_argument("--artifacts", type=Path, help="install a prepared flat bundle instead of building")
    parser.add_argument("--no-service", action="store_true", help="do not manage a systemd user service")
    parser.add_argument("--no-steamvr", action="store_true", help="do not register/unregister the SteamVR driver")
    parser.add_argument("--no-gui", action="store_true", help="do not build or install the desktop app (cv1touch-gui)")
    parser.add_argument("--uninstall", action="store_true", help="remove files owned by this installer")
    args = parser.parse_args()
    try:
        prefix = args.prefix.resolve()
        prefix.mkdir(parents=True, exist_ok=True)
        with install_lock(prefix) as lock:
            (uninstall if args.uninstall else install)(args)
            if args.uninstall:
                # A completed uninstall leaves nothing of its own in the prefix.
                lock.unlink()
    except subprocess.CalledProcessError as error:
        # The command's own output says what went wrong; its exit status does not.
        print(error.output.rstrip() if error.output else f"cv1touch install: {error}", file=sys.stderr)
        return 1
    except (OSError, ValueError, RuntimeError) as error:
        print(f"cv1touch install: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
