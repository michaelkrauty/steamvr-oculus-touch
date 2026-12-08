"""Exercise the real installer with isolated files and no desktop/device effects."""

from contextlib import contextmanager, redirect_stderr
import errno
import hashlib
import importlib.util
import io
import json
import os
from pathlib import Path
import shlex
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

SCRIPT = Path(__file__).resolve().parents[1] / "scripts/install.py"
SPEC = importlib.util.spec_from_file_location("cv1touch_install", SCRIPT)
INSTALLER = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(INSTALLER)


FAKE_INTEGRATION = r'''
import json
import os
from pathlib import Path
import shutil
import sys
root = Path(os.environ["FAKE_ROOT"])
name, args = Path(sys.argv[0]).name, sys.argv[1:]
with (root / "calls").open("a") as log:
    log.write(json.dumps([name, *args]) + "\n")
if name == "pgrep":
    sys.exit(1)
if name == "systemctl":
    if "enable" in args:
        (root / "enabled").write_text("enabled")
    if "disable" in args:
        (root / "enabled").unlink()
    # a daemon starts on restart, and on enable --now only when none runs
    running = root / "running"
    if "restart" in args or ("--now" in args and "enable" in args and not running.exists()):
        with running.open("a") as starts:
            starts.write("started\n")
    sys.exit(0)
assert name == "cv1touch" and args[0] == "steamvr", sys.argv
driver = root / "registered-driver"
if args[1] == "install":
    driver.mkdir()
    (driver / "driver_cv1touch.so").write_bytes(b"independent driver copy")
    (driver / ".cv1touch-owned.json").write_text("fake independent ownership record")
    (root / "registration").write_text(str(driver))
    if os.environ.get("FAKE_ENABLED"):
        print(f"activateMultipleDrivers enabled (previous settings kept as {os.environ['FAKE_ENABLED']})")
    else:
        print("activateMultipleDrivers already enabled")
elif args[1] == "uninstall":
    shutil.rmtree(driver)
    (root / "registration").unlink()
else:
    assert args[1] == "check", sys.argv
    if os.environ.get("FAKE_CHECK_ERROR"):
        sys.exit(os.environ["FAKE_CHECK_ERROR"])
'''

FAKE_CARGO = r'''
import json
import os
import sys
if sys.argv[1] == "metadata":
    print(json.dumps({"target_directory": os.environ["FAKE_TARGET"]}))
    sys.exit(0)
print("error: could not find system library 'libusb-1.0'", file=sys.stderr)
sys.exit(101)
'''


class InstallTests(unittest.TestCase):
    def test_registration_publication_failure_retains_cleanup_and_retry(self):
        args = mock.Mock(prefix=self.prefix, artifacts=self.bundle, no_build=True,
                         no_service=True, no_steamvr=False)
        registration = self.root / "registration"
        driver = self.root / "independent-driver"
        calls = []

        def integration(command, **kwargs):
            action = command[2]
            calls.append(action)
            if action == "install":
                registration.write_text(str(driver))
                driver.write_text("independent driver")
            elif action == "uninstall":
                registration.unlink()
                driver.unlink()
            return ""

        original = INSTALLER.atomic_copy

        def fail_publication(source, destination):
            if destination == INSTALLER.manifest_path(self.prefix) and registration.exists():
                raise OSError(errno.ENOSPC, "injected ownership publication failure")
            return original(source, destination)

        with mock.patch.dict(os.environ, self.env), \
                mock.patch.object(INSTALLER, "run", side_effect=integration), \
                mock.patch.object(INSTALLER.subprocess, "run", return_value=mock.Mock(returncode=1)):
            with mock.patch.object(INSTALLER, "atomic_copy", side_effect=fail_publication):
                with self.assertRaises(OSError) as raised:
                    INSTALLER.install(args)
            self.assertEqual(raised.exception.errno, errno.ENOSPC)
            self.assertFalse(INSTALLER.read_manifest(self.prefix)["steamvr"])
            self.assertFalse((self.prefix / ".cv1touch-transaction").exists())
            INSTALLER.recover_transaction(self.prefix)
            before = {p: p.read_bytes() for p in self.prefix.rglob("*") if p.is_file()}
            for skip in (False, True):
                args.no_steamvr = skip
                with self.assertRaisesRegex(RuntimeError, "retry.*install"):
                    INSTALLER.uninstall(args)
                self.assertEqual(before, {p: p.read_bytes() for p in self.prefix.rglob("*") if p.is_file()})
                self.assertTrue(registration.exists())
                self.assertTrue(driver.exists())
            args.no_steamvr = False
            INSTALLER.install(args)
            self.assertTrue(INSTALLER.read_manifest(self.prefix)["steamvr"])
            self.assertNotIn("steamvr_pending", INSTALLER.read_manifest(self.prefix))
            INSTALLER.uninstall(args)
        self.assertEqual(calls, ["check", "install", "check", "install", "uninstall"])
        self.assertFalse(registration.exists())
        self.assertFalse(driver.exists())
        self.assertFalse((self.prefix / "bin/cv1touch").exists())

    def test_failed_registration_does_not_claim_or_remove_unrelated_integration(self):
        # The CLI may fail before mutation, after partial registration, or while
        # updating a standalone integration. None proves installer ownership.
        for state in ("absent", "partial", "standalone"):
            with self.subTest(state=state), tempfile.TemporaryDirectory(dir=self.root) as temporary:
                prefix = Path(temporary) / "prefix"
                registration = Path(temporary) / "registration"
                if state == "standalone":
                    registration.write_text("standalone driver")
                args = mock.Mock(prefix=prefix, artifacts=self.bundle, no_build=True,
                                 no_service=True, no_steamvr=False)
                calls = []

                def integration(command, **kwargs):
                    action = command[2]
                    calls.append(action)
                    if action == "install":
                        if state == "partial":
                            registration.write_text("partial driver")
                        raise subprocess.CalledProcessError(1, command)

                with mock.patch.dict(os.environ, self.env), \
                        mock.patch.object(INSTALLER, "run", side_effect=integration), \
                        mock.patch.object(INSTALLER.subprocess, "run", return_value=mock.Mock(returncode=1)):
                    with self.assertRaises(subprocess.CalledProcessError):
                        INSTALLER.install(args)
                    record = INSTALLER.read_manifest(prefix)
                    self.assertFalse(record["steamvr"])
                    self.assertTrue(record["steamvr_pending"])
                    # A file-only retry must not forget unresolved integration state.
                    args.no_steamvr = True
                    INSTALLER.install(args)
                    self.assertTrue(INSTALLER.read_manifest(prefix)["steamvr_pending"])
                    with self.assertRaisesRegex(RuntimeError, "retry.*install"):
                        INSTALLER.uninstall(args)
                self.assertEqual(calls, ["check", "install"])
                self.assertTrue((prefix / "bin/cv1touch").exists())
                self.assertEqual(registration.exists(), state != "absent")
                if state == "standalone":
                    self.assertEqual(registration.read_text(), "standalone driver")

    def test_owned_registration_upgrade_failure_keeps_uninstall_available(self):
        args = mock.Mock(prefix=self.prefix, artifacts=self.bundle, no_build=True,
                         no_service=True, no_steamvr=False)
        for failure in ("cli", "publication"):
            with self.subTest(failure=failure), mock.patch.dict(os.environ, self.env), \
                    mock.patch.object(INSTALLER, "run", return_value="") as run, \
                    mock.patch.object(INSTALLER.subprocess, "run", return_value=mock.Mock(returncode=1)):
                INSTALLER.install(args)
                self.assertTrue(INSTALLER.read_manifest(self.prefix)["steamvr"])
                if failure == "cli":
                    def fail_install(command, **kwargs):
                        if command[2] == "install":
                            raise subprocess.CalledProcessError(1, command)
                    run.side_effect = fail_install
                    with self.assertRaises(subprocess.CalledProcessError):
                        INSTALLER.install(args)
                    run.side_effect = None
                else:
                    with mock.patch.object(INSTALLER, "write_manifest", side_effect=OSError(errno.ENOSPC, "injected")):
                        with self.assertRaises(OSError):
                            INSTALLER.install(args)
                record = INSTALLER.read_manifest(self.prefix)
                self.assertTrue(record["steamvr"])
                self.assertNotIn("steamvr_pending", record)
                INSTALLER.uninstall(args)
                self.assertEqual(run.call_args.args[0][1:], ["steamvr", "uninstall"])

    def test_installed_service_matches_the_checked_in_restart_policy(self):
        template = (INSTALLER.ROOT / "systemd/cv1touchd.service").read_text()
        binary = Path('/example path/cv1touchd')
        service = INSTALLER.service_text(binary)
        self.assertEqual(service, template.replace('ExecStart=%h/.local/bin/cv1touchd', 'ExecStart=:"/example path/cv1touchd"'))
        self.assertIn('ExecStart=:"/example path/cv1touchd"\n', service)
        self.assertIn("Restart=on-failure\nRestartSec=2\nRestartPreventExitStatus=2\n", service)
        self.assertNotIn("StartLimit", service)

    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix="cv1touch-install-test-")
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.bundle = self.root / "bundle"
        self.bundle.mkdir()
        for name in ("cv1touch", "cv1touchd", "libopenhmd.so", "libopenhmd.so.0", "driver_cv1touch.so", "driver.vrdrivermanifest"):
            (self.bundle / name).write_bytes(f"fake-{name}".encode())
        self.prefix = self.root / "prefix with spaces"
        steamvr = self.root / "SteamVR"
        (steamvr / "bin").mkdir(parents=True)
        (steamvr / "bin/vrpathreg.sh").write_text("#!/bin/sh\n")
        self.env = dict(os.environ, HOME=str(self.root), XDG_CONFIG_HOME=str(self.root / "config"),
                        CV1TOUCH_STEAMVR=str(steamvr))
        for name in ("XDG_STATE_HOME", "CV1TOUCH_STEAM_ROOT"):
            self.env.pop(name, None)

    def test_opencv_notices_are_staged_and_installed(self):
        target = self.root / "target"
        release = target / "release"
        native = self.root / "native"
        (native / "third_party/openhmd").mkdir(parents=True)
        (native / "driver").mkdir()
        release.mkdir(parents=True)
        (release / "cv1touch-native-dir").write_text(str(native))
        for name in ("cv1touch", "cv1touchd"):
            (release / name).write_bytes(b"binary")
        (native / "third_party/openhmd/libopenhmd.so.0").write_bytes(b"library")
        (native / "driver/driver_cv1touch.so").write_bytes(b"driver")
        staging = self.root / "staging"
        staging.mkdir()
        args = mock.Mock(artifacts=None, no_build=True, target_dir=target)
        with mock.patch.object(INSTALLER.subprocess, "check_output", return_value=json.dumps({"target_directory": str(target)})):
            INSTALLER.artifacts(args, staging)
        names = ("third_party/openhmd/LICENSE-OpenCV",
                 "third_party/openhmd/src/drv_oculus_rift/rift-sensor-camera.c",
                 "third_party/openhmd/src/drv_oculus_rift/rift-sensor-pose.c")
        for name in names:
            self.assertEqual((staging / name).read_bytes(), (INSTALLER.ROOT / name).read_bytes())
        self.bundle = staging
        result = self.invoke()
        self.assertEqual(result.returncode, 0, result.stderr)
        for name in names:
            self.assertEqual((self.prefix / "share/cv1touch" / name).read_bytes(), (staging / name).read_bytes())

    def invoke(self, *args, service=False, steamvr=False):
        command = [sys.executable, str(SCRIPT), "--prefix", str(self.prefix), "--artifacts", str(self.bundle)]
        if not steamvr:
            command.append("--no-steamvr")
        if not service:
            command.append("--no-service")
        return subprocess.run(command + list(args), env=self.env, capture_output=True, text=True)

    def fake_integrations(self):
        fakebin = self.root / "fakebin"
        fakebin.mkdir()
        for path in (self.bundle / "cv1touch", fakebin / "pgrep", fakebin / "systemctl"):
            path.write_text(f"#!{sys.executable}\n" + FAKE_INTEGRATION)
            path.chmod(0o755)
        self.env.update(FAKE_ROOT=str(self.root), PATH=str(fakebin))

    def assert_skip_refused(self, *flags):
        self.fake_integrations()
        installed = self.invoke(service=True, steamvr=True)
        self.assertEqual(installed.returncode, 0, installed.stderr)
        manifest = self.prefix / "lib/cv1touch/install-manifest.json"
        record = json.loads(manifest.read_text())
        unit = Path(record["service"])
        self.assertIn(str(self.prefix / "bin/cv1touchd"), unit.read_text())
        self.assertTrue(record["steamvr"])
        self.assertTrue((self.root / "enabled").exists())
        self.assertTrue((self.root / "registration").exists())

        def snapshot():
            return {str(path.relative_to(self.root)): (path.read_bytes(), path.stat().st_mode)
                    for path in self.root.rglob("*") if path.is_file()}

        before = snapshot()
        result = self.invoke("--uninstall", *flags, service=True, steamvr=True)
        after = snapshot()
        self.assertEqual(result.returncode, 1, result.stderr)
        for flag in flags:
            self.assertIn(flag, result.stderr)
        self.assertIn("unchanged", result.stderr)
        self.assertIn("omit", result.stderr)
        # Includes payload, manifest bytes, unit, enablement, registration,
        # independent fake driver ownership, and the integration command log.
        self.assertEqual(after, before)

        retry = self.invoke("--uninstall", service=True, steamvr=True)
        self.assertEqual(retry.returncode, 0, retry.stderr)
        self.assertFalse(manifest.exists())
        for relative in record["files"]:
            self.assertFalse((self.prefix / relative).exists(), relative)
        for path in (unit, self.root / "enabled", self.root / "registration", self.root / "registered-driver"):
            self.assertFalse(path.exists(), str(path))

    def test_install_says_when_it_turned_on_multiple_drivers(self):
        # the fake CLI prints what the real one does: the installer reads that line
        self.assertIn(INSTALLER.ENABLED_MULTIPLE_DRIVERS + "{})", (INSTALLER.ROOT / "src/bin/cv1touch.rs").read_text())
        self.fake_integrations()
        kept = str(self.root / "steamvr.vrsettings.bak")
        for enabled, expected in (("", False), (kept, True)):
            with self.subTest(enabled=bool(enabled)):
                self.env["FAKE_ENABLED"] = enabled
                result = self.invoke(steamvr=True)
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertEqual("activateMultipleDrivers setting is now on" in result.stdout, expected, result.stdout)
                self.assertEqual(f"as they were are kept in {kept}\n" in result.stdout, expected, result.stdout)
                self.assertNotIn("already enabled", result.stdout)
                self.assertEqual(self.invoke("--uninstall", steamvr=True).returncode, 0)

    def test_uninstall_refuses_skipping_recorded_service(self):
        self.assert_skip_refused("--no-service")

    def test_uninstall_refuses_skipping_recorded_steamvr(self):
        self.assert_skip_refused("--no-steamvr")

    def test_uninstall_refuses_skipping_both_recorded_integrations(self):
        self.assert_skip_refused("--no-service", "--no-steamvr")

    def test_uninstall_allows_skip_flags_without_recorded_integrations(self):
        self.fake_integrations()
        for flags in (("--no-service",), ("--no-steamvr",), ("--no-service", "--no-steamvr")):
            with self.subTest(flags=flags):
                installed = self.invoke()
                self.assertEqual(installed.returncode, 0, installed.stderr)
                manifest = self.prefix / "lib/cv1touch/install-manifest.json"
                record = json.loads(manifest.read_text())
                self.assertFalse(record.get("service"))
                self.assertFalse(record.get("steamvr"))
                result = self.invoke("--uninstall", *flags, service=True, steamvr=True)
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertFalse(manifest.exists())
                for relative in record["files"]:
                    self.assertFalse((self.prefix / relative).exists(), relative)
                self.assertFalse((self.root / "calls").exists())

    def test_install_upgrade_and_remove_preserves_user_data(self):
        data = self.root / "config/cv1touch/calibration.json"
        data.parent.mkdir(parents=True)
        data.write_text("personal calibration")
        self.assertEqual(self.invoke().returncode, 0)
        self.assertEqual((self.prefix / "bin/cv1touch").read_bytes(), b"fake-cv1touch")
        (self.bundle / "cv1touch").write_bytes(b"upgraded")
        result = self.invoke()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual((self.prefix / "bin/cv1touch").read_bytes(), b"upgraded")
        removed = self.invoke("--uninstall")
        self.assertEqual(removed.returncode, 0, removed.stderr)
        self.assertEqual(removed.stdout, f"cv1touch is removed. Your calibration and settings are kept in {data.parent} and your "
                         f"recordings in {self.root / '.local/state/cv1touch'} (delete those folders to remove them too). "
                         "If you installed the udev rule, it stays in /etc/udev/rules.d.\n")
        self.assertFalse((self.prefix / "bin/cv1touch").exists())
        self.assertEqual(data.read_text(), "personal calibration")

    def test_missing_steamvr_stops_before_the_build(self):
        fakebin = self.root / "fakebin"
        fakebin.mkdir()
        for name in ("cargo", "pgrep"):
            (fakebin / name).write_text(f"#!{sys.executable}\n" + FAKE_INTEGRATION)
            (fakebin / name).chmod(0o755)
        self.env.pop("CV1TOUCH_STEAMVR")
        self.env.update(PATH=str(fakebin), FAKE_ROOT=str(self.root))
        command = [sys.executable, str(SCRIPT), "--prefix", str(self.prefix), "--no-service"]
        result = subprocess.run(command, env=self.env, capture_output=True, text=True)
        self.assertEqual(result.returncode, 1)
        self.assertEqual(result.stdout, "")
        usual = self.root / ".steam/steam/steamapps/common/SteamVR"
        self.assertIn(f"SteamVR was not found at {usual}: install it from Steam; if it is installed, start it once", result.stderr)
        self.assertIn("run python3 scripts/install.py again", result.stderr)
        calls = [json.loads(line)[0] for line in (self.root / "calls").read_text().splitlines()]
        self.assertEqual(calls, ["pgrep"])
        self.assertFalse((self.prefix / "bin").exists())

    def test_steamvr_is_looked_for_where_cv1touch_looks(self):
        library = self.root / "library/SteamVR"
        (library / "bin").mkdir(parents=True)
        registry = self.root / "config/openvr/openvrpaths.vrpath"
        registry.parent.mkdir(parents=True)
        registry.write_text(json.dumps({"runtime": [str(self.root / "gone"), str(library)]}))
        env = dict(self.env)
        env.pop("CV1TOUCH_STEAMVR")
        with mock.patch.dict(os.environ, env, clear=True):
            self.assertEqual(INSTALLER.steamvr_runtime(), library)
            registry.write_text("{}")
            self.assertEqual(INSTALLER.steamvr_runtime(), self.root / ".steam/steam/steamapps/common/SteamVR")
            os.environ["CV1TOUCH_STEAM_ROOT"] = str(self.root / "steam")
            self.assertEqual(INSTALLER.steamvr_runtime(), self.root / "steam/steamapps/common/SteamVR")
            os.environ["CV1TOUCH_STEAMVR"] = str(library)
            self.assertEqual(INSTALLER.steamvr_runtime(), library)

    def test_conflicting_file_is_not_overwritten(self):
        path = self.prefix / "bin/cv1touch"
        path.parent.mkdir(parents=True)
        path.write_text("another program")
        result = self.invoke()
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(path.read_text(), "another program")
        self.assertFalse((self.prefix / "bin/cv1touchd").exists())
        self.assertIn("failed", result.stdout)
        self.assertIn("move it aside or delete it, then run the installer again", result.stderr)

    def test_build_failure_names_its_log_instead_of_streaming_it(self):
        fakebin = self.root / "fakebin"
        fakebin.mkdir()
        cargo = fakebin / "cargo"
        cargo.write_text(f"#!{sys.executable}\n" + FAKE_CARGO)
        cargo.chmod(0o755)
        target = self.root / "target"
        self.env.update(PATH=str(fakebin), FAKE_TARGET=str(target))
        command = [sys.executable, str(SCRIPT), "--prefix", str(self.prefix), "--no-steamvr", "--no-service"]
        result = subprocess.run(command, env=self.env, capture_output=True, text=True)
        self.assertEqual(result.returncode, 1)
        self.assertEqual(result.stdout, "Building cv1touch (this takes a few minutes)... failed\n")
        log = target / "cv1touch-install.log"
        self.assertIn(str(log), result.stderr)
        self.assertNotIn("libusb", result.stderr)
        self.assertIn("could not find system library 'libusb-1.0'", log.read_text())
        self.assertFalse(self.prefix.joinpath("bin").exists())

    def test_one_line_per_stage_and_failure_shows_the_reason(self):
        self.fake_integrations()
        installed = self.invoke(service=True, steamvr=True)
        self.assertEqual(installed.returncode, 0, installed.stderr)
        self.assertEqual(installed.stdout.splitlines()[:3], [
            f"Installing in {self.prefix}... done",
            "Registering the driver with SteamVR... done",
            "Starting the cv1touchd service... done"])
        self.assertEqual(installed.stderr, "")
        self.env["FAKE_CHECK_ERROR"] = "cv1touch: SteamVR was not found"
        failed = self.invoke(service=True, steamvr=True)
        self.assertEqual(failed.returncode, 1)
        self.assertEqual(failed.stdout, f"Installing in {self.prefix}... failed\n")
        self.assertEqual(failed.stderr, "cv1touch: SteamVR was not found\n")

    def test_upgrade_runs_the_new_daemon_and_says_setup_is_kept(self):
        self.fake_integrations()
        first = self.invoke(service=True)
        self.assertEqual(first.returncode, 0, first.stderr)
        self.assertIn("Next: run cv1touch setup", first.stdout)
        self.assertIn("Starting the cv1touchd service... done", first.stdout)
        upgraded = self.invoke(service=True)
        self.assertEqual(upgraded.returncode, 0, upgraded.stderr)
        # the daemon that was running is replaced by one from the new files
        self.assertEqual((self.root / "running").read_text(), "started\n" * 2)
        self.assertIn("Restarting the cv1touchd service... done", upgraded.stdout)
        self.assertNotIn("cv1touch setup", upgraded.stdout)
        self.assertIn("cv1touch is updated, and your calibration and settings are kept.", upgraded.stdout)
        self.assertIn("cv1touch doctor", upgraded.stdout)
        manual = self.invoke()
        self.assertEqual(manual.returncode, 0, manual.stderr)
        self.assertIn("Restart cv1touchd yourself so that the new version runs: systemctl --user restart cv1touchd",
                      manual.stdout)
        self.assertNotIn("Start it yourself", manual.stdout)

    def test_no_service_gives_systemctl_only_for_a_service_that_exists(self):
        daemon = shlex.quote(str(self.prefix / "bin/cv1touchd"))
        # never had the service: no unit file, so run the daemon directly
        first = self.invoke()
        self.assertEqual(first.returncode, 0, first.stderr)
        self.assertIn(f"Setup needs cv1touchd running. Run {daemon} in a terminal of its own; "
                      "it keeps running there, so leave that terminal open while you use cv1touch.", first.stdout)
        self.assertNotIn("systemctl", first.stdout)
        upgraded = self.invoke()
        self.assertEqual(upgraded.returncode, 0, upgraded.stderr)
        self.assertIn(f"If cv1touchd is running, stop it (Ctrl+C in its terminal), then run {daemon} again", upgraded.stdout)
        self.assertNotIn("systemctl", upgraded.stdout)
        # a cv1touchd.service of the user's own, which the installer refuses to replace without --no-service
        unit = Path(self.env["XDG_CONFIG_HOME"]) / "systemd/user/cv1touchd.service"
        unit.parent.mkdir(parents=True)
        unit.write_text("[Service]\nExecStart=/opt/cv1touchd\n")
        refused = self.invoke(service=True)
        self.assertIn("use --no-service", refused.stderr)
        own = self.invoke()
        self.assertEqual(own.returncode, 0, own.stderr)
        self.assertIn(f"The installer did not change your own cv1touchd service. Make it run {daemon}, "
                      "then restart it so that this version runs: systemctl --user restart cv1touchd", own.stdout)
        self.assertEqual(unit.read_text(), "[Service]\nExecStart=/opt/cv1touchd\n")

    def test_next_steps_ask_only_for_what_is_missing(self):
        rules = self.root / "rules.d"
        rules.mkdir()
        binaries = str(self.prefix / "bin")
        unusable = {"rule_dirs": [rules], "usable": lambda: False}
        steps = "\n".join(INSTALLER.next_steps(self.prefix, False, path="/usr/bin", **unusable))
        self.assertIn(f"export PATH={shlex.quote(binaries)}:\"$PATH\"", steps)
        rule = INSTALLER.ROOT / "udev/70-cv1touch.rules"
        self.assertTrue(rule.is_file())
        self.assertIn(f"sudo install -m 0644 {shlex.quote(str(rule))} /etc/udev/rules.d/70-cv1touch.rules", steps)
        self.assertIn("sudo udevadm control --reload-rules", steps)
        self.assertIn("unplug the headset and the sensors", steps)
        self.assertIn("cv1touch setup", steps)
        self.assertNotIn("yourself", steps)
        # a rule that names the vendor only in a comment, or for one product, opens nothing
        (rules / "60-other.rules").write_text('# Oculus is 2833\nATTRS{idVendor}=="28de", TAG+="uaccess"\n'
                                              'ATTRS{idVendor}=="2833", ATTRS{idProduct}=="0101", TAG+="uaccess"\n')
        self.assertIn("udevadm", "\n".join(INSTALLER.next_steps(self.prefix, False, path="/usr/bin", **unusable)))
        # unless the connected devices can be opened anyway
        opened = "\n".join(INSTALLER.next_steps(self.prefix, False, path="/usr/bin", rule_dirs=[rules], usable=lambda: True, limits=lambda: True))
        self.assertNotIn("sudo", opened)
        limited = {"path": "/usr/bin", "rule_dirs": [rules], "usable": lambda: True, "limits": lambda: False}
        steps = "\n".join(INSTALLER.next_steps(self.prefix, False, **limited))
        for name in ("cv1touch-user-limits.conf", "cv1touchd-limits.conf"):
            source = INSTALLER.ROOT / "systemd" / name
            self.assertTrue(source.is_file())
            self.assertIn(f"sudo install -D -m 0644 {shlex.quote(str(source))}", steps)
        self.assertNotIn("sudo", "\n".join(INSTALLER.next_steps(self.prefix, True, **limited)))
        self.assertNotIn("sudo", "\n".join(INSTALLER.next_steps(self.prefix, False, upgrade=True, **limited)))
        systemd = self.prefix / "systemd"
        dropins = [systemd / unit / "cv1touch-limits.conf"
                   for unit in ("user/cv1touchd.service.d", f"system/user@{os.getuid()}.service.d")]
        limited["limits"] = lambda: INSTALLER.limits_installed(systemd)
        for present in ((), dropins[:1], dropins[1:], dropins):
            for dropin in dropins:
                dropin.unlink(missing_ok=True)
            for dropin in present:
                dropin.parent.mkdir(parents=True, exist_ok=True)
                dropin.touch()
            check = self.assertNotIn if len(present) == 2 else self.assertIn
            check("sudo", "\n".join(INSTALLER.next_steps(self.prefix, False, **limited)))
        (rules / "69-distribution.rules").write_text("# another name and comment\n" + rule.read_text())
        steps = "\n".join(INSTALLER.next_steps(self.prefix, True, path=f"/usr/bin:{binaries}", **unusable))
        self.assertNotIn("PATH", steps)
        self.assertNotIn("sudo", steps)
        self.assertIn(f"Run {shlex.quote(binaries + '/cv1touchd')} in a terminal of its own", steps)
        self.assertNotIn("systemctl", steps)

    def test_connected_devices_count_as_usable_only_when_all_can_be_opened(self):
        sysfs, dev = self.root / "sys", self.root / "dev"
        self.assertFalse(INSTALLER.devices_usable(sysfs, dev, usable=lambda node: True), "none connected")
        for name, vendor, number in (("1-2", "2833", 5), ("1-3", "28de", 6)):
            device = sysfs / "bus/usb/devices" / name
            (device / f"{name}:1.0/0003:0000:0000.0001").mkdir(parents=True)
            for attribute, value in (("idVendor", vendor), ("busnum", 1), ("devnum", number)):
                (device / attribute).write_text(f"{value}\n")
        for name, usb in (("hidraw3", "1-2"), ("hidraw4", "1-3")):
            (sysfs / "class/hidraw" / name).mkdir(parents=True)
            (sysfs / "class/hidraw" / name / "device").symlink_to(
                sysfs / "bus/usb/devices" / usb / f"{usb}:1.0/0003:0000:0000.0001")
        asked = []
        self.assertTrue(INSTALLER.devices_usable(sysfs, dev, usable=lambda node: asked.append(node) or True))
        self.assertEqual(sorted(asked), [dev / "bus/usb/001/005", dev / "hidraw3"], "only the Oculus device's nodes")
        for closed in asked:
            self.assertFalse(INSTALLER.devices_usable(sysfs, dev, usable=lambda node: node != closed), str(closed))

    def test_missing_artifact_leaves_no_partial_installation(self):
        (self.bundle / "driver_cv1touch.so").unlink()
        self.assertNotEqual(self.invoke().returncode, 0)
        self.assertFalse((self.prefix / "bin/cv1touch").exists())

    def test_missing_soname_leaves_no_partial_installation(self):
        (self.bundle / "libopenhmd.so.0").unlink()
        result = self.invoke()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("SONAME", result.stderr)
        self.assertFalse((self.prefix / "bin/cv1touch").exists())

    def test_conflicting_service_leaves_no_partial_installation(self):
        service = self.root / "config/systemd/user/cv1touchd.service"
        service.parent.mkdir(parents=True)
        service.write_text("existing user service")
        result = self.invoke(service=True)
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(service.read_text(), "existing user service")
        self.assertFalse((self.prefix / "bin/cv1touch").exists())

    def test_membership_changing_upgrade_retains_ownership(self):
        relative = "lib/cv1touch/libopenhmd.so.0.1"
        source = self.bundle / "libopenhmd.so.0.1"
        source.write_bytes(b"old library")
        self.assertEqual(self.invoke().returncode, 0)
        manifest = self.prefix / "lib/cv1touch/install-manifest.json"
        expected = json.loads(manifest.read_text())["files"][relative]
        source.unlink()
        newer = self.bundle / "libopenhmd.so.0.2"
        newer.write_bytes(b"new library")
        result = self.invoke()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(json.loads(manifest.read_text())["files"].get(relative), expected)
        self.assertEqual((self.prefix / relative).read_bytes(), b"old library")
        # Rollback must recognize the retained library as managed.
        newer.unlink()
        source.write_bytes(b"old library")
        result = self.invoke()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("lib/cv1touch/libopenhmd.so.0.2", json.loads(manifest.read_text())["files"])
        result = self.invoke("--uninstall")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertFalse((self.prefix / relative).exists())
        self.assertFalse((self.prefix / "lib/cv1touch/libopenhmd.so.0.2").exists())
        self.assertFalse(manifest.exists())

    def test_interrupted_membership_change_recovers_previous_ownership(self):
        source = self.bundle / "libopenhmd.so.0.1"
        source.write_bytes(b"old library")
        self.assertEqual(self.invoke().returncode, 0)
        manifest = self.prefix / "lib/cv1touch/install-manifest.json"
        before = manifest.read_bytes()
        source.unlink()
        args = mock.Mock(prefix=self.prefix, artifacts=self.bundle, no_build=True, no_service=True, no_steamvr=True)
        original = INSTALLER.atomic_copy

        def interrupt(source, destination):
            original(source, destination)
            if destination == manifest:
                raise KeyboardInterrupt()

        with mock.patch.dict(os.environ, self.env), mock.patch.object(INSTALLER, "atomic_copy", side_effect=interrupt):
            with self.assertRaises(KeyboardInterrupt):
                INSTALLER.install(args)
        INSTALLER.recover_transaction(self.prefix)
        self.assertEqual(manifest.read_bytes(), before)
        result = self.invoke()
        self.assertEqual(result.returncode, 0, result.stderr)
        result = self.invoke("--uninstall")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertFalse((self.prefix / "lib/cv1touch/libopenhmd.so.0.1").exists())

    def test_old_only_library_preserves_digest_and_modified_file_protection(self):
        for state in ("modified", "missing", "symlink"):
            with self.subTest(state=state):
                self.prefix = self.root / state
                source = self.bundle / "libopenhmd.so.0.1"
                source.write_bytes(b"original library")
                self.assertEqual(self.invoke().returncode, 0)
                relative = "lib/cv1touch/libopenhmd.so.0.1"
                installed = self.prefix / relative
                manifest = self.prefix / "lib/cv1touch/install-manifest.json"
                expected = json.loads(manifest.read_text())["files"][relative]
                source.unlink()
                installed.unlink()
                target = self.root / "external-library"
                target.write_bytes(b"user library")
                if state == "modified":
                    installed.write_bytes(b"user library")
                elif state == "symlink":
                    installed.symlink_to(target)
                result = self.invoke()
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertEqual(json.loads(manifest.read_text())["files"].get(relative), expected)
                source.write_bytes(b"original library")
                result = self.invoke()
                if state == "missing":
                    self.assertEqual(result.returncode, 0, result.stderr)
                else:
                    self.assertNotEqual(result.returncode, 0)
                    self.assertIn("unmanaged or modified file", result.stderr)
                result = self.invoke("--uninstall")
                if state != "missing":
                    self.assertNotEqual(result.returncode, 0)
                    self.assertIn("Keeping modified file", result.stderr)
                    self.assertEqual(installed.read_bytes(), b"user library")
                    self.assertEqual(json.loads(manifest.read_text())["files"], {relative: expected})
                    installed.unlink()
                    self.assertEqual(self.invoke("--uninstall").returncode, 0)
                else:
                    self.assertEqual(result.returncode, 0, result.stderr)
                self.assertEqual(target.read_bytes(), b"user library")
                self.assertFalse(manifest.exists())

    def test_remove_keeps_modified_files_and_manifest(self):
        self.assertEqual(self.invoke().returncode, 0)
        path = self.prefix / "bin/cv1touchd"
        path.write_text("locally changed")
        result = self.invoke("--uninstall")
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(path.read_text(), "locally changed")
        self.assertTrue((self.prefix / "lib/cv1touch/install-manifest.json").exists())

    def test_partial_uninstall_manifest_publication_failure_allows_retry(self):
        self.assertEqual(self.invoke().returncode, 0)
        manifest = INSTALLER.manifest_path(self.prefix)
        record = json.loads(manifest.read_text())
        record["extra"] = {"preserve": "unrelated metadata"}
        manifest.write_text(json.dumps(record))
        before = manifest.read_bytes()
        modified = self.prefix / "bin/cv1touchd"
        modified.write_text("locally changed")
        original_replace = os.replace
        injected = []

        def fail_publication(source, destination):
            if Path(destination) == manifest:
                injected.append(True)
                raise OSError(errno.ENOSPC, "synthetic manifest publication failure")
            return original_replace(source, destination)

        argv = [str(SCRIPT), "--prefix", str(self.prefix), "--uninstall",
                "--no-service", "--no-steamvr"]
        errors = io.StringIO()
        with mock.patch.object(sys, "argv", argv), redirect_stderr(errors), \
                mock.patch.object(INSTALLER.os, "replace", side_effect=fail_publication), \
                mock.patch.object(INSTALLER.subprocess, "run", side_effect=AssertionError("external command")):
            self.assertEqual(INSTALLER.main(), 1)
        self.assertTrue(injected, "partial uninstall must publish its manifest atomically")
        self.assertIn("synthetic manifest publication failure", errors.getvalue())
        self.assertEqual(manifest.read_bytes(), before)
        self.assertEqual(modified.read_text(), "locally changed")
        for relative in record["files"]:
            if relative != "bin/cv1touchd":
                self.assertFalse((self.prefix / relative).exists(), relative)
        self.assertEqual(list(manifest.parent.glob(".cv1touch-*")), [])

        retry = self.invoke("--uninstall")
        self.assertEqual(retry.returncode, 1)
        self.assertIn("modified files remain; installation manifest retained", retry.stderr)
        expected = dict(record, files={"bin/cv1touchd": record["files"]["bin/cv1touchd"]})
        self.assertEqual(json.loads(manifest.read_text()), expected)
        self.assertEqual(modified.read_text(), "locally changed")
        modified.unlink()
        final = self.invoke("--uninstall")
        self.assertEqual(final.returncode, 0, final.stderr)
        self.assertFalse(manifest.exists())

    def test_path_traversal_in_manifest_cannot_remove_external_file(self):
        self.assertEqual(self.invoke().returncode, 0)
        outside = self.root / "keep"
        outside.write_text("keep me")
        manifest = self.prefix / "lib/cv1touch/install-manifest.json"
        record = json.loads(manifest.read_text())
        record["files"]["../keep"] = hashlib.sha256(outside.read_bytes()).hexdigest()
        manifest.write_text(json.dumps(record))
        self.assertNotEqual(self.invoke("--uninstall").returncode, 0)
        self.assertEqual(outside.read_text(), "keep me")

    def test_failed_upgrade_restores_files_and_can_retry(self):
        self.assertEqual(self.invoke().returncode, 0)
        manifest = self.prefix / "lib/cv1touch/install-manifest.json"
        before = manifest.read_bytes()
        (self.bundle / "cv1touch").write_bytes(b"upgraded-cli")
        (self.bundle / "cv1touchd").write_bytes(b"upgraded-daemon")
        args = mock.Mock(prefix=self.prefix, artifacts=self.bundle, no_build=True, no_service=True, no_steamvr=True)
        original = INSTALLER.atomic_copy
        failed = False

        def fail_once(source, destination):
            nonlocal failed
            if destination == self.prefix / "bin/cv1touchd" and not failed:
                failed = True
                raise OSError("simulated disk failure")
            original(source, destination)

        with mock.patch.dict(os.environ, self.env), mock.patch.object(INSTALLER, "atomic_copy", side_effect=fail_once):
            with self.assertRaises(OSError):
                INSTALLER.install(args)
        self.assertEqual((self.prefix / "bin/cv1touch").read_bytes(), b"fake-cv1touch")
        self.assertEqual((self.prefix / "bin/cv1touchd").read_bytes(), b"fake-cv1touchd")
        self.assertEqual(manifest.read_bytes(), before)
        self.assertEqual(self.invoke().returncode, 0)

    def test_journal_prepublication_failures_leave_destinations_unchanged_and_allow_retry(self):
        original_open = Path.open
        original_replace = os.replace
        for stage in ("write", "flush", "fsync", "rename"):
            with self.subTest(stage=stage):
                self.prefix = self.root / stage
                result = self.invoke()
                self.assertEqual(result.returncode, 0, result.stderr)
                before = {path: path.read_bytes() for path in self.prefix.rglob("*") if path.is_file()}
                upgraded = f"upgraded-{stage}".encode()
                (self.bundle / "cv1touch").write_bytes(upgraded)
                transaction = self.prefix / ".cv1touch-transaction"
                journal = transaction / "journal.json"
                args = mock.Mock(prefix=self.prefix, artifacts=self.bundle, no_build=True, no_service=True, no_steamvr=True)
                injected = []

                def fail(*args, **kwargs):
                    injected.append(stage)
                    raise OSError(errno.ENOSPC, f"injected journal {stage} failure")

                @contextmanager
                def journal_open(path, *args, **kwargs):
                    with original_open(path, *args, **kwargs) as stream:
                        if stage == "write":
                            write = stream.write

                            def partial_write(text):
                                write(text[:1])
                                stream.flush()
                                fail()

                            with mock.patch.object(stream, "write", side_effect=partial_write):
                                yield stream
                        elif stage == "flush":
                            with mock.patch.object(stream, "flush", side_effect=fail):
                                yield stream
                        elif stage == "fsync":
                            with mock.patch.object(INSTALLER.os, "fsync", side_effect=fail):
                                yield stream
                        else:
                            yield stream

                def intercepted_open(path, *args, **kwargs):
                    # Match the journal writer whether it uses the final or a staging name.
                    if path.parent == transaction and args == ("w",):
                        return journal_open(path, *args, **kwargs)
                    return original_open(path, *args, **kwargs)

                def interrupted_publish(source, destination):
                    if Path(destination) == journal:
                        injected.append(stage)
                        raise KeyboardInterrupt()
                    return original_replace(source, destination)

                with mock.patch.dict(os.environ, self.env), mock.patch.object(Path, "open", intercepted_open):
                    with mock.patch.object(INSTALLER.os, "replace", side_effect=interrupted_publish):
                        with mock.patch.object(INSTALLER, "atomic_copy") as replacement:
                            with self.assertRaises(KeyboardInterrupt if stage == "rename" else OSError) as failure:
                                INSTALLER.install(args)
                            if stage != "rename":
                                self.assertEqual(failure.exception.errno, errno.ENOSPC)
                            replacement.assert_not_called()
                self.assertEqual(injected, [stage])
                self.assertFalse(journal.exists())
                if stage == "write":
                    self.assertTrue(any(path.read_bytes() == b"[" for path in transaction.iterdir()))
                for path, contents in before.items():
                    self.assertEqual(path.read_bytes(), contents, str(path))
                result = self.invoke()
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertFalse(transaction.exists())
                self.assertEqual((self.prefix / "bin/cv1touch").read_bytes(), upgraded)

    def test_malformed_published_journal_is_retained(self):
        transaction = self.prefix / ".cv1touch-transaction"
        transaction.mkdir(parents=True, mode=0o700)
        journal = transaction / "journal.json"
        journal.write_bytes(b"[")
        for _ in range(2):
            with self.assertRaises(json.JSONDecodeError):
                INSTALLER.recover_transaction(self.prefix)
            self.assertEqual(journal.read_bytes(), b"[")

    def test_partial_remove_records_successful_unregister_before_removing_cli(self):
        self.assertEqual(self.invoke().returncode, 0)
        manifest = self.prefix / "lib/cv1touch/install-manifest.json"
        record = json.loads(manifest.read_text())
        record["steamvr"] = True
        manifest.write_text(json.dumps(record))
        daemon = self.prefix / "bin/cv1touchd"
        daemon.write_text("modified")
        args = mock.Mock(prefix=self.prefix, no_service=True, no_steamvr=False)
        with mock.patch.object(INSTALLER, "run") as run:
            with self.assertRaises(RuntimeError):
                INSTALLER.uninstall(args)
            run.assert_called_once()
        self.assertFalse(json.loads(manifest.read_text())["steamvr"])
        self.assertFalse((self.prefix / "bin/cv1touch").exists())

    def test_interrupted_upgrade_is_recovered_before_retry(self):
        self.assertEqual(self.invoke().returncode, 0)
        before = {path: path.read_bytes() for path in self.prefix.rglob("*") if path.is_file()}
        (self.bundle / "cv1touch").write_bytes(b"upgraded-cli")
        (self.bundle / "cv1touchd").write_bytes(b"upgraded-daemon")
        args = mock.Mock(prefix=self.prefix, artifacts=self.bundle, no_build=True, no_service=True, no_steamvr=True)
        original = INSTALLER.atomic_copy

        def interrupt(source, destination):
            if destination == self.prefix / "bin/cv1touchd":
                raise KeyboardInterrupt()
            original(source, destination)

        with mock.patch.dict(os.environ, self.env), mock.patch.object(INSTALLER, "atomic_copy", side_effect=interrupt):
            with self.assertRaises(KeyboardInterrupt):
                INSTALLER.install(args)
        journal = self.prefix / ".cv1touch-transaction/journal.json"
        entries = json.loads(journal.read_text())
        self.assertEqual({entry["destination"] for entry in entries}, {str(path) for path in before if path.name != ".cv1touch-install.lock"})
        self.assertEqual((self.prefix / "bin/cv1touch").read_bytes(), b"upgraded-cli")
        INSTALLER.recover_transaction(self.prefix)
        for path, contents in before.items():
            self.assertEqual(path.read_bytes(), contents, str(path))
        # Repeat the interruption to also exercise recovery in a fresh installer.
        with mock.patch.dict(os.environ, self.env), mock.patch.object(INSTALLER, "atomic_copy", side_effect=interrupt):
            with self.assertRaises(KeyboardInterrupt):
                INSTALLER.install(args)
        result = self.invoke()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertFalse((self.prefix / ".cv1touch-transaction").exists())
        self.assertEqual((self.prefix / "bin/cv1touch").read_bytes(), b"upgraded-cli")
        self.assertEqual((self.prefix / "bin/cv1touchd").read_bytes(), b"upgraded-daemon")

    def test_driver_preflight_failure_precedes_prefix_changes(self):
        args = mock.Mock(prefix=self.prefix, artifacts=self.bundle, no_build=True, no_service=True, no_steamvr=False)
        with mock.patch.dict(os.environ, self.env), mock.patch.object(INSTALLER.subprocess, "run", return_value=mock.Mock(returncode=1)), mock.patch.object(INSTALLER, "run", side_effect=RuntimeError("modified registered driver")) as run:
            with self.assertRaisesRegex(RuntimeError, "modified registered driver"):
                INSTALLER.install(args)
        self.assertEqual(run.call_args.args[0][1:3], ["steamvr", "check"])
        self.assertEqual(run.call_args.args[0][-1], "--install-script")
        self.assertFalse((self.prefix / "bin/cv1touch").exists())
        self.assertFalse((self.prefix / "lib/cv1touch/install-manifest.json").exists())

    def test_driver_upgrade_uses_trusted_old_assets_for_preflight_and_install(self):
        self.assertEqual(self.invoke().returncode, 0)
        old_driver = (self.prefix / "lib/cv1touch/driver_cv1touch.so").read_bytes()
        (self.bundle / "driver_cv1touch.so").write_bytes(b"new driver")
        args = mock.Mock(prefix=self.prefix, artifacts=self.bundle, no_build=True, no_service=True, no_steamvr=False)
        observed = []
        def capture(command, **kwargs):
            observed.append(command)
            self.assertEqual(command[2], "check" if len(observed) == 1 else "install")
            self.assertEqual(command[3], "--legacy-assets")
            if len(observed) == 1:
                self.assertEqual(command[-1], "--install-script")
            else:
                self.assertNotIn("--install-script", command)
            self.assertEqual(Path(command[4]).read_bytes(), old_driver)
            return ""
        with mock.patch.dict(os.environ, self.env), mock.patch.object(INSTALLER.subprocess, "run", return_value=mock.Mock(returncode=1)), mock.patch.object(INSTALLER, "run", side_effect=capture):
            INSTALLER.install(args)
        self.assertEqual(len(observed), 2)
        self.assertEqual((self.prefix / "lib/cv1touch/driver_cv1touch.so").read_bytes(), b"new driver")

    def test_prepared_bundle_requires_notices_without_source_fallback(self):
        args = mock.Mock(prefix=self.prefix, artifacts=self.bundle, no_build=True, no_service=True, no_steamvr=True)
        with mock.patch.object(INSTALLER, "ROOT", self.root / "missing-source"):
            with self.assertRaisesRegex(RuntimeError, "licensing file"):
                INSTALLER.install(args)
        self.assertFalse((self.prefix / "bin/cv1touch").exists())

    def test_gui_install_desktop_and_uninstall(self):
        # Keep DESKTOP_FILES in sync with gui/src/desktop.rs.
        desktop_rs = (INSTALLER.ROOT / "gui/src/desktop.rs").read_text()
        self.assertIn("const SIZES: [usize; 3] = [32, 64, 128];", desktop_rs)
        self.assertIn('applications/{APP_ID}.desktop', desktop_rs)
        gui_stub = self.bundle / "cv1touch-gui"
        gui_stub.write_text(
            f"#!{sys.executable}\n"
            "import json, os, sys\n"
            "from pathlib import Path\n"
            "root = Path(os.environ['FAKE_ROOT'])\n"
            "data = Path(os.environ['XDG_DATA_HOME'])\n"
            "with (root / 'gui-calls').open('a') as f:\n"
            "    f.write(json.dumps(sys.argv[1:]) + '\\n')\n"
            "if '--install-desktop' in sys.argv:\n"
            "    for rel in ('icons/hicolor/32x32/apps/cv1touch-gui.png', 'icons/hicolor/64x64/apps/cv1touch-gui.png',\n"
            "                'icons/hicolor/128x128/apps/cv1touch-gui.png', 'applications/cv1touch-gui.desktop'):\n"
            "        p = data / rel\n"
            "        p.parent.mkdir(parents=True, exist_ok=True)\n"
            "        p.write_text(f'managed:{rel}\\n')\n"
        )
        gui_stub.chmod(0o755)
        data_home = self.root / "data"
        self.env.update(FAKE_ROOT=str(self.root), XDG_DATA_HOME=str(data_home))
        installed = self.invoke()
        self.assertEqual(installed.returncode, 0, installed.stderr)
        self.assertTrue((self.prefix / "bin/cv1touch-gui").is_file())
        self.assertIn("Installing desktop entry and icons... done", installed.stdout)
        self.assertIn("open cv1touch from your application menu", installed.stdout)
        record = json.loads((self.prefix / "lib/cv1touch/install-manifest.json").read_text())
        self.assertIn("bin/cv1touch-gui", record["files"])
        self.assertTrue(record["desktop"])
        self.assertEqual(len(record["desktop_files"]), 4)
        desktop_entry = data_home / "applications/cv1touch-gui.desktop"
        self.assertTrue(desktop_entry.is_file())
        self.assertEqual(
            [json.loads(line) for line in (self.root / "gui-calls").read_text().splitlines()],
            [["--install-desktop"]],
        )
        # Refuses --uninstall --no-gui while managed desktop entry remains.
        refused = self.invoke("--uninstall", "--no-gui")
        self.assertEqual(refused.returncode, 1)
        self.assertIn("--no-gui", refused.stderr)
        self.assertTrue((self.prefix / "bin/cv1touch-gui").is_file())
        # Clean uninstall removes all tracked desktop files and binary without invoking stub.
        removed = self.invoke("--uninstall")
        self.assertEqual(removed.returncode, 0, removed.stderr)
        self.assertFalse((self.prefix / "bin/cv1touch-gui").exists())
        self.assertFalse(desktop_entry.exists())
        for rel in INSTALLER.DESKTOP_FILES:
            self.assertFalse((data_home / rel).exists(), rel)
        self.assertEqual(
            [json.loads(line) for line in (self.root / "gui-calls").read_text().splitlines()],
            [["--install-desktop"]],
        )

    def test_unmanaged_and_modified_desktop_files_are_preserved(self):
        gui_stub = self.bundle / "cv1touch-gui"
        gui_stub.write_text(
            f"#!{sys.executable}\n"
            "import os, sys\n"
            "from pathlib import Path\n"
            "data = Path(os.environ['XDG_DATA_HOME'])\n"
            "if '--install-desktop' in sys.argv:\n"
            "    for rel in ('icons/hicolor/32x32/apps/cv1touch-gui.png', 'icons/hicolor/64x64/apps/cv1touch-gui.png',\n"
            "                'icons/hicolor/128x128/apps/cv1touch-gui.png', 'applications/cv1touch-gui.desktop'):\n"
            "        p = data / rel\n"
            "        p.parent.mkdir(parents=True, exist_ok=True)\n"
            "        p.write_text(f'managed:{rel}\\n')\n"
        )
        gui_stub.chmod(0o755)
        data_home = self.root / "data"
        self.env["XDG_DATA_HOME"] = str(data_home)
        desktop_entry = data_home / "applications/cv1touch-gui.desktop"
        desktop_entry.parent.mkdir(parents=True)
        desktop_entry.write_text("user custom desktop entry\n")
        # Unmanaged existing desktop entry blocks install before modifying prefix.
        blocked = self.invoke()
        self.assertEqual(blocked.returncode, 1)
        self.assertIn("refusing to replace an unmanaged or modified desktop file", blocked.stderr)
        self.assertEqual(desktop_entry.read_text(), "user custom desktop entry\n")
        self.assertFalse((self.prefix / "bin/cv1touch").exists())
        # After removing the unmanaged file, install succeeds and records digests.
        desktop_entry.unlink()
        self.assertEqual(self.invoke().returncode, 0)
        # Modifying the managed desktop entry blocks upgrade and is preserved on uninstall.
        desktop_entry.write_text("user edited desktop entry\n")
        upgrade_blocked = self.invoke()
        self.assertEqual(upgrade_blocked.returncode, 1)
        self.assertIn("refusing to replace an unmanaged or modified desktop file", upgrade_blocked.stderr)
        self.assertEqual(desktop_entry.read_text(), "user edited desktop entry\n")
        uninstall_blocked = self.invoke("--uninstall")
        self.assertEqual(uninstall_blocked.returncode, 1)
        self.assertIn("Keeping modified desktop file", uninstall_blocked.stderr)
        self.assertEqual(desktop_entry.read_text(), "user edited desktop entry\n")
        # The unmodified icons were removed while the customized desktop entry and manifest stay.
        self.assertFalse((data_home / "icons/hicolor/32x32/apps/cv1touch-gui.png").exists())
        self.assertTrue((self.prefix / "lib/cv1touch/install-manifest.json").exists())

    def test_desktop_manifest_publication_failure_rolls_back_created_files(self):
        gui_stub = self.bundle / "cv1touch-gui"
        gui_stub.write_text(
            f"#!{sys.executable}\n"
            "import os, sys\n"
            "from pathlib import Path\n"
            "data = Path(os.environ['XDG_DATA_HOME'])\n"
            "if '--install-desktop' in sys.argv:\n"
            "    for rel in ('icons/hicolor/32x32/apps/cv1touch-gui.png', 'icons/hicolor/64x64/apps/cv1touch-gui.png',\n"
            "                'icons/hicolor/128x128/apps/cv1touch-gui.png', 'applications/cv1touch-gui.desktop'):\n"
            "        p = data / rel\n"
            "        p.parent.mkdir(parents=True, exist_ok=True)\n"
            "        p.write_text(f'managed:{rel}\\n')\n"
        )
        gui_stub.chmod(0o755)
        data_home = self.root / "data"
        self.env["XDG_DATA_HOME"] = str(data_home)
        args = mock.Mock(prefix=self.prefix, artifacts=self.bundle, no_build=True,
                         no_service=True, no_steamvr=True, no_gui=False)
        with mock.patch.dict(os.environ, self.env), \
                mock.patch.object(INSTALLER, "write_manifest", side_effect=OSError(errno.ENOSPC, "disk full")):
            with self.assertRaises(OSError):
                INSTALLER.install(args)
        for rel in INSTALLER.DESKTOP_FILES:
            self.assertFalse((data_home / rel).exists(), f"leaked {rel} after publication failure")
        # Retrying install succeeds cleanly once space is available.
        self.assertEqual(self.invoke().returncode, 0)
        self.assertTrue((data_home / "applications/cv1touch-gui.desktop").is_file())

    def test_desktop_upgrade_retains_tracked_files_when_xdg_data_home_changes(self):
        gui_stub = self.bundle / "cv1touch-gui"
        gui_stub.write_text(
            f"#!{sys.executable}\n"
            "import os, sys\n"
            "from pathlib import Path\n"
            "data = Path(os.environ['XDG_DATA_HOME'])\n"
            "if '--install-desktop' in sys.argv:\n"
            "    for rel in ('icons/hicolor/32x32/apps/cv1touch-gui.png', 'icons/hicolor/64x64/apps/cv1touch-gui.png',\n"
            "                'icons/hicolor/128x128/apps/cv1touch-gui.png', 'applications/cv1touch-gui.desktop'):\n"
            "        p = data / rel\n"
            "        p.parent.mkdir(parents=True, exist_ok=True)\n"
            "        p.write_text(f'managed:{rel}\\n')\n"
        )
        gui_stub.chmod(0o755)
        data1 = self.root / "data1"
        data2 = self.root / "data2"
        self.env["XDG_DATA_HOME"] = str(data1)
        self.assertEqual(self.invoke().returncode, 0)
        self.assertTrue((data1 / "applications/cv1touch-gui.desktop").is_file())
        self.env["XDG_DATA_HOME"] = str(data2)
        self.assertEqual(self.invoke().returncode, 0)
        self.assertTrue((data2 / "applications/cv1touch-gui.desktop").is_file())
        # Uninstalling cleans up both the old and new XDG_DATA_HOME desktop files.
        self.assertEqual(self.invoke("--uninstall").returncode, 0)
        for base in (data1, data2):
            for rel in INSTALLER.DESKTOP_FILES:
                self.assertFalse((base / rel).exists(), f"{base / rel} remained after uninstall")

    def test_no_gui_skips_gui_binary_and_desktop_entry(self):
        (self.bundle / "cv1touch-gui").write_bytes(b"fake-gui")
        installed = self.invoke("--no-gui")
        self.assertEqual(installed.returncode, 0, installed.stderr)
        self.assertFalse((self.prefix / "bin/cv1touch-gui").exists())
        self.assertNotIn("Installing desktop entry", installed.stdout)
        record = json.loads((self.prefix / "lib/cv1touch/install-manifest.json").read_text())
        self.assertNotIn("bin/cv1touch-gui", record["files"])
        self.assertFalse(record.get("desktop"))

    def test_unmanaged_gui_binary_is_not_overwritten(self):
        (self.bundle / "cv1touch-gui").write_bytes(b"fake-gui")
        existing = self.prefix / "bin/cv1touch-gui"
        existing.parent.mkdir(parents=True)
        existing.write_bytes(b"user-built-gui")
        result = self.invoke()
        self.assertEqual(result.returncode, 1)
        self.assertEqual(existing.read_bytes(), b"user-built-gui")
        self.assertIn("refusing to replace an unmanaged or modified file", result.stderr)

    def test_rustc_version_parsing_and_skip_below_1_95(self):
        self.assertEqual(INSTALLER.parse_rustc_version("rustc 1.95.0 (abcdef 2026-04-01)"), (1, 95))
        self.assertEqual(INSTALLER.parse_rustc_version("rustc 1.85.0 (4d91de4e4 2025-02-17)"), (1, 85))
        self.assertEqual(INSTALLER.parse_rustc_version("rustc 1.96.0-nightly (1234 2026-05-01)"), (1, 96))
        self.assertIsNone(INSTALLER.parse_rustc_version("not rustc"))
        staging = self.root / "staging"
        staging.mkdir()
        args = mock.Mock(no_gui=False, no_build=False, target_dir=None)
        status = {}
        stderr = io.StringIO()
        with mock.patch.object(INSTALLER, "rustc_version", return_value=(1, 85)), redirect_stderr(stderr):
            INSTALLER.stage_gui(args, staging, status=status)
        self.assertEqual(status, {"gui_skipped_rust": (1, 85)})
        self.assertFalse((staging / "cv1touch-gui").exists())
        self.assertIn("requires Rust 1.95+", stderr.getvalue())
        steps = "\n".join(INSTALLER.next_steps(
            self.prefix, False, path=str(self.prefix / "bin"),
            rule_dirs=[], usable=lambda: True, gui=False, gui_skipped_rust=(1, 85),
        ))
        self.assertIn("Rust 1.95+ is required", steps)
        self.assertIn("cv1touch setup", steps)

    def test_no_build_stages_prebuilt_gui_when_present(self):
        target = self.root / "target"
        release = target / "release"
        release.mkdir(parents=True)
        (release / "cv1touch-gui").write_bytes(b"prebuilt-gui")
        staging = self.root / "staging"
        staging.mkdir()
        args = mock.Mock(no_gui=False, no_build=True, target_dir=target)
        INSTALLER.stage_gui(args, staging)
        self.assertEqual((staging / "cv1touch-gui").read_bytes(), b"prebuilt-gui")


if __name__ == "__main__":
    unittest.main()
