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
import shutil
import subprocess
import sys
import tempfile
import threading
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
        elif INSTALLER.process_running("vrserver"):
            self.skipTest("SteamVR (vrserver) is running on this machine")
        if not service:
            command.append("--no-service")
        return subprocess.run(command + list(args), env=self.env, capture_output=True, text=True)

    def fake_integrations(self):
        fakebin = self.root / "fakebin"
        fakebin.mkdir()
        for path in (self.bundle / "cv1touch", fakebin / "systemctl"):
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

    def test_install_registers_present_steamvr(self):
        args = mock.Mock(prefix=self.prefix, artifacts=self.bundle, no_build=True,
                         no_service=True, no_steamvr=False, no_gui=True)
        with mock.patch.dict(os.environ, self.env), \
                mock.patch.object(INSTALLER, "process_running", return_value=False) as running, \
                mock.patch.object(INSTALLER, "run", return_value="") as run:
            INSTALLER.install(args)
        running.assert_called_once_with("vrserver")
        self.assertEqual([call.args[0][1:3] for call in run.call_args_list],
                         [["steamvr", "check"], ["steamvr", "install"]])
        self.assertTrue(INSTALLER.read_manifest(self.prefix)["steamvr"])

    def test_install_skips_missing_steamvr(self):
        args = mock.Mock(prefix=self.prefix, artifacts=self.bundle, no_build=True,
                         no_service=True, no_steamvr=False, no_gui=True)
        (Path(self.env["CV1TOUCH_STEAMVR"]) / "bin/vrpathreg.sh").unlink()
        output = io.StringIO()
        with mock.patch.dict(os.environ, self.env), mock.patch("sys.stdout", output), \
                mock.patch.object(INSTALLER, "process_running") as running, \
                mock.patch.object(INSTALLER, "run") as run:
            INSTALLER.install(args)
        running.assert_not_called()
        run.assert_not_called()
        self.assertIn("SteamVR was not found at ", output.getvalue())
        self.assertIn("so its driver was skipped (Monado needs none)", output.getvalue())
        self.assertIn("then run this installer again.", output.getvalue())
        record = INSTALLER.read_manifest(self.prefix)
        self.assertFalse(record["steamvr"])
        self.assertNotIn("steamvr_pending", record)
        self.assertTrue((self.prefix / "bin/cv1touchd").is_file())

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
        for tool in INSTALLER.BUILD_TOOLS[1:]:
            (fakebin / tool).write_text("#!/bin/sh\n")
            (fakebin / tool).chmod(0o755)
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
        unusable = {"rule_dirs": [rules], "usable": lambda: False, "unshielded": lambda: False}
        steps = "\n".join(INSTALLER.next_steps(self.prefix, False, path="/usr/bin", **unusable))
        self.assertIn(f"export PATH={shlex.quote(binaries)}:\"$PATH\"", steps)
        rule = INSTALLER.ROOT / "udev/70-cv1touch.rules"
        self.assertTrue(rule.is_file())
        self.assertIn(f"sudo install -m 0644 {shlex.quote(str(rule))} /etc/udev/rules.d/70-cv1touch.rules", steps)
        self.assertIn("sudo udevadm control --reload-rules", steps)
        self.assertIn("unplug the headset, FreeTouch dongle and sensors", steps)
        self.assertIn("cv1touch setup", steps)
        self.assertNotIn("yourself", steps)
        # a rule that names the vendor only in a comment, or for one product, opens nothing
        (rules / "60-other.rules").write_text('# Oculus is 2833\nATTRS{idVendor}=="28de", TAG+="uaccess"\n'
                                              'ATTRS{idVendor}=="2833", ATTRS{idProduct}=="0101", TAG+="uaccess"\n')
        self.assertIn("udevadm", "\n".join(INSTALLER.next_steps(self.prefix, False, path="/usr/bin", **unusable)))
        # unless the connected devices can be opened anyway
        opened = "\n".join(INSTALLER.next_steps(self.prefix, False, path="/usr/bin", rule_dirs=[rules], usable=lambda: True, unshielded=lambda: False, limits=lambda: True))
        self.assertNotIn("sudo", opened)
        limited = {"path": "/usr/bin", "rule_dirs": [rules], "usable": lambda: True, "unshielded": lambda: False, "limits": lambda: False}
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

    def add_tty(self, sysfs, name, usb, product):
        device = sysfs / "bus/usb/devices" / usb
        interface = device / f"{usb}:1.0/tty" / name
        interface.mkdir(parents=True)
        for attribute, value in (("idVendor", "cafe"), ("idProduct", "4001"), ("product", product), ("busnum", 2), ("devnum", 7)):
            (device / attribute).write_text(f"{value}\n")
        (sysfs / "class/tty").mkdir(parents=True, exist_ok=True)
        (sysfs / "class/tty" / name).mkdir()
        (sysfs / "class/tty" / name / "device").symlink_to(interface.parent.parent)
        (sysfs / "class/tty" / name / "dev").write_text(f"166:{name.removeprefix('ttyACM')}\n")

    def test_freetouch_dongle_counts_as_usable_only_when_its_port_can_be_opened(self):
        sysfs, dev = self.root / "sys", self.root / "dev"
        self.add_tty(sysfs, "ttyACM0", "2-1", "Some other gadget")
        self.assertFalse(INSTALLER.devices_usable(sysfs, dev, usable=lambda node: True), "a foreign cafe:4001 is ignored")
        self.add_tty(sysfs, "ttyACM1", "2-2", "FreeTouch dongle")
        asked = []
        self.assertTrue(INSTALLER.devices_usable(sysfs, dev, usable=lambda node: asked.append(node) or True), "dongle alone")
        self.assertEqual(asked, [dev / "ttyACM1"])
        self.assertFalse(INSTALLER.devices_usable(sysfs, dev, usable=lambda node: False))
        headset = sysfs / "bus/usb/devices/1-2"
        headset.mkdir(parents=True)
        for attribute, value in (("idVendor", "2833"), ("busnum", 1), ("devnum", 5)):
            (headset / attribute).write_text(f"{value}\n")
        self.assertTrue(INSTALLER.devices_usable(sysfs, dev, usable=lambda node: True))
        self.assertFalse(INSTALLER.devices_usable(sysfs, dev, usable=lambda node: node != dev / "ttyACM1"),
                         "an open headset does not hide a closed dongle")
        rules = self.root / "rules.d"
        rules.mkdir()
        steps = "\n".join(INSTALLER.next_steps(self.prefix, False, path="/usr/bin", rule_dirs=[rules],
                                               usable=lambda: INSTALLER.devices_usable(sysfs, dev, usable=lambda node: node != dev / "ttyACM1"),
                                               unshielded=lambda: False))
        self.assertIn("headset (or FreeTouch dongle) and sensors", steps)
        self.assertIn("udevadm", steps)

    def test_dongle_without_modemmanager_ignore_is_reported(self):
        sysfs, udev_data = self.root / "sys", self.root / "udev-data"
        rules = self.root / "rules.d"
        rules.mkdir()
        self.add_tty(sysfs, "ttyACM0", "2-1", "Some other gadget")
        self.assertFalse(INSTALLER.dongles_unshielded(sysfs, udev_data), "no udev database: unknown")
        udev_data.mkdir()
        self.assertFalse(INSTALLER.dongles_unshielded(sysfs, udev_data), "a foreign cafe:4001 is ignored")
        self.add_tty(sysfs, "ttyACM1", "2-2", "FreeTouch dongle")
        (udev_data / "c166:1").write_text("I:123\nE:ID_MM_CANDIDATE=1\n")
        unshielded = lambda: INSTALLER.dongles_unshielded(sysfs, udev_data)
        self.assertTrue(unshielded())
        # a user who can open the port (as in uucp or dialout) is still told to install the rule
        steps = "\n".join(INSTALLER.next_steps(self.prefix, False, path="/usr/bin", rule_dirs=[rules],
                                               usable=lambda: True, unshielded=unshielded, limits=lambda: True))
        self.assertIn("sudo install -m 0644", steps)
        self.assertIn("ModemManager", steps)
        self.assertIn("Then unplug the headset, FreeTouch dongle and sensors and plug them back in.", steps)
        self.assertNotIn("udevadm trigger", steps)
        # with the rule installed, the dongle only needs replugging
        (rules / "70-cv1touch.rules").write_text((INSTALLER.ROOT / "udev/70-cv1touch.rules").read_text())
        steps = "\n".join(INSTALLER.next_steps(self.prefix, False, path="/usr/bin", rule_dirs=[rules],
                                               usable=lambda: True, unshielded=unshielded, limits=lambda: True))
        self.assertNotIn("sudo install", steps)
        self.assertIn("Unplug the FreeTouch dongle and plug it back in so the udev rule applies "
                      "(or run: sudo udevadm trigger --subsystem-match=tty).", steps)
        (rules / "70-cv1touch.rules").unlink()
        (udev_data / "c166:1").write_text("I:123\nE:ID_MM_DEVICE_IGNORE=1\n")
        self.assertFalse(unshielded())
        steps = "\n".join(INSTALLER.next_steps(self.prefix, False, path="/usr/bin", rule_dirs=[rules],
                                               usable=lambda: True, unshielded=unshielded, limits=lambda: True))
        self.assertNotIn("sudo", steps)
        for text in (steps, Path(INSTALLER.__file__).read_text()):
            self.assertNotIn("\u2014", text)
            self.assertNotIn("\u2013", text)

    def test_rule_without_the_dongle_line_is_not_cv1touchs(self):
        rules = self.root / "rules.d"
        rules.mkdir()
        current = (INSTALLER.ROOT / "udev/70-cv1touch.rules").read_text()
        old = "".join(line for line in current.splitlines(keepends=True) if "cafe" not in line)
        self.assertNotEqual(old, current)
        (rules / "70-cv1touch.rules").write_text(old)
        self.assertFalse(INSTALLER.udev_rule_installed([rules]))
        (rules / "70-cv1touch.rules").write_text(current)
        self.assertTrue(INSTALLER.udev_rule_installed([rules]))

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

    def legacy_library(self, relative, contents):
        """Add a library copy owned the way installers before SONAME links recorded it."""
        manifest = self.prefix / "lib/cv1touch/install-manifest.json"
        record = json.loads(manifest.read_text())
        (self.prefix / relative).write_bytes(contents)
        record["files"][relative] = hashlib.sha256(contents).hexdigest()
        manifest.write_text(json.dumps(record))
        return record["files"][relative]

    def test_library_names_are_links_to_one_soname_copy(self):
        (self.bundle / "libopenhmd.so.0.1").write_bytes(b"duplicate")
        self.assertEqual(self.invoke().returncode, 0)
        lib = self.prefix / "lib/cv1touch"
        self.assertTrue((lib / "libopenhmd.so.0").is_file())
        self.assertFalse((lib / "libopenhmd.so.0").is_symlink())
        record = json.loads((lib / "install-manifest.json").read_text())
        for name in ("libopenhmd.so", "libopenhmd.so.0.1"):
            self.assertFalse((lib / name).is_symlink())
            self.assertTrue((lib / name).samefile(lib / "libopenhmd.so.0"))
            self.assertEqual(record["files"][f"lib/cv1touch/{name}"], record["files"]["lib/cv1touch/libopenhmd.so.0"])
        self.assertEqual(record["links"], {})
        # A link replaced by the user is kept on upgrade and uninstall.
        (lib / "libopenhmd.so").unlink()
        (lib / "libopenhmd.so").symlink_to(self.root / "elsewhere")
        refused = self.invoke()
        self.assertNotEqual(refused.returncode, 0)
        self.assertIn("unmanaged or modified file", refused.stderr)
        kept = self.invoke("--uninstall")
        self.assertIn("Keeping modified file", kept.stderr)
        self.assertEqual(os.readlink(lib / "libopenhmd.so"), str(self.root / "elsewhere"))
        self.assertFalse((lib / "libopenhmd.so.0.1").exists())

    def test_artifacts_stage_one_library_copy_and_relative_links(self):
        target = self.root / "target"
        (target / "release").mkdir(parents=True)
        native = self.root / "native"
        openhmd = native / "third_party/openhmd"
        openhmd.mkdir(parents=True)
        (native / "driver").mkdir()
        (target / "release/cv1touch-native-dir").write_text(str(native))
        for name in ("cv1touch", "cv1touchd"):
            (target / "release" / name).write_bytes(b"binary")
        (openhmd / "libopenhmd.so.0").write_bytes(b"library")
        (openhmd / "libopenhmd.so").symlink_to("libopenhmd.so.0")
        (openhmd / "libopenhmd.so.0.1.0").write_bytes(b"library")
        # Meson places its object directory and symbol files beside the shared library.
        (openhmd / "libopenhmd.so.0.1.0.p").mkdir()
        (openhmd / "libopenhmd.so.0.1.0.symbols").write_bytes(b"symbols")
        (native / "driver/driver_cv1touch.so").write_bytes(b"driver")
        staging = self.root / "staging"
        staging.mkdir()
        args = mock.Mock(artifacts=None, no_build=True, target_dir=target, no_gui=True)
        with mock.patch.object(INSTALLER.subprocess, "check_output", return_value=json.dumps({"target_directory": str(target)})):
            INSTALLER.artifacts(args, staging)
        self.assertEqual((staging / "libopenhmd.so.0").read_bytes(), b"library")
        self.assertEqual(os.readlink(staging / "libopenhmd.so"), "libopenhmd.so.0")
        self.assertEqual(os.readlink(staging / "libopenhmd.so.0.1.0"), "libopenhmd.so.0")
        self.assertFalse((staging / "libopenhmd.so.0.1.0.p").exists())
        self.assertFalse((staging / "libopenhmd.so.0.1.0.symbols").exists())

    def test_build_prerequisites_are_checked_before_compiling(self):
        fakebin = self.root / "fakebin"
        fakebin.mkdir()
        for tool in ("cargo", "pkg-config"):
            (fakebin / tool).write_text("#!/bin/sh\n[ \"$2\" = hidapi-libusb ] && exit 0\n[ \"$1\" = --exists ] && exit 1\nexit 0\n")
            (fakebin / tool).chmod(0o755)
        self.env.update(PATH=str(fakebin))
        result = subprocess.run([sys.executable, str(SCRIPT), "--prefix", str(self.prefix), "--no-steamvr"],
                                env=self.env, capture_output=True, text=True)
        self.assertEqual(result.returncode, 1)
        self.assertEqual(result.stdout, "")
        for problem in ("cc is not installed", "meson is not installed", "libusb-1.0 development files",
                        "libjpeg development files", "no systemd user session"):
            self.assertIn(problem, result.stderr)
        # The Linux build selects hidapi's hidraw backend; the libusb one does not satisfy it.
        self.assertIn("hidapi-hidraw development files", result.stderr)
        self.assertFalse((self.prefix / "bin").exists())
        with mock.patch.object(INSTALLER.shutil, "which", return_value="/usr/bin/tool"), \
                mock.patch.object(INSTALLER.subprocess, "run", return_value=mock.Mock(returncode=0)) as run:
            self.assertEqual(INSTALLER.build_problems(no_service=True), [])
        self.assertNotIn("systemctl", str(run.call_args_list))
        # bindgen diagnoses a missing clang itself.
        which = lambda tool: None if tool == "clang" else f"/usr/bin/{tool}"
        with mock.patch.object(INSTALLER.shutil, "which", side_effect=which), \
                mock.patch.object(INSTALLER.subprocess, "run", return_value=mock.Mock(returncode=0)):
            self.assertEqual(INSTALLER.build_problems(no_service=True), [])
        # Prepared bundles and --no-service installs skip the build and session checks.
        self.assertEqual(self.invoke().returncode, 0)

    def test_staged_binaries_run_from_the_install_prefix(self):
        self.fake_integrations()
        log = self.root / "check-location"
        (self.bundle / "cv1touch").write_text(f"#!{sys.executable}\nimport sys\nfrom pathlib import Path\n"
                                              f"with Path({str(log)!r}).open('a') as f: print(sys.argv[0], file=f)\n")
        (self.bundle / "cv1touch").chmod(0o755)
        args = mock.Mock(prefix=self.prefix, artifacts=None, no_build=True, no_service=True, no_steamvr=False, no_gui=True)

        def stage(args, staging, status=None):
            for name in self.bundle.iterdir():
                shutil.copy2(name, staging / name.name)
            return staging

        with mock.patch.dict(os.environ, self.env), mock.patch.object(INSTALLER, "artifacts", side_effect=stage), \
                redirect_stderr(io.StringIO()), mock.patch("sys.stdout", io.StringIO()):
            INSTALLER.install(args)
        check = Path(log.read_text().splitlines()[0])
        self.assertEqual(check.parent.parent, self.prefix.resolve())
        self.assertTrue(check.parent.name.startswith(".cv1touch-staging-"))
        self.assertEqual([p.name for p in self.prefix.iterdir() if p.name.startswith(".cv1touch-staging")], [])

    def test_xdg_config_home_must_be_absolute(self):
        self.fake_integrations()
        for value in ("", "relative/config"):
            with self.subTest(value=value):
                self.env["XDG_CONFIG_HOME"] = value
                self.assertEqual(self.invoke(service=True).returncode, 0)
                self.assertTrue((self.root / ".config/systemd/user/cv1touchd.service").is_file())
                self.assertFalse(Path("relative").exists())
                self.assertEqual(self.invoke("--uninstall", service=True).returncode, 0)

    def test_upgrade_restarts_a_running_tray(self):
        (self.bundle / "cv1touch-gui").write_text(f"#!{sys.executable}\n")
        (self.bundle / "cv1touch-gui").chmod(0o755)
        self.env["XDG_DATA_HOME"] = str(self.root / "data")
        args = mock.Mock(prefix=self.prefix, artifacts=self.bundle, no_build=True, no_service=True, no_steamvr=True, no_gui=False)
        gui = self.prefix.resolve() / "bin/cv1touch-gui"
        with mock.patch.dict(os.environ, self.env), mock.patch("sys.stdout", io.StringIO()) as out, \
                mock.patch.object(INSTALLER, "tray_pids", return_value=[4242]) as pids, \
                mock.patch.object(INSTALLER, "restart_tray", return_value=True) as restart:
            INSTALLER.install(args)
            restart.assert_not_called()
            INSTALLER.install(args)
        pids.assert_called_once_with(gui)
        restart.assert_called_once_with(gui, [4242])
        self.assertNotIn("quit and reopen", out.getvalue())

    def test_restart_tray_signals_only_the_matched_tray(self):
        binary = Path("/prefix/bin/cv1touch-gui")
        clean = {k: v for k, v in os.environ.items() if k not in ("DISPLAY", "WAYLAND_DISPLAY")}

        def restart(env, popen=None, exited=True, matched=(7,), settle=None, session=True):
            launched = mock.Mock()
            launched.wait.side_effect = settle or subprocess.TimeoutExpired("gui", 1)
            with mock.patch.dict(os.environ, {**clean, **env}, clear=True), \
                    mock.patch.object(INSTALLER.os, "pidfd_open", side_effect=lambda pid: 100 + pid) as pidfd, \
                    mock.patch.object(INSTALLER.os, "close") as close, \
                    mock.patch.object(INSTALLER.os, "kill") as kill, \
                    mock.patch.object(INSTALLER, "tray_pids", return_value=list(matched)), \
                    mock.patch.object(INSTALLER, "same_session", return_value=session), \
                    mock.patch.object(INSTALLER.signal, "pidfd_send_signal") as send, \
                    mock.patch.object(INSTALLER.select, "select", side_effect=lambda r, w, x, t: (r if exited else [], [], [])), \
                    mock.patch.object(INSTALLER.subprocess, "run") as run, \
                    mock.patch.object(INSTALLER.subprocess, "Popen", side_effect=popen, return_value=launched) as start:
                result = INSTALLER.restart_tray(binary, [7, 8], wait=0)
            # No broadcast quit, no signal by bare PID, and every pidfd is closed.
            run.assert_not_called()
            kill.assert_not_called()
            self.assertEqual(sorted(c.args[0] for c in close.call_args_list), [100 + c.args[0] for c in pidfd.call_args_list])
            return result, send, start

        # PID 8 was reused by another process after discovery: it is not signalled.
        for env in ({"DISPLAY": ":0"}, {"WAYLAND_DISPLAY": "wayland-0"}):
            result, send, start = restart(env)
            self.assertTrue(result)
            send.assert_called_once_with(107, INSTALLER.signal.SIGTERM)
            self.assertEqual(start.call_args.args[0], [str(binary)])
        # Without a session to relaunch it in, the old tray keeps running.
        result, send, start = restart({})
        self.assertFalse(result)
        send.assert_not_called()
        # A tray in another desktop session keeps running.
        result, send, start = restart({"DISPLAY": ":0"}, session=False)
        self.assertFalse(result)
        send.assert_not_called()
        start.assert_not_called()
        # An old tray still running, a replacement that handed off and exited, or a failed launch
        # each leave the restart to the user instead of failing the install.
        result, _, start = restart({"DISPLAY": ":0"}, exited=False)
        self.assertFalse(result)
        start.assert_not_called()
        self.assertFalse(restart({"DISPLAY": ":0"}, settle=[0])[0])
        self.assertFalse(restart({"DISPLAY": ":0"}, popen=OSError)[0])

    def test_process_running_reads_proc_comm(self):
        proc = self.root / "proc"
        proc.mkdir()
        (proc / "self").mkdir()
        (proc / "self/comm").write_text("vrserver\n")
        (proc / "7").mkdir()  # exited or hidden: no comm
        (proc / "8").mkdir()
        (proc / "8/comm").write_text("vrserver-helper\n")
        self.assertFalse(INSTALLER.process_running("vrserver", proc))
        (proc / "9").mkdir()
        (proc / "9/comm").write_text("vrserver\n")
        self.assertTrue(INSTALLER.process_running("vrserver", proc))
        long = "cv1touch-long-program-name"
        (proc / "10").mkdir()
        (proc / "10/comm").write_text(long[:15] + "\n")
        self.assertTrue(INSTALLER.process_running(long, proc))
        with mock.patch.object(Path, "read_bytes", side_effect=OSError(errno.EMFILE, "too many open files")):
            with self.assertRaises(OSError):
                INSTALLER.process_running("vrserver", proc)

    def test_tray_pids_match_the_installed_executable(self):
        proc = self.root / "proc"
        binary = self.prefix / "bin/cv1touch-gui"
        for pid, exe in (("10", f"{binary} (deleted)"), ("11", str(binary)), ("12", "/usr/bin/cv1touch-gui"), ("self", str(binary))):
            (proc / pid).mkdir(parents=True)
            (proc / pid / "exe").symlink_to(exe)
            (proc / pid / "cmdline").write_bytes(f"{exe}\0".encode())
        (proc / "13").mkdir()
        # Pairing and setup windows are not the tray.
        for pid, arguments in (("14", "--pair\0"), ("15", "--setup\0pair\0"), ("16", "--open\0")):
            (proc / pid).mkdir()
            (proc / pid / "exe").symlink_to(binary)
            (proc / pid / "cmdline").write_bytes(f"{binary}\0{arguments}".encode())
        self.assertEqual(sorted(INSTALLER.tray_pids(binary, proc)), [10, 11, 16])

    def test_same_session_compares_the_desktop_environment(self):
        proc = self.root / "proc"
        env = {"DBUS_SESSION_BUS_ADDRESS": "unix:path=/run/user/1/bus", "DISPLAY": ":0"}
        for pid, text in (("20", "DBUS_SESSION_BUS_ADDRESS=unix:path=/run/user/1/bus\0DISPLAY=:0\0HOME=/x\0"),
                          ("21", "DBUS_SESSION_BUS_ADDRESS=unix:path=/run/user/2/bus\0DISPLAY=:0\0"),
                          ("22", "DBUS_SESSION_BUS_ADDRESS=unix:path=/run/user/1/bus\0DISPLAY=:1\0")):
            (proc / pid).mkdir(parents=True)
            (proc / pid / "environ").write_bytes(text.encode())
        clean = {k: v for k, v in os.environ.items() if k not in ("DBUS_SESSION_BUS_ADDRESS", "DISPLAY", "WAYLAND_DISPLAY")}
        with mock.patch.dict(os.environ, {**clean, **env}, clear=True):
            self.assertEqual([INSTALLER.same_session(pid, proc) for pid in (20, 21, 22, 23)], [True, False, False, False])

    def test_uninstall_removes_own_autostart_and_empty_directories(self):
        (self.bundle / "cv1touch-gui").write_text(f"#!{sys.executable}\n")
        (self.bundle / "cv1touch-gui").chmod(0o755)
        self.env["XDG_DATA_HOME"] = str(self.root / "data")
        self.assertEqual(self.invoke().returncode, 0)
        autostart = self.root / "config/autostart/cv1touch-gui.desktop"
        autostart.parent.mkdir(parents=True)
        gui = self.prefix.resolve() / "bin/cv1touch-gui"
        autostart.write_text(f'[Desktop Entry]\nExec="{gui}"\n')
        (self.prefix / "bin/empty-before").mkdir()
        settings = self.root / "config/cv1touch/settings.json"
        settings.parent.mkdir(parents=True)
        settings.write_text("{}")
        (self.prefix / "bin/other-tool").write_text("keep")
        self.assertEqual(self.invoke("--uninstall").returncode, 0)
        self.assertFalse(autostart.exists())
        self.assertTrue(settings.exists())
        self.assertFalse((self.prefix / "lib").exists())
        self.assertFalse((self.prefix / "share").exists())
        self.assertFalse((self.prefix / ".cv1touch-install.lock").exists())
        self.assertTrue((self.prefix / "bin/other-tool").exists())
        self.assertTrue((self.prefix / "bin/empty-before").is_dir())
        # Another installation's entry is left alone.
        self.assertEqual(self.invoke().returncode, 0)
        autostart.write_text("[Desktop Entry]\nExec=/usr/bin/cv1touch-gui\n")
        self.assertEqual(self.invoke("--uninstall").returncode, 0)
        self.assertTrue(autostart.exists())
        # An entry that cannot be decoded is left in place with a warning.
        self.assertEqual(self.invoke().returncode, 0)
        autostart.write_bytes(b"\xff\xfe")
        result = self.invoke("--uninstall")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("warning: left", result.stderr)
        self.assertTrue(autostart.exists())

    def test_autostart_is_kept_for_a_gui_this_installer_does_not_own(self):
        self.assertEqual(self.invoke("--no-gui").returncode, 0)
        gui = self.prefix.resolve() / "bin/cv1touch-gui"
        gui.write_text("separately installed")
        autostart = self.root / "config/autostart/cv1touch-gui.desktop"
        autostart.parent.mkdir(parents=True)
        autostart.write_text(f"[Desktop Entry]\nExec={INSTALLER.exec_arg(gui)}\n")
        self.assertEqual(self.invoke("--uninstall", "--no-gui").returncode, 0)
        self.assertTrue(autostart.exists())
        self.assertTrue(gui.exists())

    def test_a_lock_removed_while_waiting_is_taken_again(self):
        prefix = self.root / "lock-prefix"
        prefix.mkdir()
        waiting = threading.Event()
        real_flock = INSTALLER.fcntl.flock

        def flock(file, operation):
            waiting.set()
            real_flock(file, operation)

        held = []
        with INSTALLER.install_lock(prefix) as path:
            with mock.patch.object(INSTALLER, "fcntl", mock.Mock(flock=flock, LOCK_EX=INSTALLER.fcntl.LOCK_EX)):
                def waiter():
                    with INSTALLER.install_lock(prefix) as later:
                        held.append(later.exists())
                thread = threading.Thread(target=waiter)
                thread.start()
                self.assertTrue(waiting.wait(10))
                # As an uninstall does before releasing the lock.
                path.unlink()
        thread.join(10)
        self.assertFalse(thread.is_alive())
        # The waiter locked a file that is still in place, not the one removed under it.
        self.assertEqual(held, [True])

    def test_exec_arg_matches_the_desktop_app_escaping(self):
        self.assertEqual(INSTALLER.exec_arg(Path("/opt/cv1touch/cv1touch-gui")), "/opt/cv1touch/cv1touch-gui")
        self.assertEqual(INSTALLER.exec_arg(Path('/a b/100%/"x"\\$')), '"/a b/100%%/\\\\"x\\\\"\\\\\\\\\\\\$"')
        # A path differing only in quoting characters does not match.
        self.assertNotEqual(INSTALLER.exec_arg(Path('/a"b')), INSTALLER.exec_arg(Path("/ab")))

    def test_alias_omitted_by_a_later_bundle_stays_owned(self):
        self.assertEqual(self.invoke().returncode, 0)
        (self.bundle / "libopenhmd.so").unlink()
        self.assertEqual(self.invoke().returncode, 0)
        manifest = json.loads((self.prefix / "lib/cv1touch/install-manifest.json").read_text())
        self.assertIn("lib/cv1touch/libopenhmd.so", manifest["files"])
        self.assertEqual(self.invoke("--uninstall").returncode, 0)
        self.assertFalse((self.prefix / "lib/cv1touch/libopenhmd.so").exists())

    def test_previous_release_installer_accepts_this_installation(self):
        # The previous release runs from its own checkout.
        checkout = self.root / "previous"
        checkout.mkdir()
        repo = shlex.quote(str(SCRIPT.parents[1]))
        if subprocess.run(f"git -C {repo} rev-parse --verify --quiet v0.8.4^{{commit}}", shell=True, capture_output=True).returncode:
            self.skipTest("the v0.8.4 tag is not available")
        archive = subprocess.run(f"git -C {repo} archive v0.8.4 | tar -x -C {shlex.quote(str(checkout))}",
                                 shell=True, capture_output=True)
        if archive.returncode:
            self.skipTest("the v0.8.4 tag could not be archived")
        (self.bundle / "libopenhmd.so.0.1").write_bytes(b"fake-libopenhmd.so.0")
        self.assertEqual(self.invoke().returncode, 0)
        for name in ("libopenhmd.so", "libopenhmd.so.0.1"):
            (self.bundle / name).write_bytes(b"fake-libopenhmd.so.0")
        command = [sys.executable, str(checkout / "scripts/install.py"), "--prefix", str(self.prefix),
                   "--artifacts", str(self.bundle), "--no-steamvr", "--no-service"]
        rolled_back = subprocess.run(command, env=self.env, capture_output=True, text=True)
        self.assertEqual(rolled_back.returncode, 0, rolled_back.stderr)
        uninstalled = subprocess.run(command + ["--uninstall"], env=self.env, capture_output=True, text=True)
        self.assertEqual(uninstalled.returncode, 0, uninstalled.stderr)
        self.assertEqual([p for p in (self.prefix / "lib/cv1touch").iterdir()], [])

    def test_link_staging_leaves_other_files_alone(self):
        self.assertEqual(self.invoke().returncode, 0)
        lib = self.prefix / "lib/cv1touch"
        # Names earlier versions staged links at belong to whoever made them.
        bystander = lib / ".cv1touch-link-libopenhmd.so"
        bystander.write_text("not the installer's")
        self.assertEqual(self.invoke().returncode, 0)
        self.assertEqual(bystander.read_text(), "not the installer's")
        self.assertEqual([p.name for p in lib.iterdir() if p.name.startswith(".cv1touch-link-") and p != bystander], [])

    def test_partial_uninstall_still_removes_the_autostart_entry(self):
        (self.bundle / "cv1touch-gui").write_text(f"#!{sys.executable}\n")
        (self.bundle / "cv1touch-gui").chmod(0o755)
        self.env["XDG_DATA_HOME"] = str(self.root / "data")
        self.assertEqual(self.invoke().returncode, 0)
        autostart = self.root / "config/autostart/cv1touch-gui.desktop"
        autostart.parent.mkdir(parents=True)
        autostart.write_text(f"[Desktop Entry]\nExec={INSTALLER.exec_arg(self.prefix.resolve() / 'bin/cv1touch-gui')}\n")
        changed = self.prefix / "bin/cv1touchd"
        changed.write_text("changed")
        self.assertNotEqual(self.invoke("--uninstall").returncode, 0)
        self.assertFalse((self.prefix / "bin/cv1touch-gui").exists())
        self.assertFalse(autostart.exists())

    def test_library_backup_is_flushed_before_the_journal(self):
        self.assertEqual(self.invoke().returncode, 0)
        self.legacy_library("lib/cv1touch/libopenhmd.so.0.1", b"old library")
        (self.bundle / "libopenhmd.so.0.1").write_bytes(b"new")
        args = mock.Mock(prefix=self.prefix, artifacts=self.bundle, no_build=True, no_service=True, no_steamvr=True, no_gui=True)
        synced = []
        original = INSTALLER.os.fsync

        def fsync(descriptor):
            synced.append(os.readlink(f"/proc/self/fd/{descriptor}"))
            return original(descriptor)

        with mock.patch.dict(os.environ, self.env), mock.patch.object(INSTALLER.os, "fsync", side_effect=fsync), \
                mock.patch("sys.stdout", io.StringIO()):
            INSTALLER.install(args)
        journal = next(i for i, path in enumerate(synced) if path.endswith("journal.json.tmp"))
        backups = [i for i, path in enumerate(synced) if "/.cv1touch-transaction/backup-" in path]
        self.assertTrue(backups)
        self.assertLess(max(backups), journal)

    def test_membership_changing_upgrade_retains_ownership(self):
        relative = "lib/cv1touch/libopenhmd.so.0.1"
        self.assertEqual(self.invoke().returncode, 0)
        manifest = self.prefix / "lib/cv1touch/install-manifest.json"
        expected = self.legacy_library(relative, b"old library")
        result = self.invoke()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(json.loads(manifest.read_text())["files"].get(relative), expected)
        self.assertEqual((self.prefix / relative).read_bytes(), b"old library")
        # A retained managed copy becomes a link when the bundle names it again.
        (self.bundle / "libopenhmd.so.0.1").write_bytes(b"old library")
        result = self.invoke()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertTrue((self.prefix / relative).samefile(self.prefix / "lib/cv1touch/libopenhmd.so.0"))
        self.assertEqual(json.loads(manifest.read_text())["files"][relative], hashlib.sha256(b"fake-libopenhmd.so.0").hexdigest())
        result = self.invoke("--uninstall")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertFalse((self.prefix / relative).exists())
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
                self.assertEqual(self.invoke().returncode, 0)
                relative = "lib/cv1touch/libopenhmd.so.0.1"
                installed = self.prefix / relative
                manifest = self.prefix / "lib/cv1touch/install-manifest.json"
                expected = self.legacy_library(relative, b"original library")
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
                source.unlink()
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
            rule_dirs=[], usable=lambda: True, unshielded=lambda: False, gui=False, gui_skipped_rust=(1, 85),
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
