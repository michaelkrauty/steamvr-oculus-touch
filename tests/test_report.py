# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 michaelkrauty
"""`cv1touch report` with private directories, its zip read back by Python's own zipfile."""
import json
import os
from pathlib import Path
import struct
import subprocess
import sys
from socket_dir import SocketDirectory
import unittest
from unittest import mock
import zipfile

BINARY = os.environ.get("CV1TOUCH_TEST_BINARY")
LIBRARY_PATH = os.environ.get("CV1TOUCH_TEST_LIBRARY_PATH")


def vrserver_running():
    for comm in Path("/proc").glob("[0-9]*/comm"):
        try:
            if comm.read_bytes() == b"vrserver\n":
                return True
        except OSError:
            pass
    return False


VRSERVER_RUNNING = vrserver_running()


@unittest.skipUnless(BINARY and LIBRARY_PATH, "requires built CLI and native library path")
@unittest.skipIf(VRSERVER_RUNNING, "SteamVR (vrserver) is running on this machine")
class ReportTests(unittest.TestCase):
    def setUp(self):
        temporary = SocketDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.journal = b"fixture: cv1touchd started\nfixture: controller waiting\n"
        self.mock_bin = self.root / "bin"
        self.mock_bin.mkdir()
        journalctl = self.mock_bin / "journalctl"
        journalctl.write_text("#!/bin/sh\nprintf '%s\\n' 'fixture: cv1touchd started' "
                              "'fixture: controller waiting'\n")
        journalctl.chmod(0o755)
        self.env = dict(os.environ, HOME=str(self.root), XDG_CONFIG_HOME=str(self.root / "config"),
                        XDG_STATE_HOME=str(self.root / "state"), XDG_RUNTIME_DIR=str(self.root / "run"),
                        XDG_DATA_HOME=str(self.root / "data"), CV1TOUCH_STEAM_ROOT=str(self.root / "steam"),
                        CV1TOUCH_STEAMVR=str(self.root / "steamvr"), LD_LIBRARY_PATH=LIBRARY_PATH)
        self.config = self.root / "config/cv1touch"
        self.state = self.root / "state/cv1touch"
        self.config.mkdir(parents=True)
        (self.state / "logs").mkdir(parents=True)
        (self.root / "steam/logs").mkdir(parents=True)

    def report(self, out, success=True):
        env = dict(self.env, PATH=str(self.mock_bin))
        result = subprocess.run([BINARY, "report", "--out", str(out)], env=env, cwd=self.root,
                                capture_output=True, text=True, timeout=120)
        self.assertEqual(result.returncode == 0, success, result.stdout + result.stderr)
        return result

    def test_logs_settings_and_a_summary_in_one_zip(self):
        (self.config / "settings.json").write_text('{"prediction_percent": 0}\n')
        (self.config / "calibration.json.bak-1").write_text("an old calibration\n")
        (self.state / "imu-biases.json").write_text("{}\n")
        (self.state / "capture.rec").write_bytes(b"\0" * 1000)
        for t in (1000, 1001, 1002, 1003):
            (self.state / f"dropout-{t}-right.rec").write_bytes(b"CV1TREC\0" + bytes([t % 256]) * 100)
        (self.state / "logs/cv1touchd.log").write_text("2026-10-14T17:05:03.123Z cv1touchd: started\n")
        (self.state / "logs/cv1touchd.1.log").write_text("an earlier run\n")
        for name in ("installer.log", "uninstaller.log", "finish-setup.log", "finish-setup.previous.log"):
            (self.state / "logs" / name).write_text(f"{name}: test diagnostics\n")
        (self.root / "steam/logs/vrserver.txt").write_text("driver_cv1touch: connected\n")
        out = self.root / "report.zip"
        printed = self.report(out).stdout
        self.assertIn("Send that file to whoever is helping you", printed)
        self.assertIn("redacted automatically", printed)
        self.assertEqual(out.stat().st_mode & 0o777, 0o600)
        with zipfile.ZipFile(out) as archive:
            self.assertIsNone(archive.testzip())
            for name in ("installer.log", "uninstaller.log", "finish-setup.log", "finish-setup.previous.log"):
                self.assertEqual(archive.read(f"logs/{name}"), f"{name}: test diagnostics\n".encode())
            names = set(archive.namelist())
            for name in ("report.txt", "config/settings.json", "state/imu-biases.json",
                         "logs/cv1touchd.log", "logs/cv1touchd.1.log", "steamvr/vrserver.txt"):
                self.assertIn(name, names)
            # backups and recordings are listed, not sent: but for the newest three dropouts'
            dropouts = {f"state/dropout-{t}-right.rec" for t in (1001, 1002, 1003)}
            self.assertTrue(dropouts <= names, names)
            self.assertEqual(archive.read("state/dropout-1003-right.rec"), b"CV1TREC\0" + bytes([1003 % 256]) * 100)
            self.assertFalse(any("bak" in n or (n.endswith(".rec") and n not in dropouts) for n in names), names)
            self.assertEqual(archive.read("config/settings.json"), b'{"prediction_percent": 0}\n')
            self.assertEqual(archive.read("steamvr/vrserver.txt"), b"driver_cv1touch: connected\n")
            summary = archive.read("report.txt").decode()
            self.assertIn("logs/journal.txt", names)
            self.assertTrue(archive.read("logs/journal.txt") == self.journal,
                            "the archive must contain the private journal fixture")
        for section in ("Checks (cv1touch doctor)", "Oculus USB devices (vendor 2833)", "Programs",
                        "Daemon status", "Setup (cv1touch setup --check --json)"):
            self.assertIn(section, summary)
        self.assertIn("FAIL daemon: cv1touchd isn't running. Choose Start daemon in cv1touch (or run systemctl --user start cv1touchd).",
                      summary)
        self.assertNotIn("skipped: daemon isn't running", summary)  # the daemon being down is the one cause given
        self.assertIn("cv1touchd: not answering", summary)
        self.assertIn("SteamVR (vrserver): not running", summary)
        self.assertIn("calibration.json.bak-1  19 bytes", summary)
        self.assertIn("capture.rec  1000 bytes", summary)

    def test_an_interrupted_log_rotation_is_listed_by_name_and_size(self):
        logs = self.state / "logs"
        staging = logs / "cv1touchd.log.rotation"
        staging.mkdir()
        (staging / "cv1touchd.log").write_text("an old log\n")
        (staging / "unrelated").write_text("not a log")
        (logs / "cv1touchd.log").write_text("the current log\n")
        out = self.root / "report.zip"
        self.report(out)
        with zipfile.ZipFile(out) as archive:
            summary = archive.read("report.txt").decode()
            # names and sizes only: the staged files are not sent
            self.assertFalse(any("rotation" in n or "unrelated" in n for n in archive.namelist()))
        self.assertNotIn(str(self.root), summary)
        self.assertIn("<HOME>/state/cv1touch/logs:", summary)
        self.assertIn("  cv1touchd.log  16 bytes", summary)
        self.assertIn("  cv1touchd.log.rotation/", summary)
        self.assertIn("<HOME>/state/cv1touch/logs/cv1touchd.log.rotation:", summary)
        self.assertIn("  cv1touchd.log  11 bytes", summary)
        self.assertIn("  unrelated  9 bytes", summary)
        self.assertNotIn("not a log", summary)

    def test_report_redacts_paths_serials_hostnames_and_network_addresses(self):
        (self.config / "calibration.json").write_text(
            json.dumps({"sensors": [{"serial": "WMTD000A000002"}, {"serial": "WMTD000A000001"}]}) + "\n"
        )
        (self.config / "registration.json").write_text(
            json.dumps({"reference": "LHR-AABBCCDD", "tracking_base": "LHB-11223344"}) + "\n"
        )
        (self.root / "steam/logs/vrserver.txt").write_text(
            "Fri Dec 04 2026 15:45:08.379695 [Info] - SVLDataLinkTransferUDP::Init 192.168.1.50 dev eno1\n"
            "serial number 'CV1T-LEFT' and serial number 'LHB-11223344' and serial number '80CF1234ABCD99'\n"
            f"loaded from {self.root}/steam/drivers and C:\\Users\\Alice\\AppData\n"
        )
        journalctl = self.mock_bin / "journalctl"
        journalctl.write_text(
            "#!/bin/sh\n"
            "printf '%s\\n' '2026-12-04T16:00:00.123456-0700 myhost cv1touchd[99]: WMTD000A000002 active'\n"
        )
        journalctl.chmod(0o755)
        out = self.root / "redacted.zip"
        self.report(out)
        with zipfile.ZipFile(out) as archive:
            summary = archive.read("report.txt").decode()
            cal = archive.read("config/calibration.json").decode()
            reg = archive.read("config/registration.json").decode()
            vr = archive.read("steamvr/vrserver.txt").decode()
            journal = archive.read("logs/journal.txt").decode()
        all_text = "\n".join((summary, cal, reg, vr, journal))
        for secret in (str(self.root), "Alice", "myhost", "WMTD000A000002", "WMTD000A000001",
                       "LHR-AABBCCDD", "LHB-11223344", "80CF1234ABCD99", "192.168.1.50"):
            self.assertNotIn(secret, all_text, f"secret leaked: {secret}")
        self.assertIn("SENSOR-1", cal)
        self.assertIn("SENSOR-2", cal)
        self.assertIn("SENSOR-2 active", journal)
        self.assertIn("<HOST>", journal)
        self.assertIn("LHR-1", reg)
        self.assertIn("LHB-1", reg)
        self.assertIn("serial number 'CV1T-LEFT'", vr)
        self.assertIn("serial number 'LHB-1'", vr)
        self.assertIn("serial number 'DEVICE-1'", vr)
        self.assertIn("SVLDataLinkTransferUDP::Init <IP>", vr)
        self.assertIn("<HOME>/steam/drivers", vr)
        self.assertIn("C:\\Users\\<USER>\\AppData", vr)

    def test_a_missing_or_non_executable_stub_cannot_reach_the_host_journal(self):
        host_bin = self.root / "host-bin"
        host_bin.mkdir()
        decoy = host_bin / "journalctl"
        decoy.write_text("#!/bin/sh\nprintf '%s\\n' called > \"${0%/*}/ran\"\n"
                         "printf '%s\\n' 'decoy journal'\n")
        decoy.chmod(0o755)
        marker = host_bin / "ran"
        stub = self.mock_bin / "journalctl"
        contents = stub.read_bytes()
        for broken in ("missing", "not-executable"):
            with self.subTest(stub=broken):
                marker.unlink(missing_ok=True)
                if broken == "missing":
                    stub.unlink()
                else:
                    stub.chmod(0o600)
                try:
                    out = self.root / f"{broken}.zip"
                    with mock.patch.dict(os.environ, PATH=str(host_bin)):
                        self.report(out)
                    self.assertFalse(marker.exists(), "the host journal command must never run")
                    with zipfile.ZipFile(out) as archive:
                        self.assertNotIn("logs/journal.txt", archive.namelist())
                        self.assertIn("the daemon's journal:", archive.read("report.txt").decode())
                finally:
                    stub.write_bytes(contents)
                    stub.chmod(0o755)

    def test_journal_streaming_preserves_tails_arguments_and_failed_exit(self):
        limit = 4 << 20
        source = self.root / "journal-input"
        invocation = self.root / "journal-invocation"
        finished = self.root / "journal-finished"
        stub = self.mock_bin / "journalctl"
        for index, (data, code) in enumerate([
                (b"", 0),
                (b"x" * (limit - 1) + b"\n", 0),
                (b"prefix\n" + b"x" * (limit - 1) + b"\n", 0),
                (b"abc\n" * (limit // 2) + b"end", 0),
                (b"x" * (limit + 1), 0),
                (b"x" * (limit + 1) + b"\n", 0),
                (b"discarded\n" * (limit // 4), 7),
        ]):
            with self.subTest(size=len(data), code=code):
                source.write_bytes(data)
                finished.unlink(missing_ok=True)
                stub.write_text(f"#!{sys.executable}\n" +
                                "import json, os, sys\n" +
                                "from pathlib import Path\n" +
                                f"Path({str(invocation)!r}).write_text(json.dumps(\n" +
                                "    dict(argv=sys.argv[1:], pid=os.getpid())))\n" +
                                "assert sys.stdin.buffer.read() == b''\n" +
                                "sys.stderr.buffer.write(b'ignored error' * 16384)\n" +
                                f"with open({str(source)!r}, 'rb') as source:\n" +
                                "    while chunk := source.read(16384):\n" +
                                "        sys.stdout.buffer.write(chunk)\n" +
                                "sys.stdout.buffer.flush()\n" +
                                f"Path({str(finished)!r}).touch()\n" +
                                f"sys.exit({code})\n")
                out = self.root / f"journal-{index}.zip"
                self.report(out)
                called = json.loads(invocation.read_text())
                self.assertEqual(called["argv"], ["--user", "_COMM=cv1touchd",
                                                 "--since", "7 days ago",
                                                 "--no-pager", "-o", "short-iso-precise"])
                self.assertTrue(finished.exists(), "the entire producer must be drained")
                with self.assertRaises(ProcessLookupError):
                    os.kill(called["pid"], 0)
                with zipfile.ZipFile(out) as archive:
                    if code:
                        self.assertNotIn("logs/journal.txt", archive.namelist())
                        self.assertIn("the daemon's journal: journalctl exit status: 7",
                                      archive.read("report.txt").decode())
                        continue
                    # Independent full-buffer reference, including the overlong-line fallback.
                    start = max(0, len(data) - limit)
                    if start and data[start - 1:start] != b"\n":
                        newline = data.find(b"\n", start)
                        if 0 <= newline < len(data) - 1:
                            start = newline + 1
                    expected = data[start:]
                    if len(data) > limit:
                        expected = f"[the first {start} bytes are left out]\n".encode() + expected
                    self.assertEqual(archive.read("logs/journal.txt"), expected)

    def test_recording_summaries_read_old_and_skip_count_headers(self):
        path = self.root / "synthetic.rec"
        payload = struct.pack("<I", 1) + bytes([12]) + bytes(63)
        record = struct.pack("<HHIQ", 2, 0, len(payload), 1000) + payload
        for skipped in (0, 7):
            with self.subTest(skipped=skipped):
                path.write_bytes(struct.pack("<8sIIQQ", b"CV1TREC\0", 2, 32, 1000, skipped) + record)
                result = subprocess.run([BINARY, "rec-summary", str(path)], env=self.env,
                                        capture_output=True, text=True, timeout=30)
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
                self.assertIn("{2: 1}", result.stdout)
                if skipped:
                    self.assertIn("flight recorder: 7 reports or commands skipped in the saved window", result.stdout)
                else:
                    self.assertNotIn("skipped", result.stdout)

    def test_an_unknown_skip_count_is_labelled_in_summaries(self):
        path = self.root / "unknown-skips.rec"
        path.write_bytes(struct.pack("<8sIIQQ", b"CV1TREC\0", 2, 32, 1000, (1 << 64) - 1))
        result = subprocess.run([BINARY, "rec-summary", str(path)], env=self.env,
                                capture_output=True, text=True, timeout=30)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("flight recorder: some reports or commands may be missing from the saved window", result.stdout)
        self.assertNotIn(str((1 << 64) - 1), result.stdout)

    def test_an_existing_file_is_left_alone(self):
        out = self.root / "report.zip"
        out.write_bytes(b"someone else's file")
        error = self.report(out, success=False).stderr
        self.assertIn(f"There is already a file at {out}", error)
        self.assertIn("--out", error)
        self.assertEqual(out.read_bytes(), b"someone else's file")


if __name__ == "__main__":
    unittest.main()
