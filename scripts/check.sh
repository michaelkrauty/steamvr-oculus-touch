#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 michaelkrauty
# Build and run hardware-independent Rust and native regressions.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
# Keep Python unit tests from writing tests/__pycache__ and invalidating build.rs.
export PYTHONDONTWRITEBYTECODE=1
python3 -m unittest discover -s tests -p test_release.py
python3 -m unittest discover -s tests -p test_windows_bundle.py
python3 -m unittest discover -s tests -p test_install.py
export CARGO_BUILD_JOBS="${CARGO_BUILD_JOBS:-4}"
cargo fmt --all --check
cargo clippy --locked --all-targets -- -D warnings
cargo test --locked --all-targets
python3 -m unittest discover -s tests -p test_eval_no_data.py
messages=$(mktemp)
socket_tests=
trap 'rm -f -- "$messages"; rm -rf -- "${socket_tests:-}"' EXIT
# On Linux, audit every intentional abort. The cargo test above already built the
# test harness; --no-run only reprints its artifact path and the native directory
# its build script compiled in (CV1TOUCH_NATIVE_DIR), so the audit runs the native
# abort fixtures from the same engine build the harness uses.
if [ "$(uname -s)" = Linux ]; then
  cargo test --locked --all-targets --no-run --message-format=json > "$messages"
  audit=$(python3 - "$messages" <<'PY'
import json, sys
from pathlib import Path
harnesses, natives = set(), set()
for line in Path(sys.argv[1]).read_text().splitlines():
    event = json.loads(line)
    target = event.get("target", {})
    if (event.get("reason") == "compiler-artifact"
            and target.get("name") == "cv1touchd"
            and "bin" in target.get("kind", [])
            and event.get("profile", {}).get("test") is True
            and event.get("executable")):
        harnesses.add(event["executable"])
    if event.get("reason") == "build-script-executed":
        natives.update(value for name, value in event.get("env", [])
                       if name == "CV1TOUCH_NATIVE_DIR")
if len(harnesses) != 1:
    raise SystemExit("Cargo did not report exactly one cv1touchd test executable")
if len(natives) != 1:
    raise SystemExit("Cargo did not report exactly one native directory for the tests")
print(harnesses.pop())
print(natives.pop())
PY
)
  daemon_test=${audit%%$'\n'*}
  native_test=${audit#*$'\n'}
  # build.rs builds only what Cargo needs; the audit also runs native test fixtures
  meson compile -C "$native_test"
  for native_bin in \
    tests/test_native_log_reentry \
    tests/test_native_assert_routed \
    tests/test_native_assert_standalone
  do
    if [ ! -x "$native_test/$native_bin" ]; then
      echo "expected-abort audit: missing $native_test/$native_bin" >&2
      exit 1
    fi
  done
  python3 tests/check_expected_aborts.py "$daemon_test" "$native_test"
fi
cargo build --locked --release --bins --message-format=json > "$messages"
# Cargo reports the actual executable location, including custom target directories
# and an explicitly selected native target triple.
daemon=$(python3 - "$messages" <<'PY'
import json, sys
from pathlib import Path
matches = set()
for line in Path(sys.argv[1]).read_text().splitlines():
    event = json.loads(line)
    if (event.get("reason") == "compiler-artifact"
            and event.get("target", {}).get("name") == "cv1touchd"
            and "bin" in event.get("target", {}).get("kind", [])
            and event.get("executable")):
        matches.add(event["executable"])
if len(matches) != 1:
    raise SystemExit("Cargo did not report exactly one cv1touchd executable")
print(matches.pop())
PY
)
native=$(cat "$(dirname "$daemon")/cv1touch-native-dir")
if [ "$(uname -s)" = Linux ]; then
  library="$native/third_party/openhmd/libopenhmd.so"
  test -f "$library" || { echo "Missing OpenHMD library: $library" >&2; exit 1; }
  dynamic=$(readelf -d "$library")
  printf '%s\n' "$dynamic"
  [[ $dynamic == *'(NEEDED)'* ]] || { echo 'OpenHMD has no dynamic dependencies' >&2; exit 1; }
  closure=$(ldd "$library")
  printf '%s\n' "$closure"
  if printf '%s\n%s\n' "$dynamic" "$closure" | grep -Ei 'not found|libopencv|libstdc\+\+|libc\+\+'; then
    echo 'OpenHMD has missing or forbidden dependencies' >&2
    exit 1
  fi
  echo 'OpenHMD dependency check passed'
fi
meson test -C "$native" --print-errorlogs
# Cargo and meson test build only what they run; the clock contracts below need these too.
meson compile -C "$native" test_native_clock_pose test_rust_clock_pose
# The SteamVR driver against the daemon's own shared-memory and control code.
cargo run --locked --release --example driver_contract -- "$native/driver/test_daemon_contract"
# Native Hand timestamps through the shared ABI into the actual pose builder.
cargo run --locked --release --example native_clock_pose -- "$native/driver/test_native_clock_pose"
# Actual Rust Pipeline -> actual daemon apply_tracked -> actual driver pose builder.
python3 scripts/check_rust_clock.py "$native/driver/test_rust_clock_pose"
readelf -d "$daemon" | grep -F '$ORIGIN/../lib/cv1touch' >/dev/null
CV1TOUCH_TEST_DAEMON="$daemon" CV1TOUCH_TEST_BINARY="$(dirname "$daemon")/cv1touch" CV1TOUCH_TEST_LIBRARY_PATH="$native/third_party/openhmd" python3 -m unittest discover -s tests -p test_runtime_dir.py
CV1TOUCH_TEST_BINARY="$(dirname "$daemon")/cv1touch" CV1TOUCH_TEST_LIBRARY_PATH="$native/third_party/openhmd" python3 -m unittest discover -s tests -p test_driver_package.py
CV1TOUCH_TEST_BINARY="$(dirname "$daemon")/cv1touch" CV1TOUCH_TEST_LIBRARY_PATH="$native/third_party/openhmd" python3 -m unittest discover -s tests -p test_setup.py
CV1TOUCH_TEST_BINARY="$(dirname "$daemon")/cv1touch" CV1TOUCH_TEST_LIBRARY_PATH="$native/third_party/openhmd" python3 -m unittest discover -s tests -p test_report.py
# Exercise every socket fixture with a long base even when the caller's TMPDIR is short.
# All files stay in a private tree under this build's output and are removed by the trap.
socket_tests=$(mktemp -d "$(dirname "$daemon")/socket-tests.XXXXXX")
chmod 700 "$socket_tests"
long_tmp="$socket_tests/$(printf '%080d' 0)"
mkdir -m 700 "$long_tmp"
(
    export TMPDIR="$long_tmp"
    echo "Checking socket suites with a long TMPDIR"
    cargo test --locked --lib -- socket_dir control platform supervise
    cargo test --locked --bin cv1touch
    cargo test --locked --bin cv1touchd -- --skip hotplug_explorer
    cargo test --locked --test daemon_logging --test settings_load
    meson test -C "$native" --print-errorlogs
    cargo run --locked --release --example driver_contract -- "$native/driver/test_daemon_contract"
    CV1TOUCH_TEST_DAEMON="$daemon" CV1TOUCH_TEST_BINARY="$(dirname "$daemon")/cv1touch" CV1TOUCH_TEST_LIBRARY_PATH="$native/third_party/openhmd" python3 -m unittest discover -s tests -p test_runtime_dir.py
    CV1TOUCH_TEST_BINARY="$(dirname "$daemon")/cv1touch" CV1TOUCH_TEST_LIBRARY_PATH="$native/third_party/openhmd" python3 -m unittest discover -s tests -p test_setup.py
    CV1TOUCH_TEST_BINARY="$(dirname "$daemon")/cv1touch" CV1TOUCH_TEST_LIBRARY_PATH="$native/third_party/openhmd" python3 -m unittest discover -s tests -p test_report.py
)
