# Setup

This guide covers Linux. For Windows, see [cv1touch on Windows](windows.md); the calibration guide is the same on both.

## Build dependencies

You need Rust 1.95 or newer for the default install with the desktop app (or Rust 1.85 or newer with `--no-gui`), Meson 1.3 or newer and Python 3.9 or newer. If your distribution's Rust is older, install it with [rustup](https://www.rust-lang.org/tools/install). The OpenVR headers and the modified OpenHMD engine are vendored.

Debian or Ubuntu:

```sh
sudo apt install build-essential pkg-config meson ninja-build clang libclang-dev libhidapi-dev libusb-1.0-0-dev libjpeg-dev python3
```

Arch Linux:

```sh
sudo pacman -S --needed base-devel rust meson ninja clang hidapi libusb libjpeg-turbo python
```

Fedora:

```sh
sudo dnf install gcc-c++ libstdc++-static cargo meson ninja-build clang hidapi-devel libusb1-devel libjpeg-turbo-devel python3
```

CI builds on Ubuntu 24.04 and Fedora 44. Native libraries are linked dynamically, so build on the system you run it on. Cargo needs internet access to fetch the locked crates.

## Device access

Run the daemon as your desktop user, never as root. Install the udev rule once:

```sh
sudo install -m 0644 udev/70-cv1touch.rules /etc/udev/rules.d/70-cv1touch.rules
sudo udevadm control --reload-rules
```

Then reconnect the headset (or FreeTouch dongle) and sensors. The rule gives the user at the local seat access to the Oculus USB/hidraw devices and the FreeTouch dongle's serial port through logind (and tells ModemManager not to probe the dongle). A remote or headless session needs group permissions set up by an administrator instead.

Spread the sensors across USB controllers. If a sensor's video keeps stopping, `cv1touch doctor` says when it ran out of USB bandwidth.

## Priority limits (optional)

On Linux, `cv1touchd` asks rtkit to raise the priority (nice level) of its radio and USB threads; it does not use real-time scheduling. rtkit can take that priority away while the computer is overloaded; the daemon then asks again. With these limits installed, the daemon sets the priority itself and keeps its memory from being swapped out:

```sh
sudo install -D -m 0644 systemd/cv1touch-user-limits.conf "/etc/systemd/system/user@$(id -u).service.d/cv1touch-limits.conf"
sudo install -D -m 0644 systemd/cv1touchd-limits.conf /etc/systemd/user/cv1touchd.service.d/cv1touch-limits.conf
```

Then restart the computer. Both files are needed: a user service cannot exceed the limits of its user manager.

## Install

If you use SteamVR, start it once so it writes where it is installed, then quit it. For Monado, see [cv1touch with Monado](monado.md).

Run `python3 scripts/install.py` from a clone of the `v0.10.0` tag or an extracted [v0.10.0 source archive](https://github.com/michaelkrauty/steamvr-oculus-touch/releases/tag/v0.10.0). It installs:

| Location | Contents |
| --- | --- |
| `~/.local/bin/cv1touch`, `cv1touchd`, `cv1touch-gui` | Command-line tool, daemon and desktop app |
| `~/.local/lib/cv1touch` | Engine library, driver package, install manifest |
| `$XDG_DATA_HOME/cv1touch/steamvr/cv1touch` | The driver SteamVR loads (default `~/.local/share`) |
| `$XDG_DATA_HOME/applications/cv1touch-gui.desktop`, `icons/hicolor/*/apps/cv1touch-gui.png` | Desktop menu entry and icons |
| `$XDG_CONFIG_HOME/systemd/user/cv1touchd.service` | User service (default `~/.config`) |

It also turns on SteamVR's `activateMultipleDrivers` setting, keeping a backup of the previous settings. It refuses to overwrite files it did not install or that were changed since.

Options (`python3 scripts/install.py --help`):

- `--prefix PATH`: install the binaries and library somewhere other than `~/.local`.
- `--no-gui`: do not build or install the desktop app (`cv1touch-gui`) or its desktop entry.
- `--no-service`: do not install or restart the systemd user service.
- `--no-steamvr`: do not register the SteamVR driver. Without SteamVR installed, the installer skips it by itself and installs the rest, for use with [Monado](monado.md).
- `--no-build`, `--target-dir PATH`: reuse an existing release build.
- `--artifacts DIR`: install a prepared bundle instead of building.
- `--uninstall`: remove what the installer installed. The installer keeps a copy of itself as `lib/cv1touch/install.py` under the prefix, so it can uninstall without the source folder.

If the installer cannot find SteamVR, set `CV1TOUCH_STEAMVR` to the SteamVR folder, and `CV1TOUCH_STEAM_ROOT` to the Steam folder that holds `config/steamvr.vrsettings`. If it says SteamVR's Oculus Touch input profile is missing, have Steam verify SteamVR's files and run it again.

The driver's input profile is built at install time from SteamVR's own Oculus Touch profile. SteamVR shows the controllers as **Oculus Touch (cv1touch)**, which uses each game's Oculus Touch bindings and adds the right controller's Oculus button.

## Pair controllers

Each controller must be paired to the radio in use, a CV1 headset or a [FreeTouch dongle](no-headset.md); controllers bought with a headset are usually paired to it. Open **cv1touch** and choose **Settings → Pair controllers** (or **Pair controllers…** from the tray menu) to check and pair them. It stops and restarts the daemon for you.

From the command line, stop the daemon first since pairing uses the radio:

```sh
cv1touch stop
cv1touch pair --check
cv1touch pair
systemctl --user start cv1touchd
```

To enter pairing mode, hold Menu (☰) and Y on the left controller, or the Oculus button and B on the right one, until its light blinks. Pairing replaces that controller's previous radio pairing. Other controllers stay paired. To choose the radio for this session, use `cv1touch pair --radio headset` or `cv1touch pair --radio dongle`.

With a [FreeTouch dongle](no-headset.md), click **Pair controller** or press Enter in the terminal for each controller. The dongle pairs the next controller that asks. It cannot list pairings, so `--check` shows the dongle's details instead. Once the dongle starts listening, it cannot stop early. If you finish the session while it is listening, keep controllers out of pairing mode until the 60-second window closes. The app waits for the result before restarting tracking.

With a CV1 headset, `--check` shows which controllers answer (wake them first), `--listen` lists requests without pairing, and `--normal` returns a headset left in pairing mode to normal. `cv1touch pair` asks before pairing each controller, returns the headset to normal at the end or on Ctrl+C, and saves before and after records in `$XDG_STATE_HOME/cv1touch/pairing/` (on Windows, `%LOCALAPPDATA%\cv1touch\state\pairing\`). Two awake controllers of the same hand interfere on a headset. The daemon puts the one you set down to sleep within a few seconds. Until the daemon sees it wake or its battery is removed, it will sleep after a second of stillness.

Both radios support `--check --json` for machine-readable output and `--events` for graphical front ends.

### Controller radio

Automatic uses the connected radio. With both connected, it prefers the one most recently paired or used with your controllers, defaulting to the headset. If the first radio cannot open, the daemon tries the other. To choose, run `cv1touch radio auto|headset|dongle`, use the desktop app's **Settings** tab, or set `CV1TOUCH_RADIO=auto|headset|dongle`. `cv1touch radio` shows the radio in use.

## Guided setup

Open **cv1touch** from your application menu (or run `cv1touch-gui --open`) and choose **Set up…** to calibrate and align your Touch controllers. The setup wizard walks you through every step from start to finish. From the command line, make sure the daemon is running and run:

```sh
cv1touch setup
```

In the terminal, press Enter to start each stage or `q` to quit; with your hands full, A on the right controller starts steps in both the desktop app and the terminal. Timed steps start with one haptic pulse and beep and end with two. Setup remembers finished stages in `~/.local/state/cv1touch/setup.json`, so running it again continues where you left off. It never pairs controllers, changes firmware or permissions, or restarts services.

1. **Sensor positions** (60 s): slowly wave both controllers around the whole play area, high and low, near and far from each sensor, turning your wrists so the rings face every way. Views shared by two sensors matter most. The same recording also levels the floor and lines up the controller drawn in VR with the real one.
2. **Buttons and sticks**: release everything, pull both triggers fully, squeeze both grips fully, then circle both sticks against their edges. See [input calibration](input-calibration.md).
3. **Headset alignment** (about 15 s of head movement): needs SteamVR (or [Monado](monado.md)) running with your headset tracking. The guide checks the buttons and haptics first, then explains the whole procedure, since you will not see the screen:
   1. Put on the headset and press A on the right controller. A 10-second countdown of pulses follows; nothing is logged yet.
   2. During the countdown, press the controllers firmly against the headset, anywhere on it (one on each side is easiest), without covering its sensors or cameras. From the end of the countdown, keep them from sliding or twisting.
   3. After two quick pulses, look down and up, tilt your head toward each shoulder, then look over your left shoulder and over your right shoulder, as far as is comfortable.
   4. One long pulse ends logging; if it does not come, look further down and up and tilt your head further. To cancel at any time, take a controller off the headset and press B on the right controller.

   If a controller turns on the headset by more than about 3 degrees, logging stops with three pulses and the guide offers to try again. `cv1touch setup --no-slip-check` turns that check off.

**Floor level** and **Controller model** show up as steps of their own only when Sensor positions could not do them, for example when SteamVR's controller models were missing: Floor level is 30 s of waving both controllers where the sensors see them, and Controller model is 5 s of keeping both controllers awake.

Other forms:

- `cv1touch setup --check` lists each stage's state without starting anything (`--json` for scripts).
- `cv1touch setup --events` runs the same guide for a graphical front end: one JSON object per line on standard output and line commands such as `run sensors` or `quit` on standard input.
- `cv1touch setup --redo STAGE` redoes `sensors`, `floor`, `model`, `buttons` or `headset`; `floor` and `model` redo just that part of Sensor positions. Once setup is complete, plain `cv1touch setup` also offers Sensor positions, Buttons and sticks and Headset alignment by number. Redoing Sensor positions keeps Headset alignment when the sensors are where they were; if one moved, Headset alignment is needed again. Redo Headset alignment for a new headset or when the headset's tracking has moved. The `--quick` option of earlier versions is still accepted and changes nothing.

A stage saved before you used the guide shows as "saved earlier, not verified". Choose **Keep saved** (or press `k` in the terminal) only if tracking already looks right; otherwise redo it.

Headset alignment measures the base station SteamVR tracks the headset from. When SteamVR sees more than one station, the driver sets SteamVR's `driver_lighthouse.primarybasestation` to that station from the next SteamVR start, and removes the setting when SteamVR closes. It never changes a value you set. To turn this off, run `cv1touch pin-base-station off`; `cv1touch pin-base-station on` turns it back on.

### Headsets without base stations

With Monado instead of SteamVR, Headset alignment reads the headset through OpenXR; see [cv1touch with Monado](monado.md).

Any headset that works in SteamVR can be used, including Quest over Steam Link, Virtual Desktop or ALVR, Rift S, PSVR2 and Windows Mixed Reality. Keep the headset's own controllers asleep or out of the way while playing with CV1 Touch, and avoid covering the headset's tracking sensors while holding Touch controllers against it during alignment.

Because there are no fixed base stations, cv1touch follows the headset's live SteamVR universe ID so the controllers stay visible if the headset starts a new tracking space (for example after a boundary reset or a new wireless session). If the tracking space changed, `cv1touch doctor`, `cv1touch status` and `cv1touch-gui` warn you so you can redo Headset alignment (about 15 seconds) if your hands appear offset.

On Quest, use SteamVR's seated or standing recenter rather than the headset's own recenter button when possible; in Virtual Desktop, enabling **Stage Tracking** keeps the play space anchored across sessions.

The CV1 headset, or a [FreeTouch dongle](no-headset.md), supplies the radio link; your other VR headset supplies the reference pose.

After setup, check both hands in SteamVR. `cv1touch input-test` checks the buttons, triggers and sticks while a VR app has focus.

## Bind the right Oculus button

Nothing is bound to the right controller's Oculus button until you bind it, game by game:

1. If the game uses OpenXR, start it first; otherwise its binding page says "Unable to load action manifest".
2. In SteamVR, open **Settings**, **Controllers**, **Manage Controller Bindings**.
3. Choose the game and edit its current binding.
4. On the right hand, choose **Oculus Button** and pick an action. Save.

The left Menu button stays SteamVR's dashboard button.

## Sensors that move

A sensor that is bumped or moved is placed again automatically while at least two other sensors stay put. Keep playing with the controllers in its view; it takes about a minute of movement. The new pose is saved to the calibration with a backup of the old file. Redo Sensor positions only when `cv1touch doctor` says to.

## Add or remove sensors

Plug sensors in or out while the daemon runs; it notices within about two seconds. `cv1touch status` and `cv1touch doctor` say why a new sensor is waiting and what to do. There is no fixed sensor limit, only USB bandwidth and CPU. To keep a sensor closed, pass `--ignore-sensor SERIAL` to `cv1touchd` (repeatable).

To add a sensor to a calibrated room, run `cv1touch setup --redo sensors` (or redo Sensor positions in the desktop app). With the calibrated sensors where they were, setup places only the new ones and keeps the existing calibration.

To place one by hand instead, log both controllers moving where it and the calibrated sensors can see them, then place it:

```sh
dir="${XDG_STATE_HOME:-$HOME/.local/state}/cv1touch"
cv1touch record start "$dir/add-sensor.rec"
# Move both controllers through varied orientations, then:
cv1touch record stop
cv1touch calibrate place SERIAL "$dir/add-sensor.rec"
```

`SERIAL` is the sensor's serial from `cv1touch status`. If the fit looks good, run the same command with `--write` and restart the daemon. For a new layout, redo Sensor positions instead. An unplugged sensor keeps its calibration for when it returns.

## Manual calibration

`cv1touch help expert` lists every command. The stages of `cv1touch setup` map to these:

| Stage | Command |
| --- | --- |
| Sensor positions | `cv1touch calibrate` (60 s capture and solve) |
| Floor level | `cv1touch calibrate gravity LOG --write` on a 30 s waving log (legacy static-hold logs also work) |
| Controller model | `cv1touch fit-render [REC]` |
| Buttons and sticks | `cv1touch calibrate inputs` |
| Headset alignment | `cv1touch register --headset` |

`cv1touch calibrate inputs --hand left|right` recalibrates one hand.

Solvers reject captures that are too short or inconsistent and keep the previous calibration. `--force` skips those checks; it is for diagnosis only. `cv1touch calibrate`, `calibrate inputs`, `fit-render` and `register --headset` load their result into the running daemon (`calibrate inputs --out` only writes the file). `calibrate solve` only writes its file. After `calibrate refine`, `calibrate gravity` or `calibrate place` with `--write`, restart the daemon: `systemctl --user restart cv1touchd`.

## Sleep

A controller left still sleeps after 60 seconds. While both controllers sleep and nothing else uses the sensors, cv1touchd puts the sensors to sleep too: fast sleep wakes them within about 50 ms of a controller waking, and after 10 minutes they step down to deep sleep, which frees their USB bandwidth and takes about a second to wake. `cv1touch sleep` shows the settings, and these change them at once and keep them:

- `cv1touch sleep controllers SECONDS` (5 to 86400), or `never` to keep still controllers awake. A FreeTouch dongle supports `never` but uses the controller's own timeout (about 60 seconds) for any number of seconds.
- `cv1touch sleep sensors fast|deep|off`: `deep` goes straight to deep sleep, `off` keeps sensor video running.
- `cv1touch sleep deep MINUTES` (up to 1440), or `never` to stay in fast sleep.

## Upgrade

Quit SteamVR, select the release, and run the installer again:

```sh
git fetch origin --tags
git checkout --detach v0.10.0
python3 scripts/install.py
```

For a source archive, extract the new release into a new folder and run the installer there. Calibration and settings are kept. The installer restarts the service so the new daemon runs (with `--no-service` it tells you how). Always update the daemon and the driver together.

If you use a [FreeTouch dongle](no-headset.md) and installed the udev rule before v0.10.0, [install the updated rule](#device-access) and reconnect the dongle. The rule grants access to its serial port and keeps ModemManager from probing it.

After a SteamVR update, run `cv1touch doctor`. If its `input_profile` check says the profile is out of date, quit SteamVR and run `cv1touch steamvr install`.

To go back to a release from before the right Oculus button could be bound, first quit SteamVR and run `cv1touch steamvr uninstall` with the newer one.

## Remove

Quit SteamVR, then run with the same prefix and environment as the install:

```sh
python3 scripts/install.py --uninstall
```

This unregisters the driver, removes the service and the files the installer owns, and removes the driver's base-station setting from SteamVR. It keeps calibration, tracking logs, changed files and `activateMultipleDrivers`. Remove the udev rule by hand if nothing else needs it.

## Sensor views

Open **Sensor views** in **cv1touch** (or run `cv1touch-gui --sensors`) for live infrared views with blob labels.
