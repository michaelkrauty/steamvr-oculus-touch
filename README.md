# SteamVR Oculus Touch

Use original Oculus Rift CV1 Touch controllers in SteamVR on Linux and Windows, without Oculus software.

A Rust daemon tracks the controllers from the CV1 sensors and the controllers' IMUs, and a native SteamVR driver gives SteamVR their poses, buttons, capacitive touch, triggers, sticks and haptics.

**Status:** v0.8.1. Tested and working on Linux. Untested on Windows, but it should work. This project is independent of Meta, Oculus and Valve.

## What you need

- Rift CV1 Touch controllers, paired to a CV1 headset (cv1touch can pair them with no Oculus software). Rift S and Quest controllers are unsupported.
- The CV1 headset connected over USB. It is only the controllers' radio receiver: its display is not used.
- Two or more CV1 sensors with overlapping views of the play area.
- SteamVR with another headset that SteamVR already tracks.
- Linux x86-64 or Windows 11 x64. On Linux the default install runs the daemon as a systemd user service.

## Desktop app

The desktop app (`cv1touch-gui`) is installed by default on both Windows and Linux. It provides a system tray icon, status window, controller pairing, guided setup, live infrared sensor views and diagnostic reports. See [gui/README.md](gui/README.md) for details.

![cv1touch status window showing both controllers tracking, five active sensors, and calibration accuracy](docs/screenshots/overview.png)

![Guided setup calibrating triggers, grips and thumbsticks live](docs/screenshots/setup-buttons.png)

## Install

**Windows:** download `cv1touch-setup-0.8.1.exe` from the [v0.8.1 release](https://github.com/michaelkrauty/steamvr-oculus-touch/releases/tag/v0.8.1) and follow [cv1touch on Windows](docs/windows.md).

**Linux:** start SteamVR once so it writes where it is installed, quit it, install the [build dependencies](docs/setup.md#build-dependencies) (Rust 1.95+ for the desktop app; Rust 1.85+ with `--no-gui`), then:

```sh
git clone --branch v0.8.1 --depth 1 https://github.com/michaelkrauty/steamvr-oculus-touch.git
cd steamvr-oculus-touch
python3 scripts/install.py
```

On `main` and releases after `v0.8.1`, the installer builds `cv1touch`, `cv1touchd` and `cv1touch-gui` from source, installs them into `~/.local` with a desktop entry and icons, registers the SteamVR driver and starts a user service (pass `--no-gui` to install headless). On the `v0.8.1` tag itself, `scripts/install.py` installs the daemon and CLI only — build `cv1touch-gui` separately as described in [gui/README.md](gui/README.md) or run `cv1touch setup` from the terminal. The installer never runs sudo; when it finishes, it prints anything left to do, such as installing the [udev rule](docs/setup.md#device-access) or adding `~/.local/bin` to your PATH.

## Setup

Open **cv1touch** from the Start menu (Windows) or application menu (Linux) — or run `cv1touch-gui --open`:

1. If your controllers are not paired to the CV1 headset yet, open **Settings → Pair controllers** to pair them with no Oculus software.
2. Wake both controllers and choose **Set up…** to walk through sensor calibration, floor level, controller model, input calibration and headset alignment. The guide remembers finished stages; its last step needs SteamVR running with your headset tracking.
3. Use **Overview** and **Stats** to check tracking health, **Sensor views** to inspect live infrared views, and **Save report** if you need help troubleshooting.

Every step is also available from the command line (`cv1touch pair`, `cv1touch setup`, `cv1touch doctor`, `cv1touch report`).

## Documentation

- [Setup, upgrades and removal](docs/setup.md)
- [cv1touch on Windows](docs/windows.md)
- [Input calibration](docs/input-calibration.md)
- [Troubleshooting](docs/troubleshooting.md)
- [Architecture and expert controls](docs/architecture.md)
- [Building on Windows](docs/building-windows.md)
- [Contributing](CONTRIBUTING.md)

## Limitations

- Position needs the sensors to see the controller's LEDs. Rotation continues through occlusion from the IMU.
- If SteamVR re-solves its base stations differently, the controllers can drift from your hands. cv1touch follows the base station SteamVR tracks the headset from; if the controllers are still off, redo Headset alignment in `cv1touch setup`.
- A headset that base stations do not track, such as a Rift S or a Quest, gives cv1touch nothing to follow: redo Headset alignment when the controllers no longer line up.
- Battery levels come from controller firmware and may not warn of a weak battery.

## License and credits

Apache License 2.0 ([LICENSE](LICENSE)). Vendored components keep their own licenses ([third-party notices](THIRD_PARTY_NOTICES.md)). This project builds on the CV1 tracking work in [OpenHMD](https://github.com/OpenHMD/OpenHMD) and [Jan Schmidt's OpenHMD fork](https://github.com/thaytan/OpenHMD/tree/rift-kalman-filter), and uses Valve's [OpenVR SDK](https://github.com/ValveSoftware/openvr). SteamVR's input profiles and render models are used at runtime and not redistributed.
