# SteamVR Oculus Touch

Use Oculus Rift CV1 Touch controllers in SteamVR on Linux or Windows, without Oculus software.

A Rust daemon tracks the controllers from the CV1 sensors and the controllers' IMUs, and a native SteamVR driver gives SteamVR their poses, buttons, capacitive touch, triggers, sticks and haptics.

**Status:** v0.10.0. Tested and working on Linux. Untested on Windows, but it should work. This project is independent of Meta, Oculus and Valve.

## What you need

- Oculus Rift CV1 Touch controllers. Rift S and Quest controllers are unsupported.
- An Oculus Rift CV1 headset (USB only, no HDMI needed) or a [FreeTouch USB dongle](docs/no-headset.md) to serve as the controllers' radio.
- Two or more CV1 sensors with overlapping views of the play area.
- Your VR headset (not the Rift; the one you're going to put on your face to play VR).
- Linux x86-64 or Windows 11 x64. On Linux the default install runs the daemon as a systemd user service.

## Desktop app

The desktop app (`cv1touch-gui`) is installed by default on both Windows and Linux. It provides a system tray icon, status window, controller pairing, guided setup, live infrared sensor views and diagnostic reports. See [gui/README.md](gui/README.md) for details.

![cv1touch status window showing both controllers tracking, five active sensors, and calibration accuracy](docs/screenshots/overview.png)

![Guided setup calibrating triggers, grips and thumbsticks live](docs/screenshots/setup-buttons.png)

## Install

**Windows:** download `cv1touch-setup-0.10.0.exe` from the [v0.10.0 release](https://github.com/michaelkrauty/steamvr-oculus-touch/releases/tag/v0.10.0) and follow [cv1touch on Windows](docs/windows.md).

**Linux:** if you use SteamVR, start it once so it writes where it is installed, then quit it. For [Monado](docs/monado.md), SteamVR is optional. Install the [build dependencies](docs/setup.md#build-dependencies) (Rust 1.95+ for the desktop app; Rust 1.85+ with `--no-gui`), then:

```sh
git clone --branch v0.10.0 --depth 1 https://github.com/michaelkrauty/steamvr-oculus-touch.git
cd steamvr-oculus-touch
python3 scripts/install.py
```

The installer builds `cv1touch`, `cv1touchd` and `cv1touch-gui` from source, installs them into `~/.local` with a desktop entry and icons, registers the driver if SteamVR is installed and starts a user service (pass `--no-gui` to install headless). It never runs sudo; when it finishes, it prints anything left to do, such as installing the [udev rule](docs/setup.md#device-access) or adding `~/.local/bin` to your PATH.

## Setup

Open **cv1touch** from the Start menu (Windows) or application menu (Linux), or run `cv1touch-gui --open`:

1. If your controllers are not paired to your CV1 headset or FreeTouch dongle yet, open **Settings → Pair controllers** to pair them.
2. Choose **Set up…** to calibrate and align your Touch controllers. The setup wizard walks you through every step from start to finish and remembers completed stages.
3. Use **Overview** and **Stats** to check tracking health, **Sensor views** to inspect live infrared views, and **Save report** if you need help troubleshooting.

Every step is also available from the command line (`cv1touch pair`, `cv1touch setup`, `cv1touch doctor`, `cv1touch report`).

## Documentation

- [Setup, upgrades and removal](docs/setup.md)
- [cv1touch on Windows](docs/windows.md)
- [cv1touch with Monado](docs/monado.md) (Linux, SteamVR optional)
- [Input calibration](docs/input-calibration.md)
- [Troubleshooting](docs/troubleshooting.md)
- [Architecture and expert controls](docs/architecture.md)
- [Building on Windows](docs/building-windows.md)
- [Contributing](CONTRIBUTING.md)

## Limitations

- Position needs the sensors to see the controller's LEDs. Rotation continues through occlusion from the IMU.
- If your base stations move, the controllers can become misaligned since they use your base station(s) as a spatial anchor. So, if your in-VR controller models don't line up with the real world, simply redo Headset Alignment in the setup wizard. When a moved base station's light shifts in two or more sensors, `cv1touch doctor` warns about it.
- A VR headset that does not use lighthouses for tracking does not provide a spatial anchor for cv1touch to reference. Therefore, you may need to redo Headset Alignment (~15 seconds in the setup menu) often.
- Battery levels come from controller firmware and may not warn of a weak battery.

## License and credits

Apache License 2.0 ([LICENSE](LICENSE)). Vendored components keep their own licenses ([third-party notices](THIRD_PARTY_NOTICES.md)). This project builds on the CV1 tracking work in [OpenHMD](https://github.com/OpenHMD/OpenHMD) and [Jan Schmidt's OpenHMD fork](https://github.com/thaytan/OpenHMD/tree/rift-kalman-filter), and uses Valve's [OpenVR SDK](https://github.com/ValveSoftware/openvr). SteamVR's input profiles and render models are used at runtime and not redistributed.
