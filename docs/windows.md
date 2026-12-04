# cv1touch on Windows

One installer sets up everything. No command line, Python or developer tools are needed.

## What you need

- Windows 11 x64 with [SteamVR](https://store.steampowered.com/app/250820/SteamVR/) and a headset SteamVR already tracks. The Rift CV1's display is not used: the CV1 headset is only the controllers' USB radio receiver, and its HDMI cable can stay unplugged.
- Original Rift CV1 Touch controllers with charged batteries. If they are not paired to your CV1 headset yet, stop the daemon (`cv1touch stop` or **Stop daemon** in the tray app) and run `cv1touch pair`.
- Two or more CV1 sensors with overlapping views, on USB 3 ports where possible and not all on one hub.
- Permission to approve one Windows administrator prompt for the sensor driver, or [install WinUSB manually](#manual-sensor-driver-installation).
- No Oculus or Meta PC software running: it competes for the same USB devices. cv1touch gives the sensors Windows' WinUSB driver, replacing any other driver they had.

## Install

1. Start SteamVR once with your headset, then quit it. Plug in the CV1 headset's USB cable and every sensor.
2. Download `cv1touch-setup-<version>.exe` from the [releases](https://github.com/michaelkrauty/steamvr-oculus-touch/releases) and run it. It installs for your account only, into `%LOCALAPPDATA%\Programs\cv1touch`.
3. The installer is unsigned. If SmartScreen warns, choose **More info**, then **Run anyway**. Do not turn off antivirus, SmartScreen, driver signature enforcement or Secure Boot.
4. Windows asks once for permission to change the system. This is `cv1touch sensors install`, giving each sensor WinUSB, the USB driver Microsoft ships with Windows. No other driver or certificate is installed.
   If you prefer to assign WinUSB yourself instead of approving this prompt, follow [manual sensor driver installation](#manual-sensor-driver-installation) first.
5. The installer registers the driver with SteamVR and starts the daemon. An interactive install also starts the tray icon. Both start when you sign in.

If a step could not be done, the installer says what to do, such as plugging in a sensor or approving the prompt. It offers **Open cv1touch to finish setup**. You can also open **cv1touch** from the Start menu and choose **Finish driver & SteamVR setup** in **Settings**. Restart Windows if it asks.

## Set up

Wake both controllers and start SteamVR with your headset tracking. Choose **Set up cv1touch now** at the end of installation, or open **cv1touch** from the Start menu and choose **Set up…**. The setup window runs the same guide described in [guided setup](setup.md#guided-setup). Allow 10 to 20 minutes and room to move. Keep the sensors fixed afterwards.

Until setup is complete, the status window shows that setup is still needed. That is expected.

SteamVR shows the controllers as **Oculus Touch (cv1touch)** and uses each game's Oculus Touch bindings. To use the right Oculus button, [bind it](setup.md#bind-the-right-oculus-button).

## Status window and tray

Open **cv1touch** from the Start menu, or click the tray icon, to see the status window. The single Start menu entry replaces the old shortcuts on upgrade. Closing the window leaves the tray icon and daemon running.

| Control | What it does |
| --- | --- |
| **Set up…** | Runs the setup guide and lists the stages you can redo. |
| **Align controllers to headset (15 s)…** in **Settings** | Redoes headset alignment for a new headset or when the controllers are away from your hands. |
| **Overview** and **Stats** | See what needs attention in Overview and all diagnostic checks in Stats. |
| **Finish driver & SteamVR setup** in **Settings** | Installs the sensor driver and registers with SteamVR again. Use it if the installer could not finish, or if the input profile is out of date after a SteamVR update. |
| **Save report** | Saves one zip file with logs, settings and calibration and shows where it went. Nothing is uploaded. |
| **Start daemon**, **Restart daemon**, **Stop daemon** | Manage the daemon by hand. The window and tray menu show the actions that apply. |

A report contains your room's calibration, and its logs can contain device serial numbers, your user folder name and network addresses. Review it before posting it publicly.

The command-line tools are in `%LOCALAPPDATA%\Programs\cv1touch\bin`. `cv1touch sensors` shows whether each sensor has WinUSB; `cv1touch sensors remove` takes it off. Settings and calibration are in `%LOCALAPPDATA%\cv1touch`, and the daemon's log is `%LOCALAPPDATA%\cv1touch\state\logs\cv1touchd.log`.

## Manual sensor driver installation

If you prefer not to run cv1touch's elevated sensor driver step, you can bind Windows' WinUSB driver to each Rift sensor yourself using [Zadig](https://zadig.akeo.ie/):

1. Plug in every Rift sensor and close any Oculus or Meta PC software.
2. Open Zadig, open **Options**, and enable **List All Devices**. Leave **Ignore Hubs or Composite Parents** enabled.
3. In the device list, select each **Rift Sensor** entry with USB ID `2833` / `0211` (Windows shows either one grouped interface or separate `Interface 0` and `Interface 1` entries per sensor), set the target driver to **WinUSB**, and choose **Replace Driver** (or **Install Driver**). Repeat for every `2833 0211` entry.
4. Run `cv1touch-setup-<version>.exe` (or, if already installed after declining the permission prompt, open **cv1touch** and choose **Finish driver & SteamVR setup** in **Settings**). When every connected sensor already has an active WinUSB interface, `cv1touch sensors install` skips the administrator prompt.

Run `cv1touch sensors` to confirm every sensor is ready.

`cv1touch sensors remove` only removes WinUSB drivers installed by cv1touch. To revert a sensor configured with Zadig, open **Device Manager**, right-click its **Rift Sensor** entry under **Universal Serial Bus devices**, choose **Uninstall device** (checking **Attempt to remove the driver for this device** if shown), then unplug and reconnect the sensor.

## Uninstall

Quit SteamVR, keep every sensor plugged in, and uninstall cv1touch from Windows' installed apps. Approve the prompt to remove the sensors' WinUSB driver. Uninstalling closes the tray app, stops the daemon, unregisters the driver from SteamVR and removes its base-station setting.

A sensor that was unplugged keeps WinUSB. To remove it, reinstall cv1touch with that sensor plugged in, then uninstall again.

Settings and calibration stay in `%LOCALAPPDATA%\cv1touch`. Delete that folder to remove them.
