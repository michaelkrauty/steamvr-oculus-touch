# cv1touch on Windows

One installer sets up everything. No command line, Python or developer tools are needed.

## What you need

- Windows 11 x64 with [SteamVR](https://store.steampowered.com/app/250820/SteamVR/) and your VR headset (not the Rift; the one you're going to put on your face to play VR).
- An Oculus Rift CV1 headset (USB only, no HDMI needed) or a [FreeTouch dongle](no-headset.md) to serve as the controllers' radio. A FreeTouch dongle uses Windows's built-in USB serial driver (`usbser.sys`); do not switch it to WinUSB with Zadig.
- Oculus Rift CV1 Touch controllers with charged batteries. Rift S and Quest controllers are unsupported. If they are not paired to your CV1 headset or FreeTouch dongle yet, open **Settings → Pair controllers** in the cv1touch app after installing.
- Two or more CV1 sensors with overlapping views, on USB 3 ports where possible and not all on one hub.
- Permission to approve one Windows administrator prompt for the sensor driver, or [install WinUSB manually](#manual-sensor-driver-installation).
- No Oculus or Meta PC software running: it competes for the same USB devices. cv1touch gives the sensors Windows' WinUSB driver, replacing any other driver they had.

## Install

1. Start SteamVR once with your headset, then quit it. Plug in the CV1 headset's USB cable (or the FreeTouch dongle) and every sensor.
2. Download `cv1touch-setup-<version>.exe` from the [releases](https://github.com/michaelkrauty/steamvr-oculus-touch/releases) and run it. It installs for your account only, into `%LOCALAPPDATA%\Programs\cv1touch`.
3. The installer is unsigned. If SmartScreen warns, choose **More info**, then **Run anyway**. Do not turn off antivirus, SmartScreen, driver signature enforcement or Secure Boot.
4. Windows asks once for permission to change the system. This is `cv1touch sensors install`, giving each sensor WinUSB, the USB driver Microsoft ships with Windows. No other driver or certificate is installed.
   If you prefer to assign WinUSB yourself instead of approving this prompt, follow [manual sensor driver installation](#manual-sensor-driver-installation) first.
5. The installer registers the driver with SteamVR and starts the daemon. An interactive install also starts the tray icon. Both start when you sign in.

If a step could not be done, the installer says what to do, such as plugging in a sensor or approving the prompt. It offers **Open cv1touch to finish setup**. You can also open **cv1touch** from the Start menu and choose **Finish driver & SteamVR setup** in **Settings**. Restart Windows if it asks.

## Set up

Choose **Set up cv1touch now** at the end of installation, or open **cv1touch** from the Start menu and choose **Set up…**, to calibrate and align your Touch controllers. If your controllers are not paired to your CV1 headset or FreeTouch dongle yet, finish installation without running setup, open **cv1touch**, and choose **Settings → Pair controllers** before choosing **Set up…**. Guided setup walks you through every stage from start to finish (see [guided setup](setup.md#guided-setup) for details). Allow 10 to 20 minutes and room to move, and keep the sensors fixed afterwards.

Until setup is complete, the status window shows that setup is still needed. That is expected.

SteamVR shows the controllers as **Oculus Touch (cv1touch)** and uses each game's Oculus Touch bindings. To use the right Oculus button, [bind it](setup.md#bind-the-right-oculus-button).

## Status window and tray

Open **cv1touch** from the Start menu, or click the tray icon, to see the status window. The single Start menu entry replaces the old shortcuts on upgrade. Closing the window leaves the tray icon and daemon running.

| Control | What it does |
| --- | --- |
| **Set up…** | Runs the setup guide and lists the stages you can redo. |
| **Pair controllers** in **Settings** | Pairs Touch controllers to your CV1 headset or FreeTouch dongle (stops and restarts the daemon automatically). |
| **Sensor views** | Shows live infrared images from each sensor with detected LED blobs. |
| **Align controllers to headset (15 s)…** in **Settings** | Redoes headset alignment for a new headset or when the controllers are offset from your hands. |
| **Overview** and **Stats** | See what needs attention in Overview and all diagnostic checks in Stats. |
| **Finish driver & SteamVR setup** in **Settings** | Installs the sensor driver and registers with SteamVR again. Use it if the installer could not finish, or if the input profile is out of date after a SteamVR update. |
| **Save report** | Saves one zip file with logs, settings and calibration and shows where it went. Nothing is uploaded. |
| **Start daemon**, **Restart daemon**, **Stop daemon** | Manage the daemon by hand. The window and tray menu show the actions that apply. |

Diagnostic reports automatically redact home paths, your login name, device serial numbers, and network addresses. The report still contains your room's sensor calibration, and SteamVR's log names your other VR devices and the VR applications that ran.

The command-line tools are in `%LOCALAPPDATA%\Programs\cv1touch\bin`. `cv1touch sensors` shows whether each sensor has WinUSB; `cv1touch sensors remove` takes it off. Settings and calibration are in `%LOCALAPPDATA%\cv1touch`, and the daemon's log is `%LOCALAPPDATA%\cv1touch\state\logs\cv1touchd.log`.

## Manual sensor driver installation

If you prefer not to run cv1touch's elevated `cv1touch sensors install` step, you can bind Microsoft's built-in WinUSB driver (`winusb.inf`) to each sensor using Windows' own tools:

1. Plug in every Rift sensor and close any Oculus or Meta PC software.
2. Open **Device Manager** (run as administrator) and find each **Rift Sensor** interface (`VID_2833&PID_0211` under **Properties → Details → Hardware Ids**). Depending on Windows, each sensor appears as one grouped interface (`MI_00`) or two interfaces (`MI_00` and `MI_01`) under **Universal Serial Bus devices**, **Cameras**, **Imaging devices**, or **Other devices**.
3. For each interface, right-click → **Update driver** → **Browse my computer for drivers** → **Let me pick from a list of available drivers on my computer** → **Universal Serial Bus devices** → **WinUsb Device** → **WinUsb Device**, and confirm the warning.
4. Register a WinUSB device interface GUID on each composite interface so libusb can open it (Device Manager does not create this value on its own). Open **Registry Editor** (`regedit`) as administrator, locate each `VID_2833&PID_0211&MI_*` key under `HKEY_LOCAL_MACHINE\SYSTEM\CurrentControlSet\Enum\USB\`, open its instance's `Device Parameters` subkey, and add a **Multi-String Value** (`REG_MULTI_SZ`) named `DeviceInterfaceGUIDs` set to `{00CFBFC2-E6AB-4A1F-98D6-1E197D3841CC}`.
5. Unplug and reconnect each sensor (or disable and re-enable it in Device Manager) so Windows activates the WinUSB interface.
6. Run `cv1touch-setup-<version>.exe` (or, if already installed after declining the prompt, open **cv1touch** and choose **Finish driver & SteamVR setup** in **Settings**). When every sensor already has an active WinUSB interface, `cv1touch sensors install` skips the administrator prompt.

Run `cv1touch sensors` to confirm every sensor reports ready.

To revert manually in **Device Manager**, right-click each **Rift Sensor** interface under **Universal Serial Bus devices**, choose **Uninstall device**, and unplug and reconnect the sensor.

[Zadig](https://zadig.akeo.ie/) can also perform steps 2 to 4 automatically (enable **Options → List All Devices**, select each `2833 0211` Rift Sensor entry, and replace its driver with **WinUSB**; `cv1touch sensors remove` only removes drivers using cv1touch's GUID above, so revert Zadig-installed sensors through Device Manager with **Attempt to remove the driver for this device** or **Delete the driver software for this device** checked so Windows does not rebind Zadig's cached driver package when you reconnect the sensor).

## Uninstall

Quit SteamVR, keep every sensor plugged in, and uninstall cv1touch from Windows' installed apps. Approve the prompt to remove the sensors' WinUSB driver. Uninstalling closes the tray app, stops the daemon, unregisters the driver from SteamVR and removes its base-station setting.

A sensor that was unplugged keeps WinUSB. To remove it, reinstall cv1touch with that sensor plugged in, then uninstall again.

Settings and calibration stay in `%LOCALAPPDATA%\cv1touch`. Delete that folder to remove them.
