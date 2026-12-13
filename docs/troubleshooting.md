# Troubleshooting

Open **cv1touch** from the application menu (Linux) or Start menu (Windows) to see live status and what needs attention. **Overview** offers one-click fixes where available, and **Stats** lists every diagnostic check. From the command line, start with `cv1touch doctor` (each failing check says what is wrong and what to do) or `cv1touch status` for a live view (Ctrl+C exits).

The daemon's log:

- Linux: `journalctl --user _COMM=cv1touchd -b`
- Windows: `%LOCALAPPDATA%\cv1touch\state\logs\cv1touchd.log`

## Reporting a problem

Open **cv1touch** and choose **Save report** (or run `cv1touch report`). This saves one zip file with a summary of the system, the installed cv1touch versions and the `doctor` checks, the ends of the daemon's and SteamVR's logs, the last 7 days of the daemon's journal, the newest setup stage logs and pairing record, cv1touch's settings, calibration and station layouts, and the newest three dropout logs. Home paths, your login name, device serial numbers, network addresses, and the hostname on daemon journal lines are redacted automatically. The calibration still describes where your sensors stand in your room, and SteamVR's log names your other VR devices and the VR applications that ran. Attach it to your issue with what you were doing.

## Symptoms

| Symptom | Fix |
| --- | --- |
| `cv1touchd isn't running` | Open **cv1touch** and choose **Start daemon** (or on Linux, run `systemctl --user start cv1touchd`). If it stops again, the log says why. |
| `error while loading shared libraries` after a system update | Quit SteamVR, then in the source folder run `cargo clean` and `python3 scripts/install.py`. Calibration and settings are kept. |
| The controllers don't appear | Press a button on each to wake it, and check the batteries. They must be paired to the radio in use (`cv1touch status` shows which; use **Settings → Pair controllers** if they are not paired yet). **Overview** or `cv1touch status` shows whether each is awake. |
| A FreeTouch dongle is not detected | It needs FreeTouch firmware 3.1 or later. On Linux, install `udev/70-cv1touch.rules` again and replug the dongle; the rule also keeps ModemManager off it. See [Without a Rift headset](no-headset.md). |
| A CV1 headset and a FreeTouch dongle are both plugged in | Automatic prefers the radio most recently paired or used with your controllers, defaulting to the headset. Check `cv1touch radio` or choose a radio in **Settings**. |
| A sensor is missing or sends no video | `cv1touch doctor` names it. Check its cable, or move it to a different USB controller (not another port on the same hub). `cv1touch sensors` says whether each sensor can be opened, and on Windows whether it has its driver. |
| A new sensor is not used | `cv1touch status` says what it is waiting for. Once it sends video, [add it to the calibration](setup.md#add-or-remove-sensors). |
| A sensor was bumped or moved | Keep playing with the controllers in its view; it is [placed again automatically](setup.md#sensors-that-move). Redo Sensor positions only if `cv1touch doctor` says to. |
| Rotation works but position is lost | The sensors cannot see the controller. At least two sensors should see the play area. |
| A controller freezes for a moment mid-game | Its radio dropped out. It is held where it was, buttons included, for up to 10 s. A controller that does not return needs a button press to wake. |
| `dropout-<time>-<hand>.rec` files appear | cv1touch saved the radio traffic from 20 s before to 10 s after a dropout. It keeps the newest ten. |
| The log says `tracking engine reopening` or `tracking thread stalled` | The daemon paused for a few seconds. The controllers are held for up to 10 s and carry on. |
| The log says `controller radio calibration: ... retrying in N s` | The controller's factory calibration could not be read; cv1touch retries, waiting up to a minute. If it keeps happening, send a report. |
| The log says `Could not save the calibration to ...` | Tracking works, but the next start reads the controller's calibration again. Free disk space or fix the named folder's permissions. |
| The controllers are offset or rotated from your hands | If your base stations moved, redo **Headset alignment** in **Set up…** (or **Settings → Align controllers to headset (15 s)…**). `cv1touch doctor` also warns when SteamVR tracks the headset from a base station no alignment measured, and `cv1touch universe` shows which station SteamVR uses. |
| With a Rift S, Quest or other headset without base stations, the controllers are offset from your hands | If the headset started a new tracking space or was recentered on the headset itself, redo **Headset alignment** by choosing **Align controllers to headset (15 s)…** in **Settings** (or in **What to do** when warned, or run `cv1touch setup --redo headset`). On Quest with Virtual Desktop, enabling **Stage Tracking** keeps the play space anchored across sessions. |
| SteamVR does not track the headset after starting | It is waiting for the base station cv1touch pinned. Switch that station on, or restart SteamVR: cv1touch removes its setting when SteamVR closes. |
| The controller drawn in VR is offset from your hand | Redo **Sensor positions** in **Set up…**, which also fits the controller model, or run `cv1touch setup --redo model` to fit it alone in 5 seconds. |
| A game holds a tool at the wrong angle | Adjust **Tilt** under **Controller angle** in **Settings**, or run `cv1touch tilt DEGREES` (-45 to 45, positive tilts the front up; `cv1touch tilt 0` resets it). |
| A game's controls do nothing | The game may have bindings only for other controllers. Make one for Oculus Touch (cv1touch) in **Manage Controller Bindings**. |
| The right Oculus button does nothing | [Bind it](setup.md#bind-the-right-oculus-button) for that game. If the binding page has no **Oculus Button**, run `cv1touch doctor` and check `input_profile`. |
| A binding page says "Unable to load action manifest" | The game uses OpenXR: start it, then open the binding page again. |
| `doctor` says `input_profile` is missing or out of date | SteamVR was updated. Quit SteamVR and run `cv1touch steamvr install`. On Windows, open **cv1touch** from the Start menu and choose **Finish driver & SteamVR setup** in **Settings**. If SteamVR's own profile is missing, have Steam verify SteamVR's files first. |
| A trigger, grip or stick does not reach its end or center | Redo **Buttons and sticks** in **Set up…** (or **Settings → Calibrate buttons & sticks…**, or `cv1touch setup`). See [input calibration](input-calibration.md). |
| Controllers track but haptics fail in Steam's Linux container | Update the daemon and driver to the same build and restart both. |
| The log says a thread `stays normal priority` | Nothing to do: tracking works at normal priority. For the higher priority, see Priority limits in [Priority limits](setup.md#priority-limits-optional). |
| The installer or `doctor` cannot find SteamVR | Start SteamVR once, or set `CV1TOUCH_STEAMVR` to its folder and `CV1TOUCH_STEAM_ROOT` to Steam's folder. |
| A calibration solver rejects a capture | Read the reason and capture the missing views or orientations again. |

## Files

| | Linux | Windows |
| --- | --- | --- |
| Settings and calibration | `~/.config/cv1touch` | `%LOCALAPPDATA%\cv1touch` |
| Tracking logs, setup state, learned IMU state | `~/.local/state/cv1touch` | `%LOCALAPPDATA%\cv1touch\state` |

Sensor calibration and alignment writes keep timestamped backups. Do not copy another user's calibration: it describes their room.
