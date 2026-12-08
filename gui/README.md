# cv1touch GUI

`cv1touch-gui` provides a tray icon and an on-demand status window. Both the [Windows installer](../docs/windows.md) and the Linux installer (`python3 scripts/install.py`) install it by default (pass `--no-gui` on Linux to skip it). Quitting the tray closes any open GUI windows and leaves the daemon running.

To build it standalone (requires Rust 1.95 or newer):

```sh
cd gui
cargo build --locked --release
```

On Windows, open **cv1touch** from the Start menu to see the status window. The tray icon starts when you sign in and after an interactive install. If you build the GUI yourself, place `cv1touch-gui.exe` beside the installed cv1touch programs.

Run `cv1touch-gui` to start the tray icon; running it again, or `cv1touch-gui --open`, opens the status window (starting the tray too if it is not running). `--window` opens only the status window and `--pair` opens controller pairing directly. Click the tray icon to show or hide the window. The tray menu opens the status window or sensor views, starts, restarts or stops the daemon, opens setup, pairs controllers, and saves a diagnostic report (home paths, your login name, device serial numbers, network addresses, and the hostname on daemon journal lines are redacted automatically; calibration still describes sensor positions in your room, and SteamVR's log names the VR applications that ran).

`cv1touch-gui --version` (or `-V`) prints the GUI version; the status window header and tray tooltip also show it. `cv1touch-gui --quit` closes the GUI windows and removes the tray icon, leaving `cv1touchd` running.

The window's **Overview** tab shows the controllers, sensors and calibration at a glance, with advice when something needs attention and a button that fixes it where one can. The **Stats** tab lists the daemon's tracking counters, each sensor's video and agreement figures, the saved calibration's fit quality and every diagnostic check; hover over any of them for what it means. The **Settings** tab sets the controller angle, tray autostart (and on Linux, the desktop shortcut and icons), and offers shortcuts to pair controllers, align controllers to the headset, calibrate buttons and sticks, and on Windows finish driver and SteamVR setup. **Save report** saves the diagnostic report and shows where it went.

The setup window (`cv1touch-gui --setup`, or **Set up…** in the status window and the tray menu) runs the same guide as `cv1touch setup`: it lists the stages, runs them on a click, and shows each one's instructions and progress, with the triggers, grips and sticks live while it calibrates them. `--setup --stage sensors|floor|model|buttons|headset` opens one stage, and `--stage headset --quick` the short headset alignment. Closing the window stops the guide; finished stages stay saved.

The sensor views (`cv1touch-gui --sensors`, the status window's **Sensor views** button or the tray menu) show each sensor's live infrared image with the blobs it detects: blue for the left controller, green for the right, violet for the headset, gray for unmatched ones. Click an image to see that sensor alone at a higher resolution; Esc goes back. Images flow only while the window is open.

On Linux, the desktop needs a StatusNotifierItem host. GNOME can display the icon with an AppIndicator extension.

On Linux, `cv1touch-gui --install-desktop` adds a menu entry and icons under `~/.local/share` (or `$XDG_DATA_HOME`). Wayland desktops need them to show the window's icon. Run it again after moving the program; `cv1touch-gui --uninstall-desktop` removes them.
