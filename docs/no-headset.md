# Without a Rift headset

cv1touch needs a radio to reach the Touch controllers. Without a CV1 headset, a small USB board running [FreeTouch](https://github.com/Juspertinry/freetouch-dongle) firmware 3.1 or later does that job, with SteamVR or [Monado](monado.md). You still need the CV1 sensors and a VR headset of any kind.

## What to buy

- The [Adafruit nRF52840 USB Key (product 5199)](https://www.adafruit.com/product/5199). It ships with Adafruit's UF2 bootloader on S140 6.1.1, with the application at `0x26000`, and mounts as the drive `MDBT50QBOOT`. Generic Raytac MDBT50Q-RX sticks from other sellers lack that bootloader.
- A short USB 2.0 extension cable, to keep the dongle clear of rear USB 3.0 ports and the sensors' cables.

Other nRF52840 boards with the same bootloader layout also work, such as the nice!nano v2 (FreeTouch's own board) and April Brother nRF52840 dongles made after 2025-01-17. Do not copy the published file onto a Seeed XIAO nRF52840, a Makerdiary nRF52840 MDK dongle or Nordic's nRF52840 Dongle (PCA10059): their bootloaders place the application elsewhere. The computer's own Bluetooth cannot reach the controllers.

## Install FreeTouch

Use FreeTouch [release v3.1](https://github.com/Juspertinry/freetouch-dongle/releases/tag/v3.1) or later and follow its [installing instructions](https://github.com/Juspertinry/freetouch-dongle/blob/db8599b/docs/INSTALL.md). Firmware 3.2 and later also stops vibration when the port closes and recovers from radio faults on its own.

On the 5199, hold its button while plugging it in; when the drive `MDBT50QBOOT` appears, copy `freetouch-dongle-3.1.uf2` (or the newer release's file) onto it. Its LED stays dark while FreeTouch runs.

## Device access

- Linux: install the [udev rule](setup.md#device-access) `udev/70-cv1touch.rules` again, then plug the dongle in again. It gives the logged-in user the serial port of `cafe:4001` "FreeTouch dongle" and tells ModemManager to ignore it.
- Windows: the dongle uses Windows's built-in USB serial driver (`usbser.sys`). Do not install WinUSB on it with Zadig or any other tool.

## Pair the controllers

Use `cv1touch pair --radio dongle` or choose **Settings → Pair controllers** in the desktop app, as described in [setup](setup.md#pair-controllers). Pairing a controller to the dongle unpairs it from its headset. The dongle confirms pairing before the controller connects. The app adds the hand once it can tell which controller connected. On a shared slot it may simply say “Controller paired”.

cv1touch remembers the radio and reply slots in `radios.json` in its state directory. The first four controllers paired in one session get separate slots automatically. A fifth shares the first controller's slot, so pair two controllers of the same hand first and last. Two awake controllers on the same slot interfere even if they're different hands. Tracking settles once one sleeps (about a minute). If you have four or fewer controllers and see a slot warning, pair them all in one session to give each its own slot.

## Choose the radio

`radio` selects which radio cv1touch uses:

- `auto` (default): whichever radio is plugged in. With both plugged in, the radio most recently paired or used with your controllers, else the headset; if the engine will not open on the first, the other is tried.
- `headset`: only a CV1 headset.
- `dongle`: only the dongle, even while a CV1 headset is plugged in.

Set it with `cv1touch radio auto|headset|dongle`, the desktop app's **Settings** tab, `"radio_mode"` in `settings.json`, or the environment variable `CV1TOUCH_RADIO=auto|headset|dongle`. `cv1touch status`, `cv1touch doctor` and `cv1touch setup` say which radio is in use.

## What works

Buttons, sticks, triggers, capacitive touch, battery level, vibration, orientation and position. With the dongle, cv1touch times the sensors' camera exposures from the dongle's clock; position starts a few seconds after the sensors' video does. Each controller's factory calibration is read through the dongle.

A dongle can only keep the controllers awake or let them sleep on their own timeout, so with the dongle, `cv1touch sleep controllers never` keeps them awake and any number of seconds lets them sleep after about 60 s without moving; the number applies with a headset. `cv1touch sleep` says which applies. See [sleep](setup.md#sleep).

## Back to a headset

Plug the headset in, run `cv1touch radio headset` (or `auto` with the dongle unplugged), and pair each controller again with `cv1touch pair`.
