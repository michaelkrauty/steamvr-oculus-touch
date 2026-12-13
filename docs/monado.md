# cv1touch with Monado

On Linux, CV1 Touch controllers also work with [Monado](https://monado.freedesktop.org/), the open source OpenXR runtime, so they can be used with headsets that Monado supports and SteamVR does not on Linux. SteamVR is optional.

## What you need

- Monado with its cv1touch driver (`drv_cv1touch`), as the active OpenXR runtime. Until [Monado MR !3147](https://gitlab.freedesktop.org/monado/monado/-/merge_requests/3147) is merged, build from the [`feat/drv-cv1touch` branch](https://gitlab.freedesktop.org/michaelkrauty/monado/-/tree/feat/drv-cv1touch) (for example, by pointing Envision at `https://gitlab.freedesktop.org/michaelkrauty/monado.git` on branch `feat/drv-cv1touch`).
- The OpenXR loader (`libopenxr_loader.so.1`, in most distributions' `openxr` package) and `libmonado` (`libmonado.so` or versioned `libmonado.so.25`), which Monado installs.
- A CV1 headset over USB or a [FreeTouch dongle](no-headset.md), and the CV1 sensors, as with SteamVR.

## Install

Install the [udev rule](setup.md#device-access), then run `python3 scripts/install.py` as described in [setup](setup.md#install). This installs the daemon, command-line tool, desktop app and user service. If SteamVR is absent, the installer skips driver registration. Use `--no-steamvr` to skip registration even when SteamVR is installed. Running the installer again after installing SteamVR registers the driver.

`cv1touch doctor` reports the OpenXR runtime as `openxr_runtime`. Without SteamVR it is fine when the active OpenXR runtime runs headless sessions, and the SteamVR checks then say SteamVR is not needed.

## How it fits together

`cv1touchd` tracks the controllers and publishes them in the POSIX shared memory object `/cv1touch`. Monado's cv1touch driver reads it and shows the left and right controllers as Rift CV1 Touch controllers on a tracking origin of their own, named `cv1touch`, in cv1touch's own coordinates. Haptics go back to `cv1touchd` over its control socket, `$XDG_RUNTIME_DIR/cv1touch/control.sock`.

Start `cv1touchd` before `monado-service`: Monado enables the cv1touch controllers when it sees `cv1touchd` running at startup, and otherwise leaves Monado's controllers untouched. Set `XRT_CV1TOUCH_ENABLE=0` in Monado's environment to disable the driver (for example, to use Monado's built-in Rift driver instead).

[`common/cv1touch_shm.h`](../common/cv1touch_shm.h) defines the shared memory: each controller's pose (`orient` as x, y, z, w and `pos` in metres), velocities, buttons, touches, trigger, grip, stick and battery, under a seqlock with the reader rules and helpers for C readers. Its `alignment` block carries the SteamVR alignment, which the SteamVR driver applies; Monado gets its alignment through libmonado instead, as below.

## Headset alignment

Headset alignment works as described in [setup](setup.md#guided-setup), with one difference: when SteamVR is not running and the active OpenXR runtime supports headless sessions (`XR_MND_headless`), `cv1touch` reads the headset's pose from it instead of from SteamVR. It opens a session that draws nothing and reads where the headset is in the runtime's `STAGE` space, at the same instants as the controllers (through `XR_KHR_convert_timespec_time`). The alignment is saved in `registration.json` as usual, with `openxr` as its tracking system and an ID made from the headset's name in place of a SteamVR universe ID.

Set `CV1TOUCH_RUNTIME=openvr` or `CV1TOUCH_RUNTIME=openxr` to choose the runtime yourself. Otherwise SteamVR is used while it runs.

Without SteamVR, setup leaves out Controller model, which fits SteamVR's controller models.

Monado places tracking origins itself, so `cv1touch` hands it the result: setup sets the offset of Monado's `cv1touch` tracking origin through libmonado after Headset alignment, Sensor positions and Floor level. Monado keeps the offset until `monado-service` exits. After it starts again, run:

```sh
cv1touch monado-offset
```

To start Monado after `cv1touchd` and reapply the alignment on every start, add a drop-in with `systemctl --user edit monado.service` (the pause lets Monado open its socket first):

```ini
[Unit]
After=cv1touchd.service

[Service]
ExecStartPost=-/bin/sh -c 'sleep 2; exec %h/.local/bin/cv1touch monado-offset'
```

If the headset alignment was made through SteamVR, `cv1touch monado-offset` refuses it: redo Headset alignment with Monado running and SteamVR closed.
