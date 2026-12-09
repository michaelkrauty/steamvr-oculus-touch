// Copyright 2021, Jan Schmidt <thaytan@noraisin.net>
// SPDX-License-Identifier: BSL-1.0
/*
 * OpenHMD - Free and Open Source API and drivers for immersive technology.
 */

#include <stdbool.h>
#include "openhmd_cv1touch.h"
#include <stdint.h>

#include "ohmd-video.h"
#include "rift-tracker-common.h"

/* Oculus Rift driver - interface for a Rift Sensor video device */
#ifndef __RIFT_SENSOR_DEVICE_H__
#define __RIFT_SENSOR_DEVICE_H__

typedef struct rift_sensor_camera_params rift_sensor_camera_params;
typedef struct rift_sensor_device rift_sensor_device;
typedef struct rift_sensor_device_funcs rift_sensor_device_funcs;

typedef void (*rift_sensor_device_frame_cb)(struct rift_sensor_device *dev, ohmd_video_frame *frame, void *cb_data);
struct libusb_device;

struct rift_sensor_camera_params {
	bool is_cv1; /* CV1 has fisheye distortion, DK2 does not */

	/* Frame width and height */
	int width;
	int height;

	dmat3 camera_matrix;
	bool dist_fisheye;
	double dist_coeffs[5];
};

struct rift_sensor_device_funcs {
	bool (*start) (rift_sensor_device *device, uint8_t min_frames, rift_sensor_device_frame_cb frame_cb, void *cb_data);
	void (*stop) (rift_sensor_device *device);
	void (*free) (rift_sensor_device *device);
	/* Must return without waiting for callbacks, locks or device I/O. */
	void (*request_stop) (rift_sensor_device *device);
	/* Engine thread only, outside tracker/sensor locks. */
	void (*retry) (rift_sensor_device *device, uint64_t now_ns);
	/* Fast sleep (true) of a started stream, keeping its streaming alternate setting, or waking
	 * from it (false). False when that failed or the device has no fast sleep; stop then
	 * suspends the stream from whatever state it was left in. */
	bool (*standby) (rift_sensor_device *device, bool standby);
};

struct rift_sensor_device {
	rift_sensor_device_funcs *funcs;
	rift_sensor_camera_params calib;
	ohmd_cv1touch_sensor_stream stream_status;
	/* Set before capture starts. Quality counters are relaxed atomics. */
	uint32_t cv1touch_video_format;
	uint64_t cv1touch_frames_decoded;
	uint64_t cv1touch_frames_dropped;
	/* Set before capture starts; valid until streaming callbacks have stopped. */
	bool (*cv1touch_wanted)(void *data);
	void *cv1touch_wanted_data;
	uint64_t *cv1touch_frames_received;
	/* Retained after NO_DEVICE, read by the engine without taking the USB event lock. */
	uint32_t usb_gone;
	/* cv1touch: the USB device this one has open, for as long as it is open; compared, never
	 * used. NULL for a device that is not on USB. */
	const struct libusb_device *usb_device;
};

#define rift_sensor_device_start_video(d,min_frames,frame_cb,frame_cb_data) \
		(d)->funcs->start((d), (min_frames), (frame_cb), (frame_cb_data))

#define rift_sensor_device_request_stop(d) (d)->funcs->request_stop((d))
#define rift_sensor_device_retry(d, now) (d)->funcs->retry((d), (now))
#define rift_sensor_device_stop_video(d) (d)->funcs->stop((d))
#define rift_sensor_device_standby(d, on) (d)->funcs->standby((d), (on))
#define rift_sensor_device_free(d) (d)->funcs->free((d))

#endif
