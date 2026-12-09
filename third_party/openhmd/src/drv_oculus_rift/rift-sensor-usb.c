/*
 * Rift sensor USB device handling.
 * Copyright 2014-2015 Philipp Zabel
 * Copyright 2019-2021 Jan Schmidt
 * SPDX-License-Identifier: BSL-1.0
 */

#include "../log-output.h"
#include <libusb.h>
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <assert.h>
#include <inttypes.h>
#include <math.h>

#include "rift-sensor-usb.h"

#include "sensor/ar0134.h"
#include "sensor/mt9v034.h"
#include "sensor/esp770u.h"
#include "sensor/esp570.h"
#include "sensor/uvc.h"

#define ASSERT_MSG(_v, label, ...) if(!(_v)){ ohmd_log_fprintf(stderr, __VA_ARGS__); goto label; }

typedef struct rift_sensor_usb_device rift_sensor_usb_device;

static bool rift_sensor_usb_start (rift_sensor_device *device, uint8_t min_frames, rift_sensor_device_frame_cb frame_cb, void *cb_data);
static void rift_sensor_usb_stop (rift_sensor_device *device);
static void rift_sensor_usb_free (rift_sensor_device *device);
static void rift_sensor_usb_request_stop(rift_sensor_device *device);
static void rift_sensor_usb_retry(rift_sensor_device *device, uint64_t now_ns);
static bool rift_sensor_usb_standby(rift_sensor_device *device, bool standby);

static rift_sensor_device_funcs usb_device_funcs =
{
	rift_sensor_usb_start,
	rift_sensor_usb_stop,
	rift_sensor_usb_free,
	rift_sensor_usb_request_stop,
	rift_sensor_usb_retry,
	rift_sensor_usb_standby,
};

struct rift_sensor_usb_device
{
	rift_sensor_device base;

	ohmd_context* ohmd_ctx;
	int id;
	char serial_no[32];
	uint8_t hmd_radio_id[5];

	libusb_device_handle *usb_devh;
	uint16_t usb_pid;
	bool usb2_mode;

	/* Interface 1 is on its streaming alternate setting, transfers running or in standby */
	int stream_started;
	/* AR0134 is currently held in 0x10d8 soft standby */
	bool in_standby;
	struct rift_sensor_uvc_stream uvc_stream;

	rift_sensor_device_frame_cb frame_cb;
	void *frame_cb_data;
};

static double flash_float(const uint8_t *p)
{
	float v;
	memcpy(&v, p, sizeof v);
	return v;
}

static double flash_double(const uint8_t *p)
{
	double v;
	memcpy(&v, p, sizeof v);
	return v;
}

/* Rejects intrinsics that are not finite or put the principal point outside the image. */
static bool sensor_intrinsics_valid(double fx, double fy, double cx, double cy,
		const double *k, int n_k, int width, int height)
{
	if (!isfinite(fx) || !isfinite(fy) || fx <= 0 || fy <= 0 ||
	    !(cx >= 0 && cx <= width) || !(cy >= 0 && cy <= height))
		return false;
	for (int i = 0; i < n_k; i++)
		if (!isfinite(k[i]))
			return false;
	return true;
}

static int
rift_sensor_read_calibration(rift_sensor_usb_device *dev)
{
	uint8_t buf[128];
	rift_sensor_camera_params *calib = &dev->base.calib;
	double * const A = calib->camera_matrix.m;
	double * const k = calib->dist_coeffs;
	double fx, fy, cx, cy;
	double k1, k2, k3, k4;
	double p1, p2;
	int ret;

	/* Copy the frame width and height from the UVC setup */
	calib->width = dev->uvc_stream.width;
	calib->height = dev->uvc_stream.height;

	LOGI("camera width %d height %d", calib->width, calib->height);

	switch (dev->usb_pid) {
		case CV1_PID:
			/* Read a 128-byte block at EEPROM address 0x1d000 */
			ret = rift_sensor_esp770u_flash_read(dev->usb_devh, 0x1d000, buf, sizeof buf);
			if (ret < 0)
				return ret;

			/* Fisheye distortion model parameters from firmware */
			/* FIXME: Need to endian swap for BE systems: */
			fx = fy = flash_float(buf + 0x30);
			cx = flash_float(buf + 0x34);
			cy = flash_float(buf + 0x38);

			k1 = flash_float(buf + 0x48);
			k2 = flash_float(buf + 0x4c);
			k3 = flash_float(buf + 0x50);
			k4 = flash_float(buf + 0x54);

			LOGI("f = [ %7.3f %7.3f ], c = [ %7.3f %7.3f ]", fx, fy, cx, cy);
			LOGI("k = [ %9.6f %9.6f %9.6f %9.6f ]", k1, k2, k3, k4);

			/*
			 * k = [ k₁ k₂, k₃, k4 ] for CV1 fisheye distortion
			 */
			k[0] = k1; k[1] = k2; k[2] = k3; k[3] = k4;
			if (!sensor_intrinsics_valid(fx, fy, cx, cy, k, 4, calib->width, calib->height))
				return -1;
			calib->dist_fisheye = true;
			calib->is_cv1 = true;
			break;
		case DK2_PID: {
			int i;

			/* Read 4 32-byte blocks at EEPROM address 0x2000 */
			for (i = 0; i < 128; i += 32) {
				ret = esp570_eeprom_read(dev->usb_devh, 0x2000 + i, buf + i, 32);
				if (ret < 0)
					return ret;
			}

			/* FIXME: Need to endian swap for BE systems: */
			fx = flash_double(buf + 18);
			fy = flash_double(buf + 30);
			cx = flash_double(buf + 42);
			cy = flash_double(buf + 54);
			k1 = flash_double(buf + 66);
			k2 = flash_double(buf + 78);
			p1 = flash_double(buf + 90);
			p2 = flash_double(buf + 102);
			k3 = flash_double(buf + 114);

			LOGI("f = [ %7.3f %7.3f ], c = [ %7.3f %7.3f ]", fx, fy, cx, cy);
			LOGI("p = [ %9.6f %9.6f ]", p1, p2);
			LOGI("k = [ %9.6f %9.6f %9.6f ]", k1, k2, k3);

			/*
			 * k = [ k₁ k₂, p1, p2, k₃, k4 ] for DK2 distortion
			 */
			k[0] = k1; k[1] = k2;
			k[2] = p1; k[3] = p2;
			k[4] = k3;
			if (!sensor_intrinsics_valid(fx, fy, cx, cy, k, 5, calib->width, calib->height))
				return -1;
			calib->dist_fisheye = false;
			calib->is_cv1 = false;
			break;
		}
		default:
			return -1;
	}

	/*
	 *     ⎡ fx 0  cx ⎤
	 * A = ⎢ 0  fy cy ⎥
	 *     ⎣ 0  0  1  ⎦
	 */
	A[0] = fx;  A[1] = 0.0; A[2] = cx;
	A[3] = 0.0; A[4] = fy;  A[5] = cy;
	A[6] = 0.0; A[7] = 0.0; A[8] = 1.0;

	return 0;
}

static bool sensor_usb2_mode(libusb_device *device, uint16_t bcd_usb)
{
	int speed = libusb_get_device_speed(device);
	if (speed >= LIBUSB_SPEED_SUPER) return false;
	if (speed == LIBUSB_SPEED_LOW || speed == LIBUSB_SPEED_FULL || speed == LIBUSB_SPEED_HIGH)
		return true;
	return bcd_usb < 0x300;
}

rift_sensor_device *rift_sensor_usb_new (ohmd_context* ohmd_ctx, int id, const char *serial_no,
	libusb_context *usb_ctx, libusb_device_handle *usb_devh, const uint8_t hmd_radio_id[5], int *error_code)
{
	rift_sensor_usb_device *dev = NULL;
	int ret, i;
	int unused_error;

	if (!error_code)
		error_code = &unused_error;

	libusb_device *usb_dev = libusb_get_device(usb_devh);
	struct libusb_device_descriptor desc;
	ret = libusb_get_device_descriptor(usb_dev, &desc);
	if (ret < 0) {
		ohmd_log_printf ("Failed to read device descriptor!\n");
		libusb_close (usb_devh);
		*error_code = ret;
		return NULL;
	}

	dev = ohmd_alloc(ohmd_ctx, sizeof (rift_sensor_usb_device));
	if (!dev) { libusb_close(usb_devh); *error_code = LIBUSB_ERROR_NO_MEM; return NULL; }
	dev->base.funcs = &usb_device_funcs;
	dev->base.usb_device = usb_dev;
	dev->uvc_stream.device_gone = &dev->base.usb_gone;

	dev->ohmd_ctx = ohmd_ctx;
	dev->id = id;

	for (i = 0; i < 5; i++)
		dev->hmd_radio_id[i] = hmd_radio_id[i];

	strcpy ((char *) dev->serial_no, (char *) serial_no);
	dev->usb_devh = usb_devh;
	dev->usb_pid = desc.idProduct;
	dev->usb2_mode = sensor_usb2_mode(usb_dev, desc.bcdUSB);

	ohmd_log_printf ("Opened Rift Sensor %d w/ Serial %s. Connecting to Radio address 0x%02x%02x%02x%02x%02x\n",
		id, serial_no, hmd_radio_id[0], hmd_radio_id[1], hmd_radio_id[2], hmd_radio_id[3], hmd_radio_id[4]);

	dev->uvc_stream.sensor_id = id;
	ret = rift_sensor_uvc_stream_setup (ohmd_ctx, usb_ctx, dev->usb_devh, &desc, dev->usb2_mode, &dev->uvc_stream);
	ASSERT_MSG(ret >= 0, fail, "could not prepare for streaming\n");
	dev->base.cv1touch_video_format = dev->uvc_stream.format == OHMD_VIDEO_FRAME_FORMAT_JPEG ?
		OHMD_CV1TOUCH_VIDEO_JPEG : OHMD_CV1TOUCH_VIDEO_RAW;
	dev->uvc_stream.frames_dropped = &dev->base.cv1touch_frames_dropped;

#if !HAVE_LIBJPEG
	if (dev->uvc_stream.format == OHMD_VIDEO_FRAME_FORMAT_JPEG) {
		LOGE("Sensor is connected to USB 2.0, but OpenHMD was compiled without libjpeg support. Please rebuild or connect to a USB 3.0 port");
		goto fail;
	}
#endif

	LOGV("Sensor %d - reading Calibration\n", id);
	ret = rift_sensor_read_calibration(dev);
	if (ret < 0) {
		LOGE("Failed to read Rift sensor calibration data");
		goto fail;
	}

	return (rift_sensor_device *)(dev);

fail:
	*error_code = ret < 0 ? ret : -1;
	if (dev)
		rift_sensor_usb_free ((rift_sensor_device *) dev);
	return NULL;
}

static void frame_captured_cb(rift_sensor_uvc_stream *stream, ohmd_video_frame *vframe, void *cb_data)
{
	rift_sensor_device *base_dev = (rift_sensor_device *)(cb_data);
	rift_sensor_usb_device *dev = (rift_sensor_usb_device *)(cb_data);

	dev->frame_cb (base_dev, vframe, dev->frame_cb_data);
}

static bool rift_sensor_usb_start(rift_sensor_device *base_dev, uint8_t min_frames,
		rift_sensor_device_frame_cb frame_cb, void *cb_data)
{
	rift_sensor_usb_device *dev = (rift_sensor_usb_device *)(base_dev);
	int ret;

	LOGV("Sensor %d starting stream\n", dev->id);

	dev->frame_cb = frame_cb;
	dev->frame_cb_data = cb_data;
	dev->uvc_stream.wanted_cb = base_dev->cv1touch_wanted;
	dev->uvc_stream.wanted_data = base_dev->cv1touch_wanted_data;
	dev->uvc_stream.frames_received = base_dev->cv1touch_frames_received;
	base_dev->stream_status = (ohmd_cv1touch_sensor_stream){
		.error_kind = OHMD_CV1TOUCH_STREAM_ERROR_OTHER,
	};
	ret = rift_sensor_uvc_stream_start (&dev->uvc_stream, min_frames, frame_captured_cb, dev);
	if (ret < 0)
		base_dev->stream_status = dev->uvc_stream.start_status;
	ASSERT_MSG(ret >= 0, fail, "could not start streaming\n");
	dev->stream_started = 1;
	dev->in_standby = false;

	/* Enable radio sync */
	switch (dev->usb_pid) {
			case CV1_PID:
			{
				LOGV("Sensor %d - enabling exposure sync\n", dev->id);
				ret = rift_sensor_ar0134_init(dev->usb_devh, dev->usb2_mode);
				if (ret < 0)
					goto fail;

				LOGV("Sensor %d - setting up radio\n", dev->id);
				ret = rift_sensor_esp770u_setup_radio(dev->usb_devh, dev->hmd_radio_id);
				if (ret < 0)
					goto fail;

				break;
			}
			case DK2_PID:
			{

				LOGV("Sensor %d - setting up\n", dev->id);
					ret = mt9v034_setup(dev->usb_devh);
				if (ret < 0)
					goto fail;

				LOGV("Sensor %d - enabling exposure sync\n", dev->id);
				ret = mt9v034_set_sync(dev->usb_devh, true);
				if (ret < 0)
					goto fail;
				break;
			}
	}


	LOGV("Sensor %d video streaming\n", dev->id);
	base_dev->stream_status = (ohmd_cv1touch_sensor_stream){
		.alt_setting = dev->uvc_stream.alt_setting,
	};

	return true;
fail:
	if (dev->stream_started) {
		/* Sensor setup failed on a running stream: roll it back. */
		rift_sensor_uvc_stream_stop(&dev->uvc_stream);
		dev->stream_started = 0;
		if (ret == -EIO || ret == -ETIMEDOUT || ret == LIBUSB_ERROR_TIMEOUT)
			base_dev->stream_status.error_kind = OHMD_CV1TOUCH_STREAM_ERROR_SENSOR_INIT;
		base_dev->stream_status.error_code = ret;
	}
	if (!base_dev->stream_status.error_code)
		base_dev->stream_status.error_code = ret;
	return false;
}

static void rift_sensor_usb_request_stop(rift_sensor_device *device)
{
	rift_sensor_usb_device *dev = (rift_sensor_usb_device *)device;
	rift_sensor_uvc_stream_request_stop(&dev->uvc_stream);
}

static void rift_sensor_usb_retry(rift_sensor_device *device, uint64_t now_ns)
{
	rift_sensor_usb_device *dev = (rift_sensor_usb_device *)device;
	if (dev->stream_started)
		rift_sensor_uvc_stream_retry(&dev->uvc_stream, now_ns);
}

/* The AR0134 stops exposing before the transfers are reaped, and starts again only once they
 * are resubmitted. */
static bool rift_sensor_usb_standby(rift_sensor_device *device, bool standby)
{
	rift_sensor_usb_device *dev = (rift_sensor_usb_device *)device;
	if (!dev->stream_started || dev->usb_pid != CV1_PID)
		return false;
	if (standby) {
		if (rift_sensor_ar0134_set_standby(dev->usb_devh, true) < 0)
			return false;
		dev->in_standby = true;
		rift_sensor_uvc_stream_pause(&dev->uvc_stream);
		return true;
	}
	if (rift_sensor_uvc_stream_resume(&dev->uvc_stream) != 0)
		return false;
	if (rift_sensor_ar0134_set_standby(dev->usb_devh, false) < 0)
		return false;
	dev->in_standby = false;
	return true;
}

void
rift_sensor_usb_stop (rift_sensor_device *dev)
{
	rift_sensor_usb_device *udev = (rift_sensor_usb_device *)(dev);

	if (udev->stream_started) {
		bool was_standby = udev->in_standby;
		udev->in_standby = false;
		if (was_standby) {
			/* Pause any transfers before letting the sensor free-run so no frame is queued
			 * while the bridge drains its pipeline for alt 0. */
			rift_sensor_uvc_stream_pause(&udev->uvc_stream);
			if (udev->usb_pid == CV1_PID &&
			    !__atomic_load_n(&udev->base.usb_gone, __ATOMIC_RELAXED))
				(void)rift_sensor_ar0134_free_run(udev->usb_devh);
		}
		rift_sensor_uvc_stream_stop(&udev->uvc_stream);
		udev->stream_started = false;
	}
}

void
rift_sensor_usb_free (rift_sensor_device *base_dev)
{
	if (base_dev == NULL)
		return;

	rift_sensor_usb_device *dev = (rift_sensor_usb_device *)(base_dev);
	rift_sensor_usb_stop(base_dev);

	rift_sensor_uvc_stream_clear(&dev->uvc_stream);

	if (dev->usb_devh)
		libusb_close (dev->usb_devh);

	free (dev);
}
