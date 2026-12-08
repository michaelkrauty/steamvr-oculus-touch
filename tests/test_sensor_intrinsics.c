// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 michaelkrauty

/* A CV1 sensor's camera intrinsics come from its flash. A short flash read, non-finite values or
 * a principal point outside the image fail the calibration read instead of reaching the tracker. */
#define rift_sensor_uvc_get_cur fake_get_cur
#define rift_sensor_uvc_set_cur fake_set_cur
#include "sensor/esp770u.c"
#include "sensor/esp570.c"
#include "rift-sensor-usb.c"
#undef rift_sensor_uvc_get_cur
#undef rift_sensor_uvc_set_cur
#include "test_util.h"

static uint8_t flash[128];
static int data_len;

int fake_set_cur(libusb_device_handle *dev, uint8_t interface, uint8_t entity,
		uint8_t selector, void *data, uint16_t len)
{
	(void)dev; (void)interface; (void)entity; (void)selector; (void)data;
	return len;
}

int fake_get_cur(libusb_device_handle *dev, uint8_t interface, uint8_t entity,
		uint8_t selector, void *data, uint16_t len)
{
	(void)dev; (void)interface; (void)entity;
	if (selector != ESP770U_SELECTOR_DATA)
		return len;
	memcpy(data, flash, len < sizeof flash ? len : sizeof flash);
	return data_len;
}

static void put(int offset, float v)
{
	memcpy(flash + offset, &v, sizeof v);
}

static int read_with(float f, float cx, float cy, float k1, int len)
{
	memset(flash, 0, sizeof flash);
	put(0x30, f); put(0x34, cx); put(0x38, cy); put(0x48, k1);
	data_len = len;
	rift_sensor_usb_device dev = {0};
	dev.usb_pid = CV1_PID;
	dev.uvc_stream.width = 1280;
	dev.uvc_stream.height = 960;
	return rift_sensor_read_calibration(&dev);
}

int main(void)
{
	CHECK(read_with(715.0f, 640.0f, 480.0f, 0.1f, 128) == 0);
	CHECK(read_with(715.0f, 640.0f, 480.0f, 0.1f, 64) < 0);
	CHECK(read_with(NAN, 640.0f, 480.0f, 0.1f, 128) < 0);
	CHECK(read_with(0.0f, 640.0f, 480.0f, 0.1f, 128) < 0);
	CHECK(read_with(715.0f, 2000.0f, 480.0f, 0.1f, 128) < 0);
	CHECK(read_with(715.0f, 640.0f, -1.0f, 0.1f, 128) < 0);
	CHECK(read_with(715.0f, 640.0f, 480.0f, INFINITY, 128) < 0);
	return 0;
}
