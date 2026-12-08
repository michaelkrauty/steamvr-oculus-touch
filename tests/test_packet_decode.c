// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 michaelkrauty

/* Rift HID report decoding under UBSan: sign-bit samples and 32-bit fields decode without
 * signed shift overflow, and a radio report's unreadable first message leaves the second intact. */
#include "packet.c"
#include "test_util.h"

static void check_samples(void)
{
	unsigned char buf[64] = {0};
	buf[3] = 1;
	buf[8] = 0x00; buf[9] = 0x00; buf[10] = 0x00; buf[11] = 0x80; /* timestamp */
	buf[12] = 0x80; /* accel x: most negative 21-bit value */
	memset(buf + 20, 0xff, 8); /* gyro: -1, -1, -1 */
	pkt_tracker_sensor msg;
	CHECK(decode_tracker_sensor_msg_dk2(&msg, buf, sizeof buf));
	CHECK(msg.timestamp == 0x80000000u);
	CHECK(msg.samples[0].accel[0] == -(1 << 20));
	CHECK(msg.samples[0].accel[1] == 0 && msg.samples[0].accel[2] == 0);
	for (int i = 0; i < 3; i++)
		CHECK(msg.samples[0].gyro[i] == -1);
}

static void check_radio_report(void)
{
	unsigned char buf[RIFT_RADIO_REPORT_SIZE] = {0};
	buf[0] = RIFT_RADIO_REPORT_ID;
	buf[3] = 0x1c; buf[5] = 0x7f;                          /* message 0: unknown device */
	buf[31] = 0x1c; buf[33] = RIFT_TOUCH_CONTROLLER_RIGHT; /* message 1: Touch */
	buf[37] = 0x80;                                        /* timestamp high byte */
	buf[51] = 0xff; buf[52] = 0x03;                        /* trigger 1023 */
	pkt_rift_radio_report r;
	CHECK(decode_rift_radio_report(&r, buf, sizeof buf));
	CHECK(!r.message[0].valid);
	CHECK(r.message[1].valid);
	CHECK(r.message[1].device_type == RIFT_TOUCH_CONTROLLER_RIGHT);
	CHECK(r.message[1].touch.timestamp == 0x80000000u);
	CHECK(r.message[1].touch.trigger == 1023);
}

int main(void)
{
	check_samples();
	check_radio_report();
	return 0;
}
