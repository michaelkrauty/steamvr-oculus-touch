// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 michaelkrauty

#include "uvc-layout.h"
#include "test_util.h"

static void check_layout(int frame, int packet, bool compressed, bool whole_ms,
                         int expected_n, int expected_per)
{
	int n, per;
	uvc_transfer_layout(frame, packet, compressed, whole_ms, &n, &per);
	CHECK(n == expected_n && per == expected_per);
	CHECK(n * per >= (compressed ? UVC_COMPRESSED_QUEUED_PACKETS :
		2 * ((frame + packet - 1) / packet)));
	if (whole_ms) CHECK(per % 8 == 0);
	else CHECK(per * packet <= (compressed ? 32 * 1024 : UVC_LINUX_MAX_TRANSFER_BYTES));
}

int main(void)
{
	check_layout(1280 * 960, 16384, false, false, 20, 8);
	check_layout(1280 * 960, 2048, true, false, 16, 16);
	check_layout(752 * 480, 3060, false, false, 8, 30);
	check_layout(1280 * 960, 16384, false, true, 5, 32);
	check_layout(1280 * 960, 2048, true, true, 8, 32);
	check_layout(752 * 480, 3060, false, true, 8, 32);
	puts("test_uvc_layout: ok");
	return 0;
}
