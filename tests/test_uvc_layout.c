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
	else CHECK(per * packet <= (compressed ? UVC_LINUX_COMPRESSED_MAX_TRANSFER_BYTES :
		UVC_LINUX_MAX_TRANSFER_BYTES));
}

static void check_steps(int frame, int packet, bool compressed, bool whole_ms,
                        int expected_count,
                        const struct uvc_transfer_layout_step *expected,
                        int max_total_bytes)
{
	struct uvc_transfer_layout_step steps[UVC_MAX_LAYOUT_STEPS];
	int count = uvc_transfer_layout_steps(frame, packet, compressed, whole_ms, steps);
	CHECK(count == expected_count);
	int min_packets = compressed ? UVC_COMPRESSED_QUEUED_PACKETS :
		UVC_QUEUED_FRAMES * ((frame + packet - 1) / packet);
	int fallback_cap = compressed ? UVC_LINUX_COMPRESSED_MAX_TRANSFER_BYTES :
		UVC_LINUX_MAX_TRANSFER_BYTES;
	for (int i = 0; i < count; i++) {
		CHECK(steps[i].num_transfers == expected[i].num_transfers);
		CHECK(steps[i].packets_per_transfer == expected[i].packets_per_transfer);
		CHECK(steps[i].require_dev_mem == expected[i].require_dev_mem);
		CHECK(steps[i].num_transfers * steps[i].packets_per_transfer >= min_packets);
		CHECK(steps[i].packets_per_transfer <= UVC_MAX_PACKETS_PER_TRANSFER);
		int transfer_bytes = steps[i].packets_per_transfer * packet;
		CHECK(steps[i].num_transfers * transfer_bytes <= max_total_bytes);
		if (whole_ms) {
			CHECK(steps[i].packets_per_transfer % 8 == 0);
			CHECK(!steps[i].require_dev_mem);
		} else if (!steps[i].require_dev_mem) {
			CHECK(transfer_bytes <= fallback_cap);
		} else {
			CHECK(transfer_bytes > fallback_cap);
		}
		if (i > 0)
			CHECK(steps[i].packets_per_transfer < steps[i - 1].packets_per_transfer);
	}
	CHECK(!steps[count - 1].require_dev_mem);
}

static void check_packet_timestamps(void)
{
	const uint64_t base = 10000000000ULL;
	CHECK(uvc_iso_packet_ts(base, 32, 31) == base);
	CHECK(uvc_iso_packet_ts(base, 32, 30) == base - UVC_ISO_PACKET_INTERVAL_NS);
	CHECK(uvc_iso_packet_ts(base, 32, 0) == base - 31 * UVC_ISO_PACKET_INTERVAL_NS);
	CHECK(uvc_iso_packet_ts(base, 16, 0) == base - 15 * UVC_ISO_PACKET_INTERVAL_NS);
	CHECK(uvc_iso_packet_ts(base, 16, 15) == base);
	CHECK(uvc_iso_packet_ts(base, 8, 0) == base - 7 * UVC_ISO_PACKET_INTERVAL_NS);
	CHECK(uvc_iso_packet_ts(base, 8, 7) == base);
	CHECK(uvc_iso_packet_ts(base, 1, 0) == base);
	CHECK(uvc_iso_packet_ts(base, 0, 0) == base);
	CHECK(uvc_iso_packet_ts(base, 32, -1) == base - 31 * UVC_ISO_PACKET_INTERVAL_NS);
	CHECK(uvc_iso_packet_ts(base, 32, 40) == base);
	/* Underflow guards for small timestamps. */
	CHECK(uvc_iso_packet_ts(0, 32, 0) == 0);
	CHECK(uvc_iso_packet_ts(100000, 32, 0) == 0);
	CHECK(uvc_iso_packet_ts(31 * UVC_ISO_PACKET_INTERVAL_NS, 32, 0) == 0);
	CHECK(uvc_iso_packet_ts(31 * UVC_ISO_PACKET_INTERVAL_NS + 1, 32, 0) == 1);
}

int main(void)
{
	check_layout(1280 * 960, 16384, false, false, 20, 8);
	check_layout(1280 * 960, 2048, true, false, 16, 16);
	check_layout(752 * 480, 3060, false, false, 8, 30);
	check_layout(1280 * 960, 16384, false, true, 5, 32);
	check_layout(1280 * 960, 2048, true, true, 8, 32);
	check_layout(752 * 480, 3060, false, true, 8, 32);

	const struct uvc_transfer_layout_step linux_raw[] = {
		{5, 32, true},
		{10, 16, true},
		{20, 8, false},
	};
	check_steps(1280 * 960, 16384, false, false, 3, linux_raw, 2560 * 1024);

	const struct uvc_transfer_layout_step linux_compressed[] = {
		{8, 32, true},
		{16, 16, false},
	};
	check_steps(1280 * 960, 2048, true, false, 2, linux_compressed, 512 * 1024);

	const struct uvc_transfer_layout_step linux_dk2[] = {
		{8, 30, false},
	};
	check_steps(752 * 480, 3060, false, false, 1, linux_dk2, 8 * 30 * 3060);

	const struct uvc_transfer_layout_step linux_small_compressed[] = {
		{8, 32, false},
	};
	check_steps(1280 * 960, 1024, true, false, 1, linux_small_compressed, 256 * 1024);

	const struct uvc_transfer_layout_step win_raw[] = {
		{5, 32, false},
	};
	check_steps(1280 * 960, 16384, false, true, 1, win_raw, 2560 * 1024);

	const struct uvc_transfer_layout_step win_compressed[] = {
		{8, 32, false},
	};
	check_steps(1280 * 960, 2048, true, true, 1, win_compressed, 512 * 1024);

	const struct uvc_transfer_layout_step win_dk2[] = {
		{8, 32, false},
	};
	check_steps(752 * 480, 3060, false, true, 1, win_dk2, 8 * 32 * 3060);

	check_packet_timestamps();
	puts("test_uvc_layout: ok");
	return 0;
}
