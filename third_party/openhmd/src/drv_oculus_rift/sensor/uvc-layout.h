/* cv1touch: how a sensor stream's isochronous transfers are laid out. */
#ifndef UVC_LAYOUT_H
#define UVC_LAYOUT_H

#include <stdbool.h>
#include <stdint.h>

/* Frames' worth of packets the queued transfers cover. A transfer goes back in flight only when the
 * USB event thread, which serves every sensor, gets to its completion: with one frame's worth
 * (9.4 ms for a CV1 sensor at 125 us a packet) a ~6 ms stall of that thread (preempted, or waiting
 * on the tracker's locks) ran every sensor's queue dry and lost video on all of them at once. */
#define UVC_QUEUED_FRAMES 2

/* libusb's WinUSB backend rejects an isochronous transfer that is not whole 1 ms bus frames: with a
 * packet every 125 us microframe, a multiple of 8 packets. */
#ifdef _WIN32
#define UVC_WHOLE_MS_TRANSFERS true
#else
#define UVC_WHOLE_MS_TRANSFERS false
#endif

#define UVC_MAX_PACKETS_PER_TRANSFER 32
#define UVC_COMPRESSED_QUEUED_PACKETS 256
#define UVC_LINUX_MAX_TRANSFER_BYTES (128 * 1024)
#define UVC_LINUX_COMPRESSED_MAX_TRANSFER_BYTES (32 * 1024)
#define UVC_LINUX_PREFERRED_RAW_TRANSFER_BYTES (512 * 1024)
#define UVC_LINUX_MEDIUM_RAW_TRANSFER_BYTES (256 * 1024)
#define UVC_LINUX_PREFERRED_COMPRESSED_TRANSFER_BYTES (64 * 1024)
#define UVC_MAX_LAYOUT_STEPS 3

/* HS/SS UVC isochronous endpoints here use bInterval = 1 (one 125 us microframe per packet). */
#define UVC_ISO_PACKET_INTERVAL_NS 125000ULL

struct uvc_transfer_layout_step {
	int num_transfers;
	int packets_per_transfer;
	bool require_dev_mem;
};

static inline void uvc_transfer_layout(int frame_size, int packet_size, bool compressed,
        bool whole_ms, int *num_transfers, int *packets_per_transfer)
{
	int packets = compressed ? UVC_COMPRESSED_QUEUED_PACKETS :
		(frame_size + packet_size - 1) / packet_size;
	if (whole_ms) {
		*packets_per_transfer = UVC_MAX_PACKETS_PER_TRANSFER;
		*num_transfers = ((compressed ? packets : packets * UVC_QUEUED_FRAMES) +
			UVC_MAX_PACKETS_PER_TRANSFER - 1) / UVC_MAX_PACKETS_PER_TRANSFER;
		return;
	}
	int max_packets = (compressed ? UVC_LINUX_COMPRESSED_MAX_TRANSFER_BYTES :
		UVC_LINUX_MAX_TRANSFER_BYTES) / packet_size;
	if (max_packets > UVC_MAX_PACKETS_PER_TRANSFER) max_packets = UVC_MAX_PACKETS_PER_TRANSFER;
	if (max_packets < 1) max_packets = 1;
	if (compressed) {
		*packets_per_transfer = max_packets;
		*num_transfers = (packets + max_packets - 1) / max_packets;
	} else {
		int per_frame = (packets + max_packets - 1) / max_packets;
		*packets_per_transfer = (packets + per_frame - 1) / per_frame;
		*num_transfers = per_frame * UVC_QUEUED_FRAMES;
	}
}

/* Ordered preferred-to-fallback transfer layouts. On Linux (!whole_ms), larger transfers reduce
 * xHCI interrupts and usbfs ioctls, but are allowed only when every transfer in the stream gets
 * zero-copy device memory via libusb_dev_mem_alloc; heap fallback stays within the safe kmalloc
 * cap (128 KiB raw, 32 KiB compressed). On Windows (whole_ms), WinUSB always uses 32-packet
 * whole-ms transfers with no step-down. */
static inline int uvc_transfer_layout_steps(int frame_size, int packet_size, bool compressed,
        bool whole_ms, struct uvc_transfer_layout_step steps[UVC_MAX_LAYOUT_STEPS])
{
	int fallback_n, fallback_per;
	uvc_transfer_layout(frame_size, packet_size, compressed, whole_ms, &fallback_n, &fallback_per);
	if (whole_ms) {
		steps[0] = (struct uvc_transfer_layout_step){
			.num_transfers = fallback_n,
			.packets_per_transfer = fallback_per,
			.require_dev_mem = false,
		};
		return 1;
	}

	int total_packets = compressed ? UVC_COMPRESSED_QUEUED_PACKETS :
		((frame_size + packet_size - 1) / packet_size) * UVC_QUEUED_FRAMES;
	int fallback_cap = compressed ? UVC_LINUX_COMPRESSED_MAX_TRANSFER_BYTES :
		UVC_LINUX_MAX_TRANSFER_BYTES;
	int caps[2];
	int n_caps = 0;
	if (compressed) {
		caps[n_caps++] = UVC_LINUX_PREFERRED_COMPRESSED_TRANSFER_BYTES;
	} else {
		caps[n_caps++] = UVC_LINUX_PREFERRED_RAW_TRANSFER_BYTES;
		caps[n_caps++] = UVC_LINUX_MEDIUM_RAW_TRANSFER_BYTES;
	}

	int count = 0;
	int prev_per = 0;
	for (int i = 0; i < n_caps; i++) {
		int per = caps[i] / packet_size;
		if (per > UVC_MAX_PACKETS_PER_TRANSFER)
			per = UVC_MAX_PACKETS_PER_TRANSFER;
		if (per <= fallback_per || per * packet_size <= fallback_cap)
			continue;
		if (prev_per != 0 && per >= prev_per)
			continue;
		steps[count++] = (struct uvc_transfer_layout_step){
			.num_transfers = (total_packets + per - 1) / per,
			.packets_per_transfer = per,
			.require_dev_mem = true,
		};
		prev_per = per;
	}

	steps[count++] = (struct uvc_transfer_layout_step){
		.num_transfers = fallback_n,
		.packets_per_transfer = fallback_per,
		.require_dev_mem = false,
	};
	return count;
}

/* Estimate an isochronous packet's bus-arrival timestamp from its transfer completion time. */
static inline uint64_t uvc_iso_packet_ts(uint64_t urb_done_ns, int num_iso_packets, int packet_index)
{
	if (num_iso_packets <= 1 || packet_index >= num_iso_packets - 1)
		return urb_done_ns;
	if (packet_index < 0)
		packet_index = 0;
	uint64_t back_ns = (uint64_t)(num_iso_packets - 1 - packet_index) * UVC_ISO_PACKET_INTERVAL_NS;
	return urb_done_ns > back_ns ? urb_done_ns - back_ns : 0;
}

#endif
