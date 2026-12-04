/* cv1touch: how a sensor stream's isochronous transfers are laid out. */
#ifndef UVC_LAYOUT_H
#define UVC_LAYOUT_H

#include <stdbool.h>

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

#define UVC_COMPRESSED_QUEUED_PACKETS 256
#define UVC_LINUX_MAX_TRANSFER_BYTES (128 * 1024)

static inline void uvc_transfer_layout(int frame_size, int packet_size, bool compressed,
        bool whole_ms, int *num_transfers, int *packets_per_transfer)
{
	int packets = compressed ? UVC_COMPRESSED_QUEUED_PACKETS :
		(frame_size + packet_size - 1) / packet_size;
	if (whole_ms) {
		*packets_per_transfer = 32;
		*num_transfers = ((compressed ? packets : packets * UVC_QUEUED_FRAMES) + 31) / 32;
		return;
	}
	int max_packets = (compressed ? 32 * 1024 : UVC_LINUX_MAX_TRANSFER_BYTES) / packet_size;
	if (max_packets > 32) max_packets = 32;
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

#endif
