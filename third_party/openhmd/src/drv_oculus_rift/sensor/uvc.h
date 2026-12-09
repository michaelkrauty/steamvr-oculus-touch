#ifndef __UVC_H__
#define __UVC_H__

#include <libusb.h>
#include <stdbool.h>
#include <stdatomic.h>
#include <stdint.h>
#include "openhmd_cv1touch.h"
#include "../ohmd-video.h"
#include "../rift-sensor-usb.h"

typedef struct rift_sensor_uvc_stream rift_sensor_uvc_stream;
typedef void (*rift_sensor_uvc_stream_frame_cb)(struct rift_sensor_uvc_stream *stream, ohmd_video_frame *frame, void *cb_data);

/* Why the assembler discarded an image, in the order the log summary lists them */
enum rift_sensor_uvc_discard {
	UVC_DISCARD_INCOMPLETE,
	UVC_DISCARD_TOO_LONG,
	UVC_DISCARD_HEADER,
	UVC_DISCARD_CAMERA_ERROR,
	UVC_DISCARD_TRANSFER,
	UVC_DISCARD_SEQUENCE,
	UVC_DISCARD_REASONS
};

struct rift_sensor_uvc_stream {
	uint32_t *device_gone;
	ohmd_context* ohmd_ctx;
	/* Sensor number in log lines */
	int sensor_id;

	ohmd_video_frame_format format;
	int stride;
	int width;
	int height;

	ohmd_mutex *frames_lock;
	int n_free_frames;
	ohmd_video_frame **free_frames;

	/* Frame data destination */
	ohmd_video_frame *cur_frame;

	/* Total size of a full frame in bytes */
	int frame_size;
	/* Current frame ID */
	int frame_id;
	/* Current PTS being accumulated */
	uint32_t cur_pts;
	/* The opening header carried a presentation time. Read only before the first boundary. */
	bool have_pts;
	/* Number of bytes collected from the current frame */
	int frame_collected;
	/* true if we're skipping the current frame */
	bool skip_frame;
	/* cv1touch: the current raw image is wanted by nothing: checked and counted, never
	 * copied or delivered. Latched at its boundary from wanted_cb. */
	bool idle;
	/* cv1touch: the current JPEG image is wanted by nothing: delivered for lightweight
	 * stream-health validation only, skipping full decode and blob/pose analysis. */
	bool jpeg_idle;
	/* An idle image came since the last delivery. */
	bool idle_gap;
	/* An image starts only at an observed FID/PTS boundary. */
	bool have_frame_id;
	/* A boundary has been accepted since this stream started. */
	bool have_boundary;
	/* Waking from standby: damage up to the second boundary is the wake's, not counted. */
	bool waking;
	bool frame_delivered;
	bool reject_next_frame;
	/* Inspect segment lengths only until the camera's JPEG scan begins. */
	size_t jpeg_header_offset;
	bool jpeg_scan_started;

	/* Time at which we started skipping frames */
	uint64_t skip_frame_start;

	/* Images discarded since discard_window_start, logged at most every 10 s */
	uint32_t discards[UVC_DISCARD_REASONS];
	uint32_t n_discards;
	/* Damaged packets seen while no new image could be identified. */
	uint32_t bad_packets;
	uint64_t discard_window_start;
	/* Optional device-owned lifetime counter; outlives all streaming callbacks. */
	uint64_t *frames_dropped;
	/* cv1touch: asked at each raw image boundary whether anything needs the image (NULL:
	 * everything is needed). Complete idle images are counted in *frames_received. */
	bool (*wanted_cb)(void *data);
	void *wanted_data;
	uint64_t *frames_received;

	/* USB streaming alt_setting and setup parameters kept for stream restart */
	int alt_setting;
	uint16_t product_id;
	bool usb2_mode;
	int packet_size;
	/* True once a stop cleared alternate setting 0: restart must re-commit UVC setup. */
	bool needs_recommit;
	/* Most recent failed start; copied before cleanup can change errno. */
	ohmd_cv1touch_sensor_stream start_status;

	int num_transfers;
	struct libusb_transfer **transfer;
	atomic_int active_transfers;
	/* Failed completions/submissions, retried by the engine even if all are parked */
	struct libusb_transfer **parked;
	int n_parked;
	uint64_t retry_after_ns; /* engine thread only */

	rift_sensor_uvc_stream_frame_cb frame_cb;
	void *frame_cb_data;

	libusb_context *usb_ctx;
	libusb_device_handle *devh;

	/* Stop must be visible to callbacks before the stopping thread takes libusb locks. */
	atomic_bool video_running;
	ohmd_video_frame **alloced_frames;
	int n_alloced_frames;
};

int rift_sensor_uvc_set_cur(libusb_device_handle *devh, uint8_t interface, uint8_t entity,
		uint8_t selector, void *data, uint16_t wLength);
int rift_sensor_uvc_get_cur(libusb_device_handle *devh, uint8_t interface, uint8_t entity,
		uint8_t selector, void *data, uint16_t wLength);

int rift_sensor_uvc_stream_setup (ohmd_context* ohmd_ctx, libusb_context *usb_ctx, libusb_device_handle *devh,
		struct libusb_device_descriptor *desc, bool usb2_mode,
		rift_sensor_uvc_stream *stream);
int rift_sensor_uvc_stream_clear (rift_sensor_uvc_stream *stream);

int rift_sensor_uvc_stream_start(rift_sensor_uvc_stream *stream, uint8_t min_frames,
	rift_sensor_uvc_stream_frame_cb frame_cb, void *frame_cb_data);

/* Standby: pause cancels and reaps every transfer but keeps the streaming alternate setting
 * and UVC setup; resume submits them again. */
void rift_sensor_uvc_stream_pause(rift_sensor_uvc_stream *stream);
int rift_sensor_uvc_stream_resume(rift_sensor_uvc_stream *stream);

void rift_sensor_uvc_stream_request_stop(rift_sensor_uvc_stream *stream);
void rift_sensor_uvc_stream_retry(rift_sensor_uvc_stream *stream, uint64_t now_ns);
int rift_sensor_uvc_stream_stop(rift_sensor_uvc_stream *stream);

/* This can only be called safely either before the stream is started
 * or from one of the callbacks */
bool rift_sensor_uvc_stream_set_frame(rift_sensor_uvc_stream *stream, ohmd_video_frame *frame);

#endif /* __UVC_H__ */
