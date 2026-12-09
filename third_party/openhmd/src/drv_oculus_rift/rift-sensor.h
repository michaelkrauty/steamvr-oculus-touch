// Copyright 2020, Jan Schmidt <thaytan@noraisin.net>
// SPDX-License-Identifier: BSL-1.0
/*
 * OpenHMD - Free and Open Source API and drivers for immersive technology.
 */

/* Oculus Rift driver - positional tracking interface */
#include "ohmd-video.h"

#include "rift.h"
#include "rift-sensor-device.h"
#include "rift-sensor-pose-helper.h"
#include "rift-tracker.h"

#ifndef __RIFT_SENSOR_H__
#define __RIFT_SENSOR_H__

/* Only metadata directory pins, never USB handles. Shared cleanup also covers
 * discovery failure before a sensor or retained start record takes ownership. */
#ifndef _WIN32
#include <unistd.h>
#endif
static inline void rift_sensor_close_attachment_pin(int fd)
{
#ifndef _WIN32
    if (fd >= 0) close(fd);
#else
    (void)fd;
#endif
}

typedef struct rift_sensor_ctx_s rift_sensor_ctx;
typedef struct rift_sensor_frame_device_state rift_sensor_frame_device_state;
typedef struct rift_sensor_analysis_frame rift_sensor_analysis_frame;

struct rift_sensor_frame_device_state {
	/* Predicted device pose and error bounds from fusion, in camera space */
	posef capture_cam_pose;
	vec3f obj_cam_pos_error;
	vec3f	obj_cam_rot_error;
	float gravity_error_rad; /* Gravity vector uncertainty in radians 0..M_PI */

	bool found_device_pose; /* Set to true when the device was found in this exposure */
	posef final_cam_pose;
	rift_pose_metrics score;
	uint64_t identity_epoch; /* the identity under which this exposure was labelled */
	bool cv1touch_pose_valid; /* final_cam_pose was computed for this frame and matched (cv1touch export) */
};

struct rift_sensor_analysis_frame {
	/* Index of the frame in the frames array */
	uint8_t id;

	/* Video frame data we are analysing */
	ohmd_video_frame *vframe;

	/* Exposure info from the HMD - HMD time,
	 * count and led pattern */
	bool exposure_info_valid;
	rift_tracker_exposure_info exposure_info;

	blobservation* bwobs;
	/* The long worker owns its copy; blobwatch remains exclusively on the fast worker. */
	blobservation long_observation;
	blobservation inspection_raw; /* raw labels before any candidate can relabel them */
	bool inspection_raw_valid;
	bool detached_observation;
	bool quarantined_observation; /* private candidate copy, never shared before identity */
	uint32_t rejected_inspection_mask; /* suppress output without changing live tracking labels */
	uint64_t inspection_epoch; /* raw-frame continuity, retained across a long search */
	uint64_t inspection_tracks[MAX_BLOBS_PER_FRAME]; /* bounded image-motion lineage */

	/* Device poses at capture time */
	rift_sensor_frame_device_state capture_state[RIFT_MAX_TRACKED_DEVICES];
	uint8_t n_devices;

	/* Timestamp of complete frame arriving from USB */
	uint64_t frame_delivered_ts;

	/* Timestamp of fast/image analysis thread processing start */
	uint64_t image_analysis_start_ts;

	uint64_t blob_extract_finish_ts;

	/* Timestamp of fast/image analysis thread processing finish */
	uint64_t image_analysis_finish_ts;

	bool need_long_analysis;

	bool long_analysis_found_new_blobs;

	/* Timestamp of long/image analysis thread processing start */
	uint64_t long_analysis_start_ts;

	/* Timestamp of long/image analysis thread processing end */
	uint64_t long_analysis_finish_ts;
};

static inline int rift_sensor_frame_blob_label(const rift_sensor_analysis_frame *frame, const struct blob *blob)
{
	int device = LED_OBJECT_ID(blob->led_id);
	return device >= 0 && (frame->rejected_inspection_mask & (1u << device)) ? LED_INVALID_ID : blob->led_id;
}

/* Consumes dev on success and failure. pose: the camera -> world pose it starts with when it
 * names this sensor; NULL takes the context's configured pose, if any. */
rift_sensor_ctx * rift_sensor_new(ohmd_context* ohmd_ctx, int id, const char *serial_no,
	rift_sensor_device *dev, rift_tracker_ctx *tracker, const ohmd_cv1touch_sensor_pose *pose);
void rift_sensor_set_images_wanted(rift_sensor_ctx *sensor, bool wanted);
void rift_sensor_request_stop(rift_sensor_ctx *sensor_ctx);
void rift_sensor_retire(rift_sensor_ctx *sensor);
bool rift_sensor_retired(rift_sensor_ctx *sensor);
/* The lifetime the sensor's callbacks carry (ohmd_cv1touch_frame_cb). */
uint64_t rift_sensor_lifetime(rift_sensor_ctx *sensor);
/* Frames that start before start_ns (host clock) neither move a device, place the sensor nor
 * reach the frame callback; their blobs are still tracked. A sensor starts with 0. */
void rift_sensor_accept_frames_from(rift_sensor_ctx *sensor, uint64_t start_ns);
/* The USB device the sensor has open (rift_sensor_device.usb_device). */
const struct libusb_device *rift_sensor_get_usb_device(rift_sensor_ctx *sensor);
void rift_sensor_retry(rift_sensor_ctx *sensor_ctx, uint64_t now_ns);
void rift_sensor_free (rift_sensor_ctx *sensor_ctx);
const char *rift_sensor_serial_no (rift_sensor_ctx *sensor);
void rift_sensor_get_cv1touch_info(rift_sensor_ctx *sensor, ohmd_cv1touch_sensor *out);
void rift_sensor_get_video_info(rift_sensor_ctx *sensor, ohmd_cv1touch_sensor_video *out);
void rift_sensor_get_video_quality(rift_sensor_ctx *sensor, ohmd_cv1touch_sensor_video_quality *out);
void rift_sensor_get_stream_info(rift_sensor_ctx *sensor, ohmd_cv1touch_sensor_stream *out);
void rift_sensor_set_attachment(rift_sensor_ctx *sensor, const ohmd_cv1touch_sensor_attachment *attachment, int pin_fd);
int rift_sensor_take_attachment_pin(rift_sensor_ctx *sensor);
/* True when pose->serial is this sensor: it tracks with that camera -> world pose from its next frame on. */
bool rift_sensor_set_cv1touch_pose(rift_sensor_ctx *sensor, const ohmd_cv1touch_sensor_pose *pose);
/* True when serial is this sensor: from its next frame on it has no pose, and labels blobs by the long search. */
bool rift_sensor_clear_cv1touch_pose(rift_sensor_ctx *sensor, const char *serial, uint64_t timeout_ns, uint32_t inspection_mask);
int rift_sensor_cv1touch_pose_applied(rift_sensor_ctx *sensor, const char *serial);
bool rift_sensor_add_device (rift_sensor_ctx *ctx, rift_tracked_device *device);
void rift_sensor_pause_for_model_swap (rift_sensor_ctx *ctx, int device_id);
void rift_sensor_update_device_model_parked (rift_sensor_ctx *ctx, rift_tracked_device *device);
void rift_sensor_resume_after_model_swap (rift_sensor_ctx *ctx);
bool rift_sensor_start(rift_sensor_ctx *sensor);
/* Video sleep and wake, on the sensor worker outside tracker/sensor locks; the device stays
 * open and calibrated. rift_sensor_stop suspends video from any state: its USB transfers are
 * reaped and its interface leaves the streaming alternate setting. rift_sensor_standby puts
 * streaming video in standby, or suspends it when it cannot, returning false. rift_sensor_wake
 * brings standby video back, or suspends it when it cannot, returning false; rift_sensor_start
 * then restarts it. */
void rift_sensor_stop(rift_sensor_ctx *sensor);
bool rift_sensor_standby(rift_sensor_ctx *sensor);
bool rift_sensor_wake(rift_sensor_ctx *sensor);
/* The ohmd_cv1touch_video_state the last transition reached. Any thread. */
int rift_sensor_video_state(rift_sensor_ctx *sensor);
bool rift_sensor_has_video_viewers(rift_sensor_ctx *sensor);

#endif
