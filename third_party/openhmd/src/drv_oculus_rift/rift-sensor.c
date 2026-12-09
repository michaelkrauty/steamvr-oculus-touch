/*
 * Rift sensor interface. Processing task.
 * Copyright 2014-2015 Philipp Zabel
 * Copyright 2019 Jan Schmidt
 * SPDX-License-Identifier: BSL-1.0
 */

#define _GNU_SOURCE
#define __STDC_FORMAT_MACROS

#include "../log-output.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "../ohmd-assert.h"
#include <inttypes.h>

#include "rift-sensor.h"
#include "rift-sensor-pose-search.h"
#include "rift-cv1touch-poses.h"

#include "rift-sensor-blobwatch.h"

#include "sensor/ar0134.h"
#include "sensor/mt9v034.h"
#include "sensor/esp770u.h"
#include "sensor/esp570.h"
#include "sensor/uvc.h"

#include "rift-debug-draw.h"

#include "ohmd-jpeg.h"

#include "ohmd-pipewire.h"

#define ASSERT_MSG(_v, label, ...) if(!(_v)){ ohmd_log_fprintf(stderr, __VA_ARGS__); goto label; }

/* We need 4 capture buffers:
 * 	1 to be capturing into
 * 	1 captured, in the fast analysis thread
 * 	1 possibly undergoing long analysis
 * 	1 pending long analysis
 */
#define NUM_CAPTURE_BUFFERS 4

#define QUEUE_SIZE (NUM_CAPTURE_BUFFERS+1)

#if HAVE_LIBJPEG
#define JPEG_IDLE_STARTUP_FULL 5u
#define JPEG_IDLE_SAMPLE_STRIDE 50u
#define JPEG_IDLE_SUSPECT_FRAMES 150u
#endif

typedef struct rift_sensor_frame_queue rift_sensor_frame_queue;

struct rift_sensor_frame_queue {
	rift_sensor_analysis_frame *data[QUEUE_SIZE];
	unsigned int head, tail;
};

struct rift_sensor_ctx_s
{
	ohmd_context* ohmd_ctx;
	int id;
	char serial_no[32];

	rift_tracker_ctx *tracker;

	rift_sensor_device *dev;
	ohmd_cv1touch_sensor_attachment attachment;
	int attachment_pin;

	rift_sensor_analysis_frame *frames;
	ohmd_jpeg_decoder *jpeg_decoder;
	/* JPEG images discarded or kept despite warnings since jpeg_window_start, logged at
	 * most every 10 s. Fast analysis thread only. */
	uint32_t jpeg_failed, jpeg_warned;
	uint64_t jpeg_window_start;
	/* Adaptive idle JPEG validation state. Fast analysis thread only. */
	bool jpeg_idle_inited;
	uint32_t jpeg_idle_tier1_streak;
	uint32_t jpeg_idle_full_remaining;

	blobwatch* bw;
	rift_pose_finder pf;

	/* cv1touch counters (atomic) */
	uint32_t cv1touch_frames;
	uint64_t cv1touch_frames_received;
	uint32_t cv1touch_pose_fixes[3];
	bool images_unwanted; /* atomic, defaults to wanted */
	bool image_demand_active; /* atomic snapshot of locked internal image demand */
	bool idle_gap; /* sensor_lock: carry the mark past any rejected or reclaimed frame */
	int video_state; /* atomic ohmd_cv1touch_video_state: set by the sensor worker's transitions */

	ohmd_mutex *sensor_lock;

	/* Protected by sensor_lock */
	rift_tracked_device *devices[RIFT_MAX_TRACKED_DEVICES];
	led_search_model_t *device_led_search[RIFT_MAX_TRACKED_DEVICES];
	uint8_t n_devices;

	/* Queue of frames being returned to the capture thread */
	rift_sensor_frame_queue capture_frame_q;
	int dropped_frames;
	/* queue of frames awaiting fast analysis */
	rift_sensor_frame_queue fast_analysis_q;
	/* cond that's signalled when a frame is put in the fast queue */
	ohmd_cond *fast_analysis_q_cond;

	/* queue of frames awaiting long analysis */
	rift_sensor_frame_queue long_analysis_q;
	/* cond that's signalled when a frame is put in the long queue */
	ohmd_cond *long_analysis_q_cond;

	int shutdown;
	bool retired; /* sensor_lock fences retirement against an in-flight pose commit */
	/* Callback lifetime: unique in the process, set before any thread can read it, never changed. */
	uint64_t lifetime;
	/* cv1touch: frames that start before this neither move a device, place the sensor nor reach
	 * the frame callback. 0 for a sensor opened with the engine; one added to a running engine
	 * stays closed until it is adopted (rift_sensor_accept_frames_from). */
	uint64_t accept_from_ns;

	bool long_analysis_busy;

	/* Atomic requests, observed without sensor_lock inside correspondence search. */
	bool search_cancelled;
	bool search_stopping;
	uint64_t search_deadline;
	/* Only the long worker increments this; clock reads are amortised across its loops. */
	unsigned int search_polls;

	/* cv1touch: a camera pose given (or taken away: pending_clear) at runtime, applied by the
	 * fast analysis thread */
	bool have_pending_pose;
	bool pending_clear;
	bool pending_inspection_extension;
	uint32_t pending_inspection;
	posef pending_pose;
	uint32_t pending_candidate;
	uint64_t candidate_epoch[RIFT_MAX_TRACKED_DEVICES];
	uint64_t candidate_tracks[RIFT_MAX_TRACKED_DEVICES][MAX_BLOBS_PER_FRAME];
	uint32_t pending_label_pose;
	uint32_t pending_label_updates;
	uint32_t pending_label_revoke;
	blobservation label_updates[RIFT_MAX_TRACKED_DEVICES];
	posef label_world_pose[RIFT_MAX_TRACKED_DEVICES];
	posef label_cam_pose[RIFT_MAX_TRACKED_DEVICES];
	ohmd_cond *model_swap_cond;
	bool model_swap_hold;
	bool model_swap_parked;

	/* End protected by sensor_lock */

	ohmd_thread* fast_analysis_thread;
	ohmd_thread* long_analysis_thread;

	/* Pipewire output streams */
	ohmd_pw_video_stream *debug_vid_raw;
	ohmd_pw_video_stream *debug_vid;
	uint8_t *debug_frame;
};

#define INIT_QUEUE(q) \
		(q)->head = (q)->tail = 0;

#define PUSH_QUEUE(q,f) do { \
	unsigned int next = ((q)->tail+1) % QUEUE_SIZE; \
	OHMD_ASSERT(next != (q)->head); /* Check there's room */ \
	OHMD_ASSERT((f) != NULL); \
	(q)->data[(q)->tail] = (f); \
	(q)->tail = next; \
} while(0)

static rift_sensor_analysis_frame *POP_QUEUE(rift_sensor_frame_queue *q) {
	rift_sensor_analysis_frame *f;
	unsigned int next_head = (q->head+1) % QUEUE_SIZE;

	if ((q)->tail == (q)->head) /* Check there's something in the queue */
		return NULL;

	f = q->data[q->head];
	q->head = next_head;

	return f;
}

/* Rewind the queue and un-push the last element */
static rift_sensor_analysis_frame *REWIND_QUEUE(rift_sensor_frame_queue *q) {
	rift_sensor_analysis_frame *f;
	unsigned int prev_tail = (q->tail-1);

	if (prev_tail >= QUEUE_SIZE)
		prev_tail = QUEUE_SIZE-1;

	if (q->tail == q->head) /* Check there's something in the queue */
		return NULL;

	f = q->data[prev_tail];
	q->tail = prev_tail;

	return f;
}

static void end_inspection_identity(rift_sensor_ctx *sensor, int device_id, uint32_t state);
static void update_image_demand_locked(rift_sensor_ctx *sensor);

static void clear_device_sensor_state_locked(rift_sensor_ctx *sensor, int device_id)
{
	uint32_t bit = 1u << device_id;
	if (sensor->bw)
		blobwatch_clear_labels(sensor->bw, device_id);
	end_inspection_identity(sensor, device_id, OHMD_CV1TOUCH_IDENTITY_ENDED);
	sensor->pf.inspection_pose_mask &= ~bit;
	memset(&sensor->pf.inspection_candidate[device_id], 0, sizeof sensor->pf.inspection_candidate[device_id]);
	memset(&sensor->pf.inspection_identity[device_id], 0, sizeof sensor->pf.inspection_identity[device_id]);
	__atomic_store_n(&sensor->pending_candidate, sensor->pending_candidate & ~bit, __ATOMIC_RELAXED);
	__atomic_store_n(&sensor->pending_label_updates, sensor->pending_label_updates & ~bit, __ATOMIC_RELAXED);
	sensor->pending_label_pose &= ~bit;
	__atomic_store_n(&sensor->pending_label_revoke, sensor->pending_label_revoke & ~bit, __ATOMIC_RELAXED);
	update_image_demand_locked(sensor);
}

bool
rift_sensor_add_device(rift_sensor_ctx *sensor, rift_tracked_device *device)
{
	bool ret;

	ohmd_lock_mutex(sensor->sensor_lock);
	/* cv1touch: a sensor a running engine adopts is given every device the tracker has */
	for (int d = 0; d < sensor->n_devices; d++) {
		if (sensor->devices[d] == device) {
			ohmd_unlock_mutex(sensor->sensor_lock);
			return true;
		}
	}
	OHMD_ASSERT(sensor->n_devices < RIFT_MAX_TRACKED_DEVICES);

	ret	= correspondence_search_set_model (sensor->pf.cs, device->id, device->led_search);

	if (ret) {
		sensor->devices[sensor->n_devices] = device;
		sensor->device_led_search[sensor->n_devices] = device->led_search;
		sensor->n_devices++;
	}

	ohmd_unlock_mutex(sensor->sensor_lock);

	return ret;
}

void
rift_sensor_pause_for_model_swap(rift_sensor_ctx *sensor, int device_id)
{
	(void)device_id;
	ohmd_lock_mutex(sensor->sensor_lock);
	if (sensor->fast_analysis_thread == NULL && sensor->long_analysis_thread == NULL) {
		ohmd_unlock_mutex(sensor->sensor_lock);
		return;
	}
	__atomic_store_n(&sensor->search_cancelled, true, __ATOMIC_RELAXED);
	__atomic_store_n(&sensor->model_swap_hold, true, __ATOMIC_RELAXED);
	update_image_demand_locked(sensor);
	if (sensor->fast_analysis_q_cond)
		ohmd_cond_signal(sensor->fast_analysis_q_cond);
	while (!sensor->model_swap_parked && !sensor->shutdown) {
		ohmd_cond_wait(sensor->model_swap_cond, sensor->sensor_lock);
	}
	ohmd_unlock_mutex(sensor->sensor_lock);
}

void
rift_sensor_update_device_model_parked(rift_sensor_ctx *sensor, rift_tracked_device *device)
{
	ohmd_lock_mutex(sensor->sensor_lock);
	for (int d = 0; d < sensor->n_devices; d++) {
		if (sensor->devices[d] == device) {
			if (device->id >= 0 && device->id < RIFT_MAX_TRACKED_DEVICES) {
				correspondence_search_set_model(sensor->pf.cs, device->id, device->led_search);
				clear_device_sensor_state_locked(sensor, device->id);
				sensor->device_led_search[d] = device->led_search;
			}
			break;
		}
	}
	ohmd_unlock_mutex(sensor->sensor_lock);
}

void
rift_sensor_resume_after_model_swap(rift_sensor_ctx *sensor)
{
	ohmd_lock_mutex(sensor->sensor_lock);
	__atomic_store_n(&sensor->model_swap_hold, false, __ATOMIC_RELAXED);
	update_image_demand_locked(sensor);
	sensor->model_swap_parked = false;
	if (!sensor->have_pending_pose && !sensor->pending_clear)
		__atomic_store_n(&sensor->search_cancelled, sensor->retired, __ATOMIC_RELAXED);
	if (sensor->model_swap_cond)
		ohmd_cond_broadcast(sensor->model_swap_cond);
	ohmd_unlock_mutex(sensor->sensor_lock);
}

/* Called with sensor_lock held. */
static bool frame_accepted(const rift_sensor_ctx *sensor, const rift_sensor_analysis_frame *frame)
{
	return frame->vframe->start_ts >= sensor->accept_from_ns;
}

/* Called with sensor_lock held. Releases a frame back to the capture thread */
static void
release_capture_frame(rift_sensor_ctx *sensor, rift_sensor_analysis_frame *frame)
{
	uint64_t now = ohmd_monotonic_get(sensor->ohmd_ctx);

	LOGD("Sensor %d Frame %d analysis done after %u ms. Captured %" PRIu64 " capture %u ms fast: queued %f ms analysis %u ms (%ums blob extraction) long: queued %f ms analysis %u ms",
		 sensor->id, frame->id,
		 (uint32_t) (now - frame->vframe->start_ts) / 1000000,
		 frame->vframe->start_ts,
		 (uint32_t) (frame->frame_delivered_ts - frame->vframe->start_ts) / 1000000,
		 (double) (frame->image_analysis_start_ts - frame->frame_delivered_ts) / 1000000.0,
		 (uint32_t) (frame->image_analysis_finish_ts - frame->image_analysis_start_ts) / 1000000,
		 (uint32_t) (frame->blob_extract_finish_ts - frame->image_analysis_start_ts) / 1000000,
		 (double) (frame->long_analysis_start_ts - frame->image_analysis_finish_ts) / 1000000.0,
		 (uint32_t) (frame->long_analysis_finish_ts - frame->long_analysis_start_ts) / 1000000);

	rift_tracker_frame_release (sensor->tracker, now,
			frame->vframe->start_ts, frame->exposure_info_valid ? &frame->exposure_info : NULL,
			sensor->serial_no);

	__atomic_fetch_add(&sensor->cv1touch_frames, 1, __ATOMIC_RELAXED);
	if (!sensor->retired && frame_accepted(sensor, frame) && frame->bwobs && sensor->ohmd_ctx->cv1touch_frame_cb) {
		ohmd_cv1touch_frame_info info;
		ohmd_cv1touch_blob blobs[MAX_BLOBS_PER_FRAME];
		int n = frame->bwobs->num_blobs;

		memset(&info, 0, sizeof info);
		snprintf(info.serial, sizeof info.serial, "%s", sensor->serial_no);
		info.frame_start_host_ns = frame->vframe->start_ts;
		info.exposure_valid = frame->exposure_info_valid;
		info.exposure_count = frame->exposure_info.count;
		info.exposure_hmd_ts = frame->exposure_info.hmd_ts;
		info.n_devices = frame->n_devices;
		if (info.n_devices > 3)
			info.n_devices = 3;
		if (info.n_devices > sensor->n_devices)
			info.n_devices = sensor->n_devices;
		for (int d = 0; d < (int) info.n_devices; d++) {
			const rift_sensor_frame_device_state *ds = frame->capture_state + d;
			ohmd_cv1touch_frame_device *od = info.devices + d;

			od->device_id = sensor->devices[d]->id;
			od->device_time_ns = frame->exposure_info.devices[d].device_time_ns;
			od->match_flags = ds->score.match_flags;
			od->identity_epoch_lo = (uint32_t)ds->identity_epoch;
			od->identity_epoch_hi = (uint32_t)(ds->identity_epoch >> 32);
			od->matched_blobs = ds->score.matched_blobs;
			od->visible_leds = ds->score.visible_leds;
			if (ds->cv1touch_pose_valid) {
				od->pose_valid = 1;
				od->cam_orient[0] = ds->final_cam_pose.orient.x;
				od->cam_orient[1] = ds->final_cam_pose.orient.y;
				od->cam_orient[2] = ds->final_cam_pose.orient.z;
				od->cam_orient[3] = ds->final_cam_pose.orient.w;
				od->cam_pos[0] = ds->final_cam_pose.pos.x;
				od->cam_pos[1] = ds->final_cam_pose.pos.y;
				od->cam_pos[2] = ds->final_cam_pose.pos.z;
			}
		}
		if (n > MAX_BLOBS_PER_FRAME)
			n = MAX_BLOBS_PER_FRAME;
		for (int i = 0; i < n; i++) {
			const struct blob *b = frame->bwobs->blobs + i;
			blobs[i] = (ohmd_cv1touch_blob) { b->x, b->y, b->width, b->height, b->area, rift_sensor_frame_blob_label(frame, b) };
		}
		if (sensor->ohmd_ctx->cv1touch_image_cb && frame->vframe->data && frame->vframe->format == OHMD_VIDEO_FRAME_FORMAT_GRAY8)
			sensor->ohmd_ctx->cv1touch_image_cb(sensor->ohmd_ctx->cv1touch_image_user, sensor->lifetime, &info, frame->vframe->width,
				frame->vframe->height, frame->vframe->stride, frame->vframe->data);
		sensor->ohmd_ctx->cv1touch_frame_cb(sensor->ohmd_ctx->cv1touch_frame_user, sensor->lifetime, &info, n, blobs);
	}
	if (frame->bwobs) {
		if (!frame->detached_observation)
			blobwatch_release_observation(sensor->bw, frame->bwobs);
		frame->bwobs = NULL;
		frame->detached_observation = false;
	}

	ohmd_video_frame_release(frame->vframe);
	frame->vframe = NULL;

	PUSH_QUEUE(&sensor->capture_frame_q, frame);
}

/* Blob extraction reads a packed, complete GRAY8 image. A short image can still
 * contain old pixels in its reused buffer; padding cannot recover missing pixels. */
static bool valid_raw_frame(const rift_sensor_device *dev, const ohmd_video_frame *frame)
{
	if (frame->format != OHMD_VIDEO_FRAME_FORMAT_GRAY8 || frame->data == NULL ||
			frame->width <= 0 || frame->height <= 0 ||
			frame->width != dev->calib.width || frame->height != dev->calib.height ||
			frame->stride != frame->width || (size_t)frame->height > SIZE_MAX / frame->width)
		return false;
	size_t size = (size_t)frame->width * frame->height;
	return frame->data_size == size && frame->data_block_size >= size;
}

#if HAVE_LIBJPEG
static bool valid_jpeg_layout(const rift_sensor_device *dev, const ohmd_video_frame *frame)
{
	return frame->format == OHMD_VIDEO_FRAME_FORMAT_JPEG && frame->data != NULL &&
			frame->width > 0 && frame->height > 0 &&
			frame->width == dev->calib.width && frame->height == dev->calib.height &&
			frame->stride == frame->width && (size_t)frame->height <= SIZE_MAX / (size_t)frame->width &&
			frame->data_size <= frame->data_block_size;
}
#endif

/* Called by the rift_sensor_device when a frame is captured. Attach
 * it to a rift_sensor_analysis_frame, retrieve the exposure info
 * from the tracker, and push it on the fast analysis queue
 */
static void frame_captured_cb(rift_sensor_device *dev, ohmd_video_frame *vframe, void *cb_data)
{
	rift_sensor_ctx *sensor = cb_data;
	rift_sensor_analysis_frame *frame;
	OHMD_ASSERT(sensor);
	/* The UVC assembler checks raw frames before delivery. Also protect callers
	 * using a different capture backend before taking ownership or queueing work. */
	if (vframe->format != OHMD_VIDEO_FRAME_FORMAT_JPEG && !valid_raw_frame(dev, vframe)) {
		__atomic_fetch_add(&dev->cv1touch_frames_dropped, 1, __ATOMIC_RELAXED);
		if (vframe->cv1touch_after_idle) {
			ohmd_lock_mutex(sensor->sensor_lock);
			sensor->idle_gap = true;
			ohmd_unlock_mutex(sensor->sensor_lock);
		}
		ohmd_video_frame_release(vframe);
		return;
	}
	/* Complete capture progresses before any analysis lock or queue. JPEG is
	 * still encoded here; its usable-image counter advances after validation. */
	__atomic_fetch_add(&sensor->cv1touch_frames_received, 1, __ATOMIC_RELAXED);
	uint64_t now = ohmd_monotonic_get(sensor->ohmd_ctx);

	ohmd_lock_mutex (sensor->sensor_lock);

	frame = POP_QUEUE(&sensor->capture_frame_q);
	/* If there is no queue on the capture frame queue,
	 * then the analysis threads got blocked for too long. Find
	 * and reclaim a frame from the one of the analysis queues */

	/* Take from the fast queue first - it should have woken
	 * up and processed any frame we gave it by now, so if there's
	 * one pending things are quite blocked */
	if (frame == NULL) {
		if ((frame = REWIND_QUEUE(&sensor->fast_analysis_q)) != NULL) {
			sensor->idle_gap |= frame->vframe->cv1touch_after_idle || frame->vframe->cv1touch_idle;
			release_capture_frame(sensor, frame);
			frame = POP_QUEUE(&sensor->capture_frame_q);
		}
	}

	/* Otherwise try and claim a pending frame from the long
	 * analysis queue */
	if (frame == NULL) {
		if ((frame = REWIND_QUEUE(&sensor->long_analysis_q)) != NULL) {
			release_capture_frame(sensor, frame);
			frame = POP_QUEUE(&sensor->capture_frame_q);
		}
	}

	if (frame == NULL)
		goto no_frame;

	frame->frame_delivered_ts = now;
	frame->vframe = vframe;
	frame->bwobs = NULL;
	if (vframe->cv1touch_idle) {
		sensor->idle_gap = true;
		vframe->cv1touch_after_idle = false;
		frame->exposure_info_valid = false;
	} else {
		vframe->cv1touch_after_idle |= sensor->idle_gap;
		sensor->idle_gap = false;
		frame->exposure_info_valid = rift_tracker_frame_captured (sensor->tracker, now,
			vframe->start_ts, &frame->exposure_info, sensor->serial_no);
	}

	PUSH_QUEUE(&sensor->fast_analysis_q, frame);
	ohmd_cond_signal(sensor->fast_analysis_q_cond);
	ohmd_unlock_mutex(sensor->sensor_lock);
	return;

no_frame:
	sensor->idle_gap |= vframe->cv1touch_after_idle || vframe->cv1touch_idle;
	ohmd_video_frame_release(vframe);
	ohmd_unlock_mutex(sensor->sensor_lock);
}

/* accepted: the frame starts at or after the sensor's accept_from_ns. Earlier frames' blobs are
 * still tracked, so their LED patterns are known by then, but no pose is searched for in them. */
static void analyse_frame_fast(rift_sensor_ctx *sensor, rift_sensor_analysis_frame *frame, bool accepted)
{
	uint64_t now = ohmd_monotonic_get(sensor->ohmd_ctx);
	ohmd_video_frame *vframe = frame->vframe;
	int width = vframe->width;
	int height = vframe->height;

	LOGD("Sensor %d Frame %d - starting fast analysis", sensor->id, frame->id);

	frame->image_analysis_start_ts = now;

	blobwatch_process(sensor->bw, vframe->data, width, height,
		frame->exposure_info.led_pattern_phase, NULL, 0, &frame->bwobs);

	frame->blob_extract_finish_ts = ohmd_monotonic_get(sensor->ohmd_ctx);

	if (accepted && frame->bwobs) {
		rift_pose_finder_process_blobs_fast(&sensor->pf, frame, sensor->devices,
			rift_tracker_get_search_skip(sensor->tracker));
#if 0
		ohmd_log_printf("Sensor %d phase %d Blobs: %d\n", sensor->id, led_pattern_phase, sensor->bwobs->num_blobs);

		for (int index = 0; index < sensor->bwobs->num_blobs; index++)
		{
			ohmd_log_printf("Sensor %d Blob[%d]: %d,%d %dx%d id %d pattern %x age %u\n", sensor->id,
				index,
				sensor->bwobs->blobs[index].x,
				sensor->bwobs->blobs[index].y,
				sensor->bwobs->blobs[index].width,
				sensor->bwobs->blobs[index].height,
				sensor->bwobs->blobs[index].led_id,
				sensor->bwobs->blobs[index].pattern,
				sensor->bwobs->blobs[index].pattern_age);
		}
#endif
	}

	frame->image_analysis_finish_ts = ohmd_monotonic_get(sensor->ohmd_ctx);

	if (ohmd_pw_video_stream_connected(sensor->debug_vid_raw))
		ohmd_pw_video_stream_push (sensor->debug_vid_raw, vframe->start_ts, vframe->data);

	if (ohmd_pw_video_stream_connected(sensor->debug_vid)) {
		rift_debug_draw_frame (sensor->debug_frame, frame->bwobs, sensor->pf.cs, frame,
			frame->n_devices, sensor->devices, &sensor->dev->calib, &sensor->pf.camera_pose);
		ohmd_pw_video_stream_push (sensor->debug_vid, vframe->start_ts, sensor->debug_frame);
	}
}

/* Called with sensor_lock held, before long search can outlive the consumer's pose history. */
static void hold_inspection_frame(rift_sensor_ctx *sensor, rift_sensor_analysis_frame *frame)
{
	if (!sensor->pf.inspection_mask || !sensor->ohmd_ctx->cv1touch_search_cb)
		return;
	ohmd_cv1touch_frame_info info = {0};
	snprintf(info.serial, sizeof info.serial, "%s", sensor->serial_no);
	info.frame_start_host_ns = frame->vframe->start_ts;
	info.exposure_valid = frame->exposure_info_valid;
	info.exposure_hmd_ts = frame->exposure_info.hmd_ts;
	info.exposure_count = frame->exposure_info.count;
	uint64_t deadline = __atomic_load_n(&sensor->search_deadline, __ATOMIC_RELAXED);
	uint64_t now = ohmd_monotonic_get(sensor->ohmd_ctx);
	uint64_t remaining = deadline > now ? ohmd_monotonic_conv(deadline - now,
		ohmd_monotonic_per_sec(sensor->ohmd_ctx), 1000000000) : 0;
	sensor->ohmd_ctx->cv1touch_search_cb(sensor->ohmd_ctx->cv1touch_search_user, sensor->lifetime, &info, remaining);
}

static unsigned int fast_analysis_thread(void *arg);
static bool search_deadline_expired(rift_sensor_ctx *sensor)
{
	uint64_t deadline = __atomic_load_n(&sensor->search_deadline, __ATOMIC_RELAXED);
	return deadline && ohmd_monotonic_get(sensor->ohmd_ctx) >= deadline;
}

static bool sensor_search_should_stop(void *data)
{
	rift_sensor_ctx *sensor = data;
	if (__atomic_load_n(&sensor->search_stopping, __ATOMIC_RELAXED) ||
	    __atomic_load_n(&sensor->search_cancelled, __ATOMIC_RELAXED))
		return true;
	/* A cancellation is checked every loop; the deadline every 64 loops. */
	if ((sensor->search_polls++ & 63) == 0 && search_deadline_expired(sensor)) {
		__atomic_store_n(&sensor->search_cancelled, true, __ATOMIC_RELAXED);
		return true;
	}
	return false;
}

/* sensor_lock serializes lifecycle notices with labels and their epoch tags. A consumer may
 * discard a camera frame, but must retain a retrospective invalidation until it judges the
 * inspection. Ordinary loss only ends future use of that correspondence. */
static void report_inspection_identity(rift_sensor_ctx *sensor, int device_id, uint32_t state)
{
	uint64_t epoch = sensor->pf.inspection_identity[device_id].evidence_epoch;
	if (!epoch || !sensor->ohmd_ctx || !sensor->ohmd_ctx->cv1touch_identity_cb)
		return;
	ohmd_cv1touch_inspection_identity event = {0};
	snprintf(event.serial, sizeof event.serial, "%s", sensor->serial_no);
	event.epoch = epoch;
	event.device_id = device_id;
	event.state = state;
	uint64_t now = ohmd_monotonic_conv(ohmd_monotonic_get(sensor->ohmd_ctx),
	    ohmd_monotonic_per_sec(sensor->ohmd_ctx), 1000000000);
	sensor->ohmd_ctx->cv1touch_identity_cb(sensor->ohmd_ctx->cv1touch_identity_user, sensor->lifetime,
	    sensor->retired, &event, now);
}

static void end_inspection_identity(rift_sensor_ctx *sensor, int device_id, uint32_t state)
{
	report_inspection_identity(sensor, device_id, state);
	sensor->pf.inspection_identity[device_id].evidence_epoch = 0;
}

/* Called by the fast worker between frames, with sensor_lock held. The long worker only
 * queues copies; it never changes blobwatch or the fast worker's private camera priors. */
static void apply_pending_labels(rift_sensor_ctx *sensor)
{
	uint32_t revoke = sensor->pending_label_revoke;
	if (sensor->have_pending_pose || (!sensor->pending_inspection_extension &&
	    (sensor->pending_clear || __atomic_load_n(&sensor->search_cancelled, __ATOMIC_RELAXED)))) {
		revoke |= sensor->pf.inspection_mask | sensor->pending_inspection;
		for (int id = 0; id < RIFT_MAX_TRACKED_DEVICES; id++) {
			if (revoke & (1u << id))
				end_inspection_identity(sensor, id, OHMD_CV1TOUCH_IDENTITY_ENDED);
		}
		__atomic_store_n(&sensor->pending_candidate, 0, __ATOMIC_RELAXED);
		__atomic_store_n(&sensor->pending_label_updates, 0, __ATOMIC_RELAXED);
		sensor->pending_label_pose = 0;
	}
	for (int id = 0; id < RIFT_MAX_TRACKED_DEVICES; id++) {
		if ((sensor->pending_label_updates & sensor->pf.inspection_mask & (1u << id)) &&
		    (sensor->candidate_epoch[id] != sensor->pf.inspection_epoch ||
		     !rift_pose_finder_filter_inspection_labels(&sensor->pf, id, &sensor->label_updates[id],
		         sensor->candidate_tracks[id]))) {
			/* A jump after capture cannot inherit the cold result's labels or prior. */
			end_inspection_identity(sensor, id, OHMD_CV1TOUCH_IDENTITY_ENDED);
			revoke |= 1u << id;
			__atomic_store_n(&sensor->pending_label_updates,
				sensor->pending_label_updates & ~(1u << id), __ATOMIC_RELAXED);
			sensor->pending_label_pose &= ~(1u << id);
			sensor->pf.inspection_identity[id].first_ns = 0;
			sensor->pf.inspection_identity[id].validated = false;
			sensor->pf.inspection_identity[id].agreeing = 0;
			sensor->pf.inspection_identity[id].contradicting = 0;
		}
		if (revoke & (1u << id)) {
			blobwatch_clear_labels(sensor->bw, id);
			sensor->pf.inspection_pose_mask &= ~(1u << id);
			sensor->pf.inspection_candidate[id].active = false;
		}
		if (sensor->pending_candidate & (1u << id))
			rift_pose_finder_set_inspection_candidate(&sensor->pf, id, &sensor->label_updates[id],
				sensor->candidate_epoch[id], sensor->candidate_tracks[id], &sensor->label_world_pose[id], &sensor->label_cam_pose[id]);
		if (sensor->pending_label_updates & (1u << id)) {
			blobwatch_update_labels(sensor->bw, &sensor->label_updates[id], id);
			if (sensor->pending_label_pose & (1u << id))
				rift_pose_finder_set_inspection_pose(&sensor->pf, id,
					&sensor->label_world_pose[id], &sensor->label_cam_pose[id]);
		}
	}
	__atomic_store_n(&sensor->pending_candidate, 0, __ATOMIC_RELAXED);
	__atomic_store_n(&sensor->pending_label_revoke, 0, __ATOMIC_RELAXED);
	__atomic_store_n(&sensor->pending_label_updates, 0, __ATOMIC_RELAXED);
	sensor->pending_label_pose = 0;
	update_image_demand_locked(sensor);
}

/* Only the fast worker changes the pose finder, between its own frames and long searches. */
static void apply_pending_pose(rift_sensor_ctx *sensor)
{
	if (sensor->shutdown)
		return;
	if (sensor->model_swap_hold && !sensor->long_analysis_busy) {
		rift_sensor_analysis_frame *queued;
		while ((queued = POP_QUEUE(&sensor->long_analysis_q)) != NULL)
			release_capture_frame(sensor, queued);
		sensor->model_swap_parked = true;
		if (sensor->model_swap_cond)
			ohmd_cond_broadcast(sensor->model_swap_cond);
		while (sensor->model_swap_hold && !sensor->shutdown) {
			ohmd_cond_wait(sensor->model_swap_cond, sensor->sensor_lock);
		}
		sensor->model_swap_parked = false;
		if (sensor->shutdown)
			return;
	}
	if (__atomic_load_n(&sensor->search_stopping, __ATOMIC_RELAXED))
		return;
	apply_pending_labels(sensor);
	if (sensor->long_analysis_busy || (!sensor->have_pending_pose && !sensor->pending_clear))
		return;
	/* A cancelled queued frame must not start after the restoration acknowledgement. */
	rift_sensor_analysis_frame *queued;
	while ((queued = POP_QUEUE(&sensor->long_analysis_q)) != NULL)
		release_capture_frame(sensor, queued);
	/* Placement extends this inspection. The already identified tracks remain subject to
	 * the same continuity checks; newly requested hands must identify themselves. */
	uint32_t keep = sensor->pending_inspection_extension ? sensor->pf.inspection_mask : 0;
	__atomic_store_n(&sensor->pf.inspection_mask, sensor->pending_inspection, __ATOMIC_RELAXED);
	sensor->pf.inspection_pose_mask &= keep;
	for (int id = 0; id < RIFT_MAX_TRACKED_DEVICES; id++) {
		if (!(keep & (1u << id))) {
			end_inspection_identity(sensor, id, OHMD_CV1TOUCH_IDENTITY_ENDED);
			memset(&sensor->pf.inspection_candidate[id], 0, sizeof sensor->pf.inspection_candidate[id]);
			memset(&sensor->pf.inspection_identity[id], 0, sizeof sensor->pf.inspection_identity[id]);
		}
	}
	if (sensor->pending_clear && !sensor->pending_inspection) {
		sensor->pf.have_camera_pose = false;
		LOGI("Sensor %d (%s) has no pose for now: it labels blobs only", sensor->id, sensor->serial_no);
	} else if (sensor->have_pending_pose) {
		rift_pose_finder_set_camera_pose(&sensor->pf, &sensor->pending_pose);
		LOGI("Sensor %d (%s) uses a new pose", sensor->id, sensor->serial_no);
	}
	__atomic_store_n(&sensor->have_pending_pose, false, __ATOMIC_RELAXED);
	__atomic_store_n(&sensor->pending_clear, false, __ATOMIC_RELAXED);
	sensor->pending_inspection_extension = false;
	update_image_demand_locked(sensor);
	/* A retired sensor still acknowledges the pose, but starts no new search. */
	__atomic_store_n(&sensor->search_cancelled, sensor->retired, __ATOMIC_RELAXED);
}

/* A pose command can wake the fast worker even if this camera supplies no new frames. */
static rift_sensor_analysis_frame *next_fast_frame(rift_sensor_ctx *sensor)
{
	apply_pending_pose(sensor);
	return POP_QUEUE(&sensor->fast_analysis_q);
}

static bool pending_image_work(const rift_sensor_ctx *sensor)
{
	return sensor->have_pending_pose || sensor->pending_clear || sensor->pending_candidate ||
		sensor->pending_label_updates || sensor->pending_label_revoke ||
		sensor->model_swap_hold;
}

/* An inspection past its deadline searches no more: it keeps its devices out of fusion
 * without wanting images. */
static bool inspection_wants_images(rift_sensor_ctx *sensor)
{
	return __atomic_load_n(&sensor->pf.inspection_mask, __ATOMIC_RELAXED) &&
		!search_deadline_expired(sensor);
}

static void update_image_demand_locked(rift_sensor_ctx *sensor)
{
	bool active = pending_image_work(sensor) || inspection_wants_images(sensor) ||
		sensor->long_analysis_busy;
	__atomic_store_n(&sensor->image_demand_active, active, __ATOMIC_RELEASE);
}

static bool sensor_images_wanted(void *data)
{
	rift_sensor_ctx *sensor = data;
	if (!__atomic_load_n(&sensor->images_unwanted, __ATOMIC_RELAXED))
		return true;
	/* A connected sensor viewer shows every image. */
	if (ohmd_pw_video_stream_connected(sensor->debug_vid_raw) ||
		ohmd_pw_video_stream_connected(sensor->debug_vid))
		return true;

	/* Lock-free fast path: writers update image_demand_active under sensor_lock
	 * across every multi-field handoff so concurrent transitions never expose a
	 * transient all-zero gap, while individual atomic loads also observe fields
	 * mutated directly by unit tests. */
	if (__atomic_load_n(&sensor->image_demand_active, __ATOMIC_ACQUIRE))
		return true;
	if (__atomic_load_n(&sensor->have_pending_pose, __ATOMIC_RELAXED) ||
		__atomic_load_n(&sensor->pending_clear, __ATOMIC_RELAXED) ||
		__atomic_load_n(&sensor->pending_candidate, __ATOMIC_RELAXED) ||
		__atomic_load_n(&sensor->pending_label_updates, __ATOMIC_RELAXED) ||
		__atomic_load_n(&sensor->pending_label_revoke, __ATOMIC_RELAXED) ||
		__atomic_load_n(&sensor->model_swap_hold, __ATOMIC_RELAXED) ||
		inspection_wants_images(sensor) ||
		__atomic_load_n(&sensor->long_analysis_busy, __ATOMIC_RELAXED))
		return true;
	uint64_t accept_from_ns = __atomic_load_n(&sensor->accept_from_ns, __ATOMIC_RELAXED);
	return accept_from_ns != 0 && accept_from_ns > ohmd_monotonic_get(sensor->ohmd_ctx);
}

void rift_sensor_set_images_wanted(rift_sensor_ctx *sensor, bool wanted)
{
	__atomic_store_n(&sensor->images_unwanted, !wanted, __ATOMIC_RELAXED);
}

static void long_analysis_finished(rift_sensor_ctx *sensor)
{
	__atomic_store_n(&sensor->long_analysis_busy, false, __ATOMIC_RELAXED);
	update_image_demand_locked(sensor);
	if (pending_image_work(sensor) && sensor->fast_analysis_q_cond)
		ohmd_cond_signal(sensor->fast_analysis_q_cond);
}

static unsigned int long_analysis_thread(void *arg);
static bool handle_found_pose (rift_sensor_ctx *sensor_ctx,
	rift_tracked_device *dev, rift_sensor_analysis_frame *frame,
	posef *obj_world_pose, rift_pose_metrics *score);

rift_sensor_ctx *
rift_sensor_new(ohmd_context* ohmd_ctx, int id, const char *serial_no,
	rift_sensor_device *dev, rift_tracker_ctx *tracker, const ohmd_cv1touch_sensor_pose *pose)
{
	rift_sensor_ctx *sensor_ctx = NULL;
	char stream_id[64];
	int i;

	sensor_ctx = ohmd_alloc(ohmd_ctx, sizeof (rift_sensor_ctx));
	if (!sensor_ctx) { rift_sensor_device_free(dev); return NULL; }
	sensor_ctx->attachment_pin = -1;

	sensor_ctx->ohmd_ctx = ohmd_ctx;
	sensor_ctx->dev = dev;
	/* libopenhmd is loaded once per process, so no two objects ever share a lifetime */
	static uint64_t next_lifetime;
	sensor_ctx->lifetime = __atomic_add_fetch(&next_lifetime, 1, __ATOMIC_SEQ_CST);
	dev->cv1touch_wanted = sensor_images_wanted;
	dev->cv1touch_wanted_data = sensor_ctx;
	dev->cv1touch_frames_received = &sensor_ctx->cv1touch_frames_received;

	sensor_ctx->pf.sensor_id = sensor_ctx->id = id;
	strcpy ((char *) sensor_ctx->serial_no, (char *) serial_no);
	sensor_ctx->tracker = tracker;

	sensor_ctx->long_analysis_busy = false;
#if HAVE_LIBJPEG
	sensor_ctx->jpeg_idle_inited = true;
	sensor_ctx->jpeg_idle_full_remaining = JPEG_IDLE_STARTUP_FULL;
#endif

	sensor_ctx->sensor_lock = ohmd_create_mutex(ohmd_ctx);
	if (!sensor_ctx->sensor_lock) goto fail;

	/* Initialise frame queues */
	INIT_QUEUE(&sensor_ctx->capture_frame_q);
	INIT_QUEUE(&sensor_ctx->fast_analysis_q);
	INIT_QUEUE(&sensor_ctx->long_analysis_q);

	/* Conds we use to wake queue waiters */
	sensor_ctx->fast_analysis_q_cond = ohmd_create_cond(ohmd_ctx);
	sensor_ctx->long_analysis_q_cond = ohmd_create_cond(ohmd_ctx);
	sensor_ctx->model_swap_cond = ohmd_create_cond(ohmd_ctx);
	if (!sensor_ctx->fast_analysis_q_cond || !sensor_ctx->long_analysis_q_cond || !sensor_ctx->model_swap_cond) goto fail;

	/* Allocate capture frame buffers */
	sensor_ctx->frames = ohmd_alloc(ohmd_ctx, NUM_CAPTURE_BUFFERS * sizeof (rift_sensor_analysis_frame));
	if (!sensor_ctx->frames) goto fail;
	for (i = 0; i < NUM_CAPTURE_BUFFERS; i++) {
			rift_sensor_analysis_frame *frame = sensor_ctx->frames + i;
			frame->id = i;
			/* Send all frames to the capture queue to start */
			PUSH_QUEUE(&sensor_ctx->capture_frame_q, frame);
	}
	sensor_ctx->dropped_frames = 0;

	snprintf(stream_id,64,"openhmd-rift-sensor-%s", sensor_ctx->serial_no);
	stream_id[63] = 0;

	rift_sensor_camera_params *calib = &sensor_ctx->dev->calib;

	sensor_ctx->bw = blobwatch_new(calib->is_cv1 ? BLOB_THRESHOLD_CV1 : BLOB_THRESHOLD_DK2);
	if (!sensor_ctx->bw) goto fail;

	rift_pose_finder_init(&sensor_ctx->pf, calib, (rift_pose_finder_cb) handle_found_pose, sensor_ctx);
	if (!sensor_ctx->pf.cs) goto fail;
	sensor_ctx->pf.cs->should_stop = sensor_search_should_stop;
	sensor_ctx->pf.cs->stop_data = sensor_ctx;

	/* cv1touch: a calibrated sensor starts with its fixed pose; with fixed_poses_only, the others
	 * never place themselves and only observe (calibration capture). A sensor a running engine
	 * adds is given its current pose, which may have moved since the engine opened. */
	{
		posef fixed;
		sensor_ctx->pf.cv1touch_allow_placement = !ohmd_ctx->cv1touch_config.fixed_poses_only;
		if (pose ? cv1touch_fixed_pose_lookup_list(pose, 1, sensor_ctx->serial_no, &fixed) :
		    cv1touch_fixed_pose_lookup_list(ohmd_ctx->cv1touch_sensors.configured ? ohmd_ctx->cv1touch_sensors.poses : ohmd_ctx->cv1touch_config.fixed_poses,
                ohmd_ctx->cv1touch_sensors.configured ? ohmd_ctx->cv1touch_sensors.pose_count : 8, sensor_ctx->serial_no, &fixed)) {
			rift_pose_finder_set_camera_pose(&sensor_ctx->pf, &fixed);
			LOGI("Sensor %d (%s) uses its calibrated pose", sensor_ctx->id, sensor_ctx->serial_no);
		}
	}

	/* Raw debug video stream */
	sensor_ctx->debug_vid_raw = ohmd_pw_video_stream_new (stream_id, "Rift Sensor", OHMD_PW_VIDEO_FORMAT_GRAY8,
			calib->width, calib->height, 625, 12);

	/* Annotated debug video stream */
	sensor_ctx->debug_vid = ohmd_pw_video_stream_new (stream_id, "Rift Tracking", OHMD_PW_VIDEO_FORMAT_RGB,
			calib->width * 2, calib->height, 625, 12);

	if (sensor_ctx->debug_vid) {
		/* Allocate an RGB debug frame, twice the width of the input */
		sensor_ctx->debug_frame = ohmd_alloc(ohmd_ctx, 2 * 3 * calib->width * calib->height);
		if (!sensor_ctx->debug_frame) goto fail;
	}

	/* Start analysis threads */
	sensor_ctx->shutdown = false;
	sensor_ctx->fast_analysis_thread = ohmd_create_thread (ohmd_ctx, fast_analysis_thread, sensor_ctx);
	sensor_ctx->long_analysis_thread = ohmd_create_thread (ohmd_ctx, long_analysis_thread, sensor_ctx);
	if (!sensor_ctx->fast_analysis_thread || !sensor_ctx->long_analysis_thread) goto fail;


	LOGV("Sensor %d ready\n", id);

	return sensor_ctx;
fail:
	rift_sensor_free(sensor_ctx);
	return NULL;
}

bool
rift_sensor_start(rift_sensor_ctx *sensor)
{
	bool ok = rift_sensor_device_start_video (sensor->dev, NUM_CAPTURE_BUFFERS + 1, frame_captured_cb, sensor);
	if (ok)
		__atomic_store_n(&sensor->video_state, OHMD_CV1TOUCH_VIDEO_ACTIVE, __ATOMIC_RELEASE);
	return ok;
}

void rift_sensor_request_stop(rift_sensor_ctx *sensor)
{
	__atomic_store_n(&sensor->search_stopping, true, __ATOMIC_RELAXED);
	rift_sensor_device_request_stop(sensor->dev);
}

/* Preserve a post-idle discontinuity across sleep so the first frame after it resets blobwatch
 * history instead of linking observations from before and after. */
static void enter_video_state(rift_sensor_ctx *sensor, int state)
{
	__atomic_store_n(&sensor->video_state, state, __ATOMIC_RELEASE);
	if (sensor->sensor_lock) {
		ohmd_lock_mutex(sensor->sensor_lock);
		sensor->idle_gap = true;
		ohmd_unlock_mutex(sensor->sensor_lock);
	} else {
		sensor->idle_gap = true;
	}
}

void rift_sensor_stop(rift_sensor_ctx *sensor)
{
	rift_sensor_device_stop_video(sensor->dev);
	enter_video_state(sensor, OHMD_CV1TOUCH_VIDEO_SUSPENDED);
}

bool rift_sensor_standby(rift_sensor_ctx *sensor)
{
	if (rift_sensor_device_standby(sensor->dev, true)) {
		enter_video_state(sensor, OHMD_CV1TOUCH_VIDEO_STANDBY);
		return true;
	}
	LOGW("Sensor %s could not enter standby; suspending its video instead", sensor->serial_no);
	rift_sensor_stop(sensor);
	return false;
}

bool rift_sensor_wake(rift_sensor_ctx *sensor)
{
	if (rift_sensor_device_standby(sensor->dev, false)) {
		__atomic_store_n(&sensor->video_state, OHMD_CV1TOUCH_VIDEO_ACTIVE, __ATOMIC_RELEASE);
		return true;
	}
	LOGW("Sensor %s could not wake from standby; restarting its video", sensor->serial_no);
	rift_sensor_stop(sensor);
	return false;
}

int rift_sensor_video_state(rift_sensor_ctx *sensor)
{
	return __atomic_load_n(&sensor->video_state, __ATOMIC_ACQUIRE);
}

bool rift_sensor_has_video_viewers(rift_sensor_ctx *sensor)
{
	(void)sensor;
	return ohmd_pw_video_stream_connected(sensor->debug_vid_raw) ||
		ohmd_pw_video_stream_connected(sensor->debug_vid);
}

void rift_sensor_retry(rift_sensor_ctx *sensor, uint64_t now_ns)
{
	rift_sensor_device_retry(sensor->dev, now_ns);
}

void
rift_sensor_free (rift_sensor_ctx *sensor_ctx)
{
	if (sensor_ctx == NULL)
		return;

	__atomic_store_n(&sensor_ctx->search_stopping, true, __ATOMIC_RELAXED);
	/* cv1touch: frames still in flight neither move a device nor reach the frame callback */
	if (sensor_ctx->sensor_lock) {
		ohmd_lock_mutex(sensor_ctx->sensor_lock);
		sensor_ctx->retired = true;
		ohmd_unlock_mutex(sensor_ctx->sensor_lock);
	}

	if (sensor_ctx->dev)
		rift_sensor_device_stop_video(sensor_ctx->dev);

	/* Shut down analysis threads */
    if (sensor_ctx->sensor_lock) {
        ohmd_lock_mutex(sensor_ctx->sensor_lock);
        sensor_ctx->shutdown = true;
        if (sensor_ctx->fast_analysis_q_cond) ohmd_cond_broadcast(sensor_ctx->fast_analysis_q_cond);
        if (sensor_ctx->long_analysis_q_cond) ohmd_cond_broadcast(sensor_ctx->long_analysis_q_cond);
        if (sensor_ctx->model_swap_cond) ohmd_cond_broadcast(sensor_ctx->model_swap_cond);
        ohmd_unlock_mutex(sensor_ctx->sensor_lock);
    }

	if (sensor_ctx->fast_analysis_thread)
		ohmd_destroy_thread(sensor_ctx->fast_analysis_thread);

	if (sensor_ctx->long_analysis_thread)
		ohmd_destroy_thread(sensor_ctx->long_analysis_thread);

	/* cv1touch: each frame left queued for analysis holds a delay slot of every device it was
	 * captured for. A sensor freed while the engine runs gives them back, or replugging it again
	 * and again would leave the devices without free slots. */
	if (sensor_ctx->sensor_lock) {
		rift_sensor_analysis_frame *frame;
		ohmd_lock_mutex(sensor_ctx->sensor_lock);
		while ((frame = POP_QUEUE(&sensor_ctx->fast_analysis_q)) != NULL)
			release_capture_frame(sensor_ctx, frame);
		while ((frame = POP_QUEUE(&sensor_ctx->long_analysis_q)) != NULL)
			release_capture_frame(sensor_ctx, frame);
		ohmd_unlock_mutex(sensor_ctx->sensor_lock);
	}

	if (sensor_ctx->sensor_lock)
		ohmd_destroy_mutex(sensor_ctx->sensor_lock);

	if (sensor_ctx->fast_analysis_q_cond)
		ohmd_destroy_cond(sensor_ctx->fast_analysis_q_cond);
	if (sensor_ctx->long_analysis_q_cond)
		ohmd_destroy_cond(sensor_ctx->long_analysis_q_cond);
	if (sensor_ctx->model_swap_cond)
		ohmd_destroy_cond(sensor_ctx->model_swap_cond);

#if HAVE_LIBJPEG
	if (sensor_ctx->jpeg_decoder)
		ohmd_jpeg_decoder_free(sensor_ctx->jpeg_decoder);
#endif

	if (sensor_ctx->bw)
		blobwatch_free (sensor_ctx->bw);
	if (sensor_ctx->debug_vid_raw != NULL)
		ohmd_pw_video_stream_free (sensor_ctx->debug_vid_raw);
	if (sensor_ctx->debug_vid != NULL)
		ohmd_pw_video_stream_free (sensor_ctx->debug_vid);
	if (sensor_ctx->debug_frame != NULL)
		free (sensor_ctx->debug_frame);

	if (sensor_ctx->dev)
		rift_sensor_device_free(sensor_ctx->dev);

	/* Both analysis threads have joined, so no placement can race this release. */
	rift_pose_finder_clear (&sensor_ctx->pf);

	rift_sensor_close_attachment_pin(sensor_ctx->attachment_pin);
	free(sensor_ctx->frames);
	free (sensor_ctx);
}

static rift_sensor_analysis_frame *
get_latest_long_analysis_frame(rift_sensor_ctx *ctx) {
	/* Always drain all pending frames and only analyse the newest */
	rift_sensor_analysis_frame *frame = POP_QUEUE(&ctx->long_analysis_q);

	do {
		rift_sensor_analysis_frame *another_frame = POP_QUEUE(&ctx->long_analysis_q);
		if (another_frame == NULL) {
			break;
		}

		release_capture_frame(ctx, frame);
		frame = another_frame;
	} while (true);

	return frame;
}

static unsigned int long_analysis_thread(void *arg)
{
	rift_sensor_ctx *ctx = arg;
	char name[16];
	snprintf(name, sizeof name, "cv1t-long%d", ctx->id);
	ohmd_set_thread_name(name); /* cv1touch: findable in profiles */

	ohmd_lock_mutex (ctx->sensor_lock);

	rift_sensor_analysis_frame *frame = get_latest_long_analysis_frame(ctx);
	while (!ctx->shutdown) {
			if (frame != NULL) {
				__atomic_store_n(&ctx->long_analysis_busy, true, __ATOMIC_RELAXED);
				update_image_demand_locked(ctx);
				ohmd_unlock_mutex (ctx->sensor_lock);

				frame->long_analysis_start_ts = ohmd_monotonic_get(ctx->ohmd_ctx);
				rift_pose_finder_process_blobs_long(&ctx->pf, frame, ctx->devices,
					rift_tracker_get_search_skip(ctx->tracker));
				frame->long_analysis_finish_ts = ohmd_monotonic_get(ctx->ohmd_ctx);

				ohmd_lock_mutex (ctx->sensor_lock);
				long_analysis_finished(ctx);

				/* Done with this frame - send it back to the capture thread */
				release_capture_frame(ctx, frame);
				frame = NULL;
			}
			while (!ctx->shutdown && frame == NULL) {
				/* Try and fetch another frame, otherwise sleep */
				if ((frame = get_latest_long_analysis_frame(ctx)) != NULL)
					break;
				ohmd_cond_wait(ctx->long_analysis_q_cond, ctx->sensor_lock);
			}
	}
	/* cv1touch: a frame taken as shutdown began goes back with the queued ones */
	if (frame != NULL)
		release_capture_frame(ctx, frame);
	ohmd_unlock_mutex (ctx->sensor_lock);

	return 0;
}

#if HAVE_LIBJPEG
#define JPEG_REPORT_NS 10000000000ULL

/* Times come from the captured images, so this reads no clock. */
static void note_jpeg_decode(rift_sensor_ctx *sensor, uint64_t ts, bool decoded)
{
	if (!decoded || ohmd_jpeg_decoder_warnings(sensor->jpeg_decoder) > 0) {
		if (sensor->jpeg_failed + sensor->jpeg_warned == 0)
			sensor->jpeg_window_start = ts;
		if (decoded)
			sensor->jpeg_warned++;
		else
			sensor->jpeg_failed++;
	}
	if (sensor->jpeg_failed + sensor->jpeg_warned == 0 || ts < sensor->jpeg_window_start + JPEG_REPORT_NS)
		return;

	unsigned secs = (unsigned)((ts - sensor->jpeg_window_start + 500000000) / 1000000000);
	const char *message = ohmd_jpeg_decoder_message(sensor->jpeg_decoder);
	if (sensor->jpeg_failed != 0) {
		char kept[64] = "";
		if (sensor->jpeg_warned != 0)
			snprintf(kept, sizeof kept, ", and kept %u despite decoder warnings", sensor->jpeg_warned);
		LOGW("Sensor %d video: discarded %u damaged image%s in the last %u s (%u could not be decoded)%s; latest decoder message: %s",
				sensor->id, sensor->jpeg_failed, sensor->jpeg_failed == 1 ? "" : "s", secs, sensor->jpeg_failed, kept, message);
	} else {
		LOGW("Sensor %d video: kept %u image%s despite decoder warnings in the last %u s; latest decoder message: %s",
				sensor->id, sensor->jpeg_warned, sensor->jpeg_warned == 1 ? "" : "s", secs, message);
	}
	sensor->jpeg_failed = sensor->jpeg_warned = 0;
}

bool decode_frame(rift_sensor_ctx *sensor, rift_sensor_analysis_frame *frame)
{
	ohmd_video_frame *vframe = frame->vframe;
	ohmd_video_frame *out_vframe = NULL;

	if (vframe->format != OHMD_VIDEO_FRAME_FORMAT_JPEG)
		return true;

	if (sensor->jpeg_decoder == NULL) {
		sensor->jpeg_decoder = ohmd_jpeg_decoder_new(sensor->ohmd_ctx);
		if (sensor->jpeg_decoder == NULL) {
			LOGE("Failed to create JPEG decoder");
			return false;
		}
	}

	bool decoded = ohmd_jpeg_decoder_decode(sensor->jpeg_decoder, vframe, &out_vframe);
	note_jpeg_decode(sensor, vframe->start_ts, decoded);
	if (!decoded)
		return false;

	ohmd_video_frame_release(frame->vframe);
	frame->vframe = out_vframe;

	return true;
}

static bool validate_frame(rift_sensor_ctx *sensor, rift_sensor_analysis_frame *frame)
{
	ohmd_video_frame *vframe = frame->vframe;

	if (vframe->format != OHMD_VIDEO_FRAME_FORMAT_JPEG)
		return true;

	if (sensor->jpeg_decoder == NULL) {
		sensor->jpeg_decoder = ohmd_jpeg_decoder_new(sensor->ohmd_ctx);
		if (sensor->jpeg_decoder == NULL) {
			LOGE("Failed to create JPEG decoder");
			return false;
		}
	}

	bool valid = ohmd_jpeg_decoder_validate(sensor->jpeg_decoder, vframe);
	note_jpeg_decode(sensor, vframe->start_ts, valid);
	return valid;
}

static bool validate_idle_jpeg_frame(rift_sensor_ctx *sensor, rift_sensor_analysis_frame *frame)
{
	if (!valid_jpeg_layout(sensor->dev, frame->vframe)) {
		sensor->jpeg_idle_inited = true;
		sensor->jpeg_idle_tier1_streak = 0;
		sensor->jpeg_idle_full_remaining = JPEG_IDLE_SUSPECT_FRAMES;
		return false;
	}

	if (!sensor->jpeg_idle_inited) {
		sensor->jpeg_idle_inited = true;
		sensor->jpeg_idle_tier1_streak = 0;
		sensor->jpeg_idle_full_remaining = JPEG_IDLE_STARTUP_FULL;
	}

	bool run_full = sensor->jpeg_idle_full_remaining > 0 ||
		sensor->jpeg_idle_tier1_streak >= JPEG_IDLE_SAMPLE_STRIDE - 1u;

	if (!run_full) {
		if (ohmd_jpeg_decoder_validate_structure(frame->vframe)) {
			sensor->jpeg_idle_tier1_streak++;
			return true;
		}
		/* Tier 1 failed or saw a non-baseline stream: run Tier 2 immediately for
		 * exact libjpeg acceptance/rejection and log summaries, and stay vigilant. */
		sensor->jpeg_idle_tier1_streak = 0;
		sensor->jpeg_idle_full_remaining = JPEG_IDLE_SUSPECT_FRAMES;
		return validate_frame(sensor, frame);
	}

	sensor->jpeg_idle_tier1_streak = 0;
	bool valid = validate_frame(sensor, frame);
	if (!valid || (sensor->jpeg_decoder != NULL &&
			ohmd_jpeg_decoder_warnings(sensor->jpeg_decoder) > 0)) {
		sensor->jpeg_idle_full_remaining = JPEG_IDLE_SUSPECT_FRAMES;
	} else if (sensor->jpeg_idle_full_remaining > 0) {
		sensor->jpeg_idle_full_remaining--;
	}
	return valid;
}
#endif

/* attached: the sensor's device count when the frame was taken for analysis. A device the tracker
 * added since, which the frame's exposure info already has, is left out of this frame's search. */
static bool init_frame_analyse(rift_sensor_ctx *sensor, rift_sensor_analysis_frame *frame, uint8_t attached)
{

	/* Do initial prep of the frame before we start analysis */
	LOGD ("Sensor %d captured frame %d exposure counter %u phase %d", sensor->id,
		frame->id, frame->exposure_info.count, frame->exposure_info.led_pattern_phase);

	int d;
	const rift_tracker_exposure_info *exposure_info = &frame->exposure_info;

	frame->rejected_inspection_mask = 0;
	frame->need_long_analysis = false;
	frame->long_analysis_found_new_blobs = false;
	frame->long_analysis_start_ts = frame->long_analysis_finish_ts = 0;

	bool jpeg = frame->vframe->format == OHMD_VIDEO_FRAME_FORMAT_JPEG;
	if (jpeg && frame->vframe->cv1touch_idle) {
#if HAVE_LIBJPEG
		if (validate_idle_jpeg_frame(sensor, frame))
			__atomic_fetch_add(&sensor->dev->cv1touch_frames_decoded, 1, __ATOMIC_RELAXED);
		else
			__atomic_fetch_add(&sensor->dev->cv1touch_frames_dropped, 1, __ATOMIC_RELAXED);
#else
		__atomic_fetch_add(&sensor->dev->cv1touch_frames_dropped, 1, __ATOMIC_RELAXED);
#endif
		return false;
	}

	for (d = 0; d < exposure_info->n_devices; d++) {
		rift_sensor_frame_device_state *dev_state = frame->capture_state + d;
		const rift_tracked_device_exposure_info *exp_dev_info = exposure_info->devices + d;

		/* Mark the score as un-evaluated to start */
		dev_state->score.match_flags = 0;
		dev_state->found_device_pose = false;
		dev_state->cv1touch_pose_valid = false;
		dev_state->identity_epoch = 0;

		rift_pose_finder_exp_info_to_dev_state (&sensor->pf, exp_dev_info, dev_state);
	}
	frame->n_devices = OHMD_MIN(exposure_info->n_devices, attached);

#if HAVE_LIBJPEG
	if (!decode_frame(sensor, frame)) {
		if (jpeg) {
			sensor->jpeg_idle_inited = true;
			sensor->jpeg_idle_tier1_streak = 0;
			sensor->jpeg_idle_full_remaining = JPEG_IDLE_SUSPECT_FRAMES;
		}
		__atomic_fetch_add(&sensor->dev->cv1touch_frames_dropped, 1, __ATOMIC_RELAXED);
		return false;
	}
#endif
	if (!valid_raw_frame(sensor->dev, frame->vframe)) {
#if HAVE_LIBJPEG
		if (jpeg) {
			sensor->jpeg_idle_inited = true;
			sensor->jpeg_idle_tier1_streak = 0;
			sensor->jpeg_idle_full_remaining = JPEG_IDLE_SUSPECT_FRAMES;
		}
#endif
		__atomic_fetch_add(&sensor->dev->cv1touch_frames_dropped, 1, __ATOMIC_RELAXED);
		return false;
	}
	if (jpeg) {
#if HAVE_LIBJPEG
		sensor->jpeg_idle_inited = true;
		sensor->jpeg_idle_tier1_streak = 0;
		if (sensor->jpeg_decoder != NULL &&
				ohmd_jpeg_decoder_warnings(sensor->jpeg_decoder) > 0)
			sensor->jpeg_idle_full_remaining = JPEG_IDLE_SUSPECT_FRAMES;
		else if (sensor->jpeg_idle_full_remaining > JPEG_IDLE_STARTUP_FULL)
			sensor->jpeg_idle_full_remaining--;
		else
			sensor->jpeg_idle_full_remaining = JPEG_IDLE_STARTUP_FULL;
#endif
		__atomic_fetch_add(&sensor->dev->cv1touch_frames_decoded, 1, __ATOMIC_RELAXED);
	}
	return true;
}

/* Called with sensor_lock held. There is at most one queued long frame. */
static void queue_long_frame(rift_sensor_ctx *sensor, rift_sensor_analysis_frame *frame)
{
	/* If there is an un-fetched frame in the long analysis
	 * queue, steal it back and return that to the capture thread,
	 * then replace it with the new one */
	rift_sensor_analysis_frame *old_frame = REWIND_QUEUE(&sensor->long_analysis_q);
	if (old_frame) {
		uint64_t now = ohmd_monotonic_get(sensor->ohmd_ctx);
		LOGD("Sensor %d reclaimed frame %d from long analysis queue",
			sensor->id, old_frame->id);
		old_frame->long_analysis_start_ts = old_frame->long_analysis_finish_ts = now;
		release_capture_frame(sensor, old_frame);
	}

	/* Do not let search label an observation that blobwatch still reads as its last frame. */
	frame->long_observation = *frame->bwobs;
	blobwatch_release_observation(sensor->bw, frame->bwobs);
	frame->bwobs = &frame->long_observation;
	frame->detached_observation = true;
	hold_inspection_frame(sensor, frame);
	PUSH_QUEUE(&sensor->long_analysis_q, frame);
	ohmd_cond_signal(sensor->long_analysis_q_cond);
}

/* Done with this frame: send it to the long analysis thread if it needs a search that may
 * start now, otherwise back to the capture thread. Called with sensor_lock held. */
static void finish_fast_frame(rift_sensor_ctx *sensor, rift_sensor_analysis_frame *frame)
{
	if (frame->need_long_analysis && !sensor->long_analysis_busy &&
	    !__atomic_load_n(&sensor->search_cancelled, __ATOMIC_RELAXED) &&
	    !__atomic_load_n(&sensor->search_stopping, __ATOMIC_RELAXED) &&
	    !search_deadline_expired(sensor)) {
		queue_long_frame(sensor, frame);
	} else {
		frame->long_analysis_start_ts = frame->long_analysis_finish_ts = frame->image_analysis_finish_ts;
		release_capture_frame(sensor, frame);
	}
}

static unsigned int fast_analysis_thread(void *arg)
{
	rift_sensor_ctx *sensor = arg;
	char name[16];
	snprintf(name, sizeof name, "cv1t-fast%d", sensor->id);
	ohmd_set_thread_name(name); /* cv1touch: findable in profiles */

	ohmd_lock_mutex (sensor->sensor_lock);
	rift_sensor_analysis_frame *frame = POP_QUEUE(&sensor->fast_analysis_q);
	while (!sensor->shutdown) {
			if (frame != NULL) {
				uint8_t attached = sensor->n_devices;
				bool accepted = frame_accepted(sensor, frame);
				/* cv1touch: a pose given at runtime, taken between frames while the long
				 * analysis is not reading the pose finder */
				apply_pending_pose(sensor);
				ohmd_unlock_mutex (sensor->sensor_lock);
				if (!frame->vframe->cv1touch_idle && frame->vframe->cv1touch_after_idle)
					blobwatch_reset_history(sensor->bw);
				if (init_frame_analyse(sensor, frame, attached))
					analyse_frame_fast(sensor, frame, accepted);
				ohmd_lock_mutex (sensor->sensor_lock);
				finish_fast_frame(sensor, frame);
				frame = NULL;
			}

			while (!sensor->shutdown && frame == NULL) {
				/* Try and fetch another frame, otherwise sleep */
				if ((frame = next_fast_frame(sensor)) != NULL)
					break;
				ohmd_cond_wait(sensor->fast_analysis_q_cond, sensor->sensor_lock);
			}
	}
	/* cv1touch: a frame taken as shutdown began goes back with the queued ones */
	if (frame != NULL)
		release_capture_frame(sensor, frame);
	ohmd_unlock_mutex (sensor->sensor_lock);

	return 0;
}

static bool handle_found_pose (rift_sensor_ctx *sensor_ctx,
	rift_tracked_device *dev, rift_sensor_analysis_frame *frame,
	posef *obj_world_pose, rift_pose_metrics *score)
{
	uint64_t now = ohmd_monotonic_get(sensor_ctx->ohmd_ctx);
	LOGD("Sensor %d TS %llu Updating fusion for device %d pose quat %f %f %f %f  pos %f %f %f",
		sensor_ctx->id, (unsigned long long)(now),
		dev->id, obj_world_pose->orient.x, obj_world_pose->orient.y, obj_world_pose->orient.z, obj_world_pose->orient.w,
		obj_world_pose->pos.x, obj_world_pose->pos.y, obj_world_pose->pos.z);

	bool inspected = sensor_ctx->pf.inspection_mask & (1u << dev->id);
	/* Analysis runs without sensor_lock. Retirement and the final pose commit share it,
	 * so a frame that was already being fitted cannot move a hand after retirement. */
	ohmd_lock_mutex(sensor_ctx->sensor_lock);
	bool ret = !inspected && !sensor_ctx->retired && frame_accepted(sensor_ctx, frame) &&
		!__atomic_load_n(&sensor_ctx->dev->usb_gone, __ATOMIC_RELAXED) &&
		rift_tracked_device_model_pose_update(dev, now, frame->vframe->start_ts, &frame->exposure_info,
			score, obj_world_pose, sensor_ctx->serial_no);
	int slot = -1, other_slot = -1;
	for (int d = 0; d < frame->n_devices; d++) {
		int id = sensor_ctx->devices[d]->id;
		if (id == dev->id) slot = d;
		if (id == 3 - dev->id && frame->exposure_info.devices[d].device_time_ns) other_slot = d;
	}
	if (slot >= 0) frame->capture_state[slot].identity_epoch = 0;
	bool stale = inspected && slot >= 0 &&
		frame->exposure_info.devices[slot].device_time_ns <= sensor_ctx->pf.inspection_identity[dev->id].last_ns;
	rift_identity_verdict identity = RIFT_IDENTITY_UNKNOWN;
	bool judgeable = false;
	if (inspected && slot >= 0 && !stale &&
	    !__atomic_load_n(&sensor_ctx->search_cancelled, __ATOMIC_RELAXED)) {
		const rift_tracked_device_exposure_info *own = &frame->exposure_info.devices[slot];
		const quatf *other = other_slot >= 0 ? &frame->exposure_info.devices[other_slot].capture_pose.orient : NULL;
		rift_correspondence_verdict correspondence = rift_pose_finder_check_inspection_blobs(&sensor_ctx->pf, dev->id, frame);
		if (correspondence == RIFT_CORRESPONDENCE_BROKEN) {
			end_inspection_identity(sensor_ctx, dev->id, OHMD_CV1TOUCH_IDENTITY_ENDED);
			__atomic_store_n(&sensor_ctx->pending_label_revoke,
				sensor_ctx->pending_label_revoke | (1u << dev->id), __ATOMIC_RELAXED);
			__atomic_store_n(&sensor_ctx->pending_label_updates,
				sensor_ctx->pending_label_updates & ~(1u << dev->id), __ATOMIC_RELAXED);
			sensor_ctx->pending_label_pose &= ~(1u << dev->id);
		}
		if (correspondence == RIFT_CORRESPONDENCE_UNRELATED)
			sensor_ctx->pf.inspection_identity[dev->id].last_ns = own->device_time_ns;
		else
			identity = rift_pose_finder_identify_inspection(&sensor_ctx->pf, dev->id, own->device_time_ns,
			&own->capture_pose.orient, other, &frame->capture_state[slot].final_cam_pose.orient,
			!frame->detached_observation, &judgeable);
		ret = identity == RIFT_IDENTITY_AGREES;
		if (identity == RIFT_IDENTITY_CONTRADICTS)
			end_inspection_identity(sensor_ctx, dev->id, OHMD_CV1TOUCH_IDENTITY_INVALIDATED);
		if (ret) {
			rift_inspection_identity *id = &sensor_ctx->pf.inspection_identity[dev->id];
			if (!id->evidence_epoch) {
				id->evidence_epoch = ++sensor_ctx->pf.next_identity_epoch;
				report_inspection_identity(sensor_ctx, dev->id, OHMD_CV1TOUCH_IDENTITY_STARTED);
			}
			frame->capture_state[slot].identity_epoch = id->evidence_epoch;
		}
	}
	if (judgeable)
		score->match_flags |= OHMD_CV1TOUCH_MATCH_INSPECTION_MOTION;
	if (ret) {
		__atomic_store_n(&sensor_ctx->pending_candidate,
			sensor_ctx->pending_candidate & ~(1u << dev->id), __ATOMIC_RELAXED);
		frame->rejected_inspection_mask &= ~(1u << dev->id);
		if (inspected) score->match_flags |= OHMD_CV1TOUCH_MATCH_INSPECTION_IDENTITY;
		else if (dev->id >= 0 && dev->id < 3)
			__atomic_fetch_add(&sensor_ctx->cv1touch_pose_fixes[dev->id], 1, __ATOMIC_RELAXED);
		if (frame->detached_observation) {
			sensor_ctx->label_updates[dev->id] = *frame->bwobs;
			sensor_ctx->candidate_epoch[dev->id] = frame->inspection_epoch;
			memcpy(sensor_ctx->candidate_tracks[dev->id], frame->inspection_tracks, sizeof frame->inspection_tracks);
			__atomic_store_n(&sensor_ctx->pending_label_updates,
				sensor_ctx->pending_label_updates | (1u << dev->id), __ATOMIC_RELAXED);
			if (inspected) {
				sensor_ctx->label_world_pose[dev->id] = frame->exposure_info.devices[slot].capture_pose;
				sensor_ctx->label_cam_pose[dev->id] = frame->capture_state[slot].final_cam_pose;
				sensor_ctx->pending_label_pose |= 1u << dev->id;
			}
		} else {
			if (inspected && frame->quarantined_observation) {
				rift_pose_finder_set_inspection_pose(&sensor_ctx->pf, dev->id,
					&frame->exposure_info.devices[slot].capture_pose, &frame->capture_state[slot].final_cam_pose);
				sensor_ctx->pf.inspection_candidate[dev->id].active = false;
			}
			blobwatch_update_labels(sensor_ctx->bw, frame->bwobs, dev->id);
			/* Anything still queued for this device came from an older, detached exposure:
			 * it must neither overwrite nor revoke these labels at the next fast frame. */
			__atomic_store_n(&sensor_ctx->pending_label_revoke,
				sensor_ctx->pending_label_revoke & ~(1u << dev->id), __ATOMIC_RELAXED);
			__atomic_store_n(&sensor_ctx->pending_label_updates,
				sensor_ctx->pending_label_updates & ~(1u << dev->id), __ATOMIC_RELAXED);
			sensor_ctx->pending_label_pose &= ~(1u << dev->id);
		}
	} else {
		if (inspected && !stale && slot >= 0 && frame->detached_observation &&
		    !sensor_ctx->pf.inspection_identity[dev->id].validated &&
		    !__atomic_load_n(&sensor_ctx->search_cancelled, __ATOMIC_RELAXED)) {
			/* Retain a cold fit only in the fast worker's private quarantine. */
			sensor_ctx->label_updates[dev->id] = *frame->bwobs;
			sensor_ctx->label_world_pose[dev->id] = frame->exposure_info.devices[slot].capture_pose;
			sensor_ctx->label_cam_pose[dev->id] = frame->capture_state[slot].final_cam_pose;
			sensor_ctx->candidate_epoch[dev->id] = frame->inspection_epoch;
			memcpy(sensor_ctx->candidate_tracks[dev->id], frame->inspection_tracks, sizeof frame->inspection_tracks);
			__atomic_store_n(&sensor_ctx->pending_candidate,
				sensor_ctx->pending_candidate | (1u << dev->id), __ATOMIC_RELAXED);
		}
		/* A fast observation is blobwatch's live last frame. UNKNOWN suppresses output,
		 * but must preserve its trusted labels until a confirmed revocation. */
		if (!inspected || frame->detached_observation)
			rift_clear_blob_labels(frame->bwobs->blobs, frame->bwobs->num_blobs, dev->id);
		if (inspected) {
			frame->rejected_inspection_mask |= 1u << dev->id;
			if (slot >= 0) frame->capture_state[slot].cv1touch_pose_valid = false;
			score->match_flags &= ~OHMD_CV1TOUCH_MATCH_INSPECTION_IDENTITY;
			/* Only a contradicted identity revokes. A late search, a still hand or a single
			 * outlier is no evidence against newer validated labels. */
			if (identity == RIFT_IDENTITY_CONTRADICTS) {
				__atomic_store_n(&sensor_ctx->pending_candidate,
					sensor_ctx->pending_candidate & ~(1u << dev->id), __ATOMIC_RELAXED);
				__atomic_store_n(&sensor_ctx->pending_label_revoke,
					sensor_ctx->pending_label_revoke | (1u << dev->id), __ATOMIC_RELAXED);
				__atomic_store_n(&sensor_ctx->pending_label_updates,
					sensor_ctx->pending_label_updates & ~(1u << dev->id), __ATOMIC_RELAXED);
				sensor_ctx->pending_label_pose &= ~(1u << dev->id);
			}
		}
	}
	update_image_demand_locked(sensor_ctx);
	ohmd_unlock_mutex(sensor_ctx->sensor_lock);

	rift_tracked_device_frame_release(dev, &frame->exposure_info);

	return ret;
}

void rift_sensor_retire(rift_sensor_ctx *sensor)
{
	ohmd_lock_mutex(sensor->sensor_lock);
	sensor->retired = true;
	/* Its inspection or placement search stops at the next loop boundary, and no new one
	 * ever starts on it, even after a pose is applied (apply_pending_pose keeps the
	 * cancellation): the daemon frees the one search slot when it forgets the sensor,
	 * without waiting for a restoration acknowledgement. */
	__atomic_store_n(&sensor->search_cancelled, true, __ATOMIC_RELAXED);
	ohmd_unlock_mutex(sensor->sensor_lock);
}

uint64_t rift_sensor_lifetime(rift_sensor_ctx *sensor)
{
	return sensor->lifetime;
}

bool rift_sensor_retired(rift_sensor_ctx *sensor)
{
	ohmd_lock_mutex(sensor->sensor_lock);
	bool retired = sensor->retired;
	ohmd_unlock_mutex(sensor->sensor_lock);
	return retired;
}

void rift_sensor_accept_frames_from(rift_sensor_ctx *sensor, uint64_t start_ns)
{
	ohmd_lock_mutex(sensor->sensor_lock);
	__atomic_store_n(&sensor->accept_from_ns, start_ns, __ATOMIC_RELAXED);
	ohmd_unlock_mutex(sensor->sensor_lock);
}

const struct libusb_device *rift_sensor_get_usb_device(rift_sensor_ctx *sensor)
{
	return sensor->dev->usb_device;
}

const char *rift_sensor_serial_no (rift_sensor_ctx *sensor)
{
	return sensor->serial_no;
}

bool rift_sensor_set_cv1touch_pose(rift_sensor_ctx *sensor, const ohmd_cv1touch_sensor_pose *pose)
{
	posef fixed;

	if (!cv1touch_fixed_pose_lookup_list(pose, 1, sensor->serial_no, &fixed))
		return false;
	ohmd_lock_mutex(sensor->sensor_lock);
	__atomic_store_n(&sensor->search_cancelled, true, __ATOMIC_RELAXED);
	__atomic_store_n(&sensor->search_deadline, 0, __ATOMIC_RELAXED);
	sensor->pending_pose = fixed;
	__atomic_store_n(&sensor->have_pending_pose, true, __ATOMIC_RELAXED);
	__atomic_store_n(&sensor->pending_clear, false, __ATOMIC_RELAXED);
	sensor->pending_inspection_extension = false;
	sensor->pending_inspection = 0;
	update_image_demand_locked(sensor);
	if (sensor->fast_analysis_q_cond) ohmd_cond_signal(sensor->fast_analysis_q_cond);
	ohmd_unlock_mutex(sensor->sensor_lock);
	return true;
}

bool rift_sensor_clear_cv1touch_pose(rift_sensor_ctx *sensor, const char *serial, uint64_t timeout_ns, uint32_t inspection_mask)
{
	if (!cv1touch_sensor_serial_equal(sensor->serial_no, serial))
		return false;
	/* a sensor that may place itself would do so from its own fusion at once: not for it */
	if (sensor->pf.cv1touch_allow_placement)
		return false;
	ohmd_lock_mutex(sensor->sensor_lock);
	sensor->pending_inspection_extension = sensor->pf.inspection_mask &&
		(inspection_mask & sensor->pf.inspection_mask) == sensor->pf.inspection_mask &&
		!sensor->have_pending_pose && !sensor->pending_clear && !search_deadline_expired(sensor) &&
		!__atomic_load_n(&sensor->search_cancelled, __ATOMIC_RELAXED);
	__atomic_store_n(&sensor->search_cancelled, true, __ATOMIC_RELAXED);
	uint64_t deadline = timeout_ns ? ohmd_monotonic_get(sensor->ohmd_ctx) +
		ohmd_monotonic_conv(timeout_ns, 1000000000, ohmd_monotonic_per_sec(sensor->ohmd_ctx)) : 0;
	__atomic_store_n(&sensor->search_deadline, deadline, __ATOMIC_RELAXED);
	__atomic_store_n(&sensor->pending_clear, true, __ATOMIC_RELAXED);
	sensor->pending_inspection = inspection_mask;
	__atomic_store_n(&sensor->have_pending_pose, false, __ATOMIC_RELAXED);
	update_image_demand_locked(sensor);
	if (sensor->fast_analysis_q_cond) ohmd_cond_signal(sensor->fast_analysis_q_cond);
	ohmd_unlock_mutex(sensor->sensor_lock);
	return true;
}

void rift_sensor_get_video_info(rift_sensor_ctx *sensor, ohmd_cv1touch_sensor_video *out)
{
	memset(out, 0, sizeof *out);
	snprintf(out->serial, sizeof out->serial, "%s", sensor->serial_no);
	out->frames_received = __atomic_load_n(&sensor->cv1touch_frames_received, __ATOMIC_RELAXED);
}

void rift_sensor_get_video_quality(rift_sensor_ctx *sensor, ohmd_cv1touch_sensor_video_quality *out)
{
	memset(out, 0, sizeof *out);
	snprintf(out->serial, sizeof out->serial, "%s", sensor->serial_no);
	out->video_format = sensor->dev->cv1touch_video_format;
	out->frames_decoded = __atomic_load_n(&sensor->dev->cv1touch_frames_decoded, __ATOMIC_RELAXED);
	out->frames_dropped = __atomic_load_n(&sensor->dev->cv1touch_frames_dropped, __ATOMIC_RELAXED);
}

int rift_sensor_cv1touch_pose_applied(rift_sensor_ctx *sensor, const char *serial)
{
	if (!cv1touch_sensor_serial_equal(sensor->serial_no, serial))
		return -1;
	ohmd_lock_mutex(sensor->sensor_lock);
	bool applied = !sensor->have_pending_pose && !sensor->pending_clear &&
		!sensor->long_analysis_busy && !sensor->pf.inspection_mask &&
		sensor->long_analysis_q.head == sensor->long_analysis_q.tail && sensor->pf.have_camera_pose;
	ohmd_unlock_mutex(sensor->sensor_lock);
	return applied;
}

void rift_sensor_get_cv1touch_info(rift_sensor_ctx *sensor, ohmd_cv1touch_sensor *out)
{
	posef pose;

	memset(out, 0, sizeof *out);
	snprintf(out->serial, sizeof out->serial, "%s", sensor->serial_no);
	/* The provisional placement writes pf without this lock; Phase 3 replaces it with a fixed pose. */
	ohmd_lock_mutex(sensor->sensor_lock);
	out->have_camera_pose = sensor->pf.have_camera_pose;
	out->usb_gone = __atomic_load_n(&sensor->dev->usb_gone, __ATOMIC_RELAXED) != 0;
	pose = sensor->pf.camera_pose;
	ohmd_unlock_mutex(sensor->sensor_lock);
	out->camera_orient[0] = pose.orient.x;
	out->camera_orient[1] = pose.orient.y;
	out->camera_orient[2] = pose.orient.z;
	out->camera_orient[3] = pose.orient.w;
	out->camera_pos[0] = pose.pos.x;
	out->camera_pos[1] = pose.pos.y;
	out->camera_pos[2] = pose.pos.z;
	const rift_sensor_camera_params *calib = &sensor->dev->calib;
	out->width = calib->width;
	out->height = calib->height;
	out->fx = calib->camera_matrix.m[0];
	out->fy = calib->camera_matrix.m[4];
	out->cx = calib->camera_matrix.m[2];
	out->cy = calib->camera_matrix.m[5];
	for (int i = 0; i < 4; i++)
		out->k[i] = calib->dist_coeffs[i];
	out->frames = __atomic_load_n(&sensor->cv1touch_frames, __ATOMIC_RELAXED);
	for (int i = 0; i < 3; i++)
		out->pose_fixes[i] = __atomic_load_n(&sensor->cv1touch_pose_fixes[i], __ATOMIC_RELAXED);
}

void rift_sensor_set_attachment(rift_sensor_ctx *sensor, const ohmd_cv1touch_sensor_attachment *attachment, int pin_fd)
{
	sensor->attachment = *attachment;
	sensor->attachment_pin = pin_fd;
}

int rift_sensor_take_attachment_pin(rift_sensor_ctx *sensor)
{
	int pin = sensor->attachment_pin;
	sensor->attachment_pin = -1;
	return pin;
}

void rift_sensor_get_stream_info(rift_sensor_ctx *sensor, ohmd_cv1touch_sensor_stream *out)
{
	/* Read by the thread that started the sensor, before any other thread can reach it: the
	 * engine thread at open, the hot-plug worker for a sensor added later. */
	*out = sensor->dev->stream_status;
	out->attachment = sensor->attachment;
	snprintf(out->serial, sizeof out->serial, "%s", sensor->serial_no);
}
