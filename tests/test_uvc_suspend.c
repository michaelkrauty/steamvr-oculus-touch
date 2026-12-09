// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 michaelkrauty

/* Idle video suspend on the real UVC stream: repeated stop and start with transfers in flight.
 * Every stop must cancel and reap all transfers before it leaves the streaming alternate
 * setting, return the image being assembled, and leave nothing that makes the next start fail
 * or allocate again. Every restart after a stop must re-run bridge register init and UVC
 * probe/commit (plus JPEG init in USB 2 mode) before selecting the streaming alternate setting.
 * A start whose submissions fail partway must cancel what it submitted. Standby pauses and
 * resumes the transfers on the streaming alternate setting without UVC setup, and the images a
 * wake damages are not reported. */
#include "sensor/uvc.c"
#include "test_util.h"

#define N_TRANSFERS 4
static struct rift_sensor_uvc_stream stream;
static struct libusb_transfer transfers[N_TRANSFERS];
static bool in_flight[N_TRANSFERS], cancelling[N_TRANSFERS];
static int allocations, alt_sets, alt_clears, submits, cancels, fail_submit_at = -1;
static int init_regs_calls, init_jpeg_calls, probe_set_calls, probe_get_calls, commit_set_calls;
static int fail_init_regs_once;
static int seq, last_commit_seq;

static int index_of(struct libusb_transfer *t)
{
	int i = (int)(t - transfers);
	CHECK(i >= 0 && i < N_TRANSFERS);
	return i;
}

int esp570_setup_unknown_3(libusb_device_handle *devh) { (void)devh; return 0; }

int rift_sensor_esp770u_init_regs(libusb_device_handle *devh)
{
	(void)devh;
	init_regs_calls++;
	if (fail_init_regs_once) {
		fail_init_regs_once = 0;
		return LIBUSB_ERROR_IO;
	}
	return 0;
}

int rift_sensor_esp770u_init_jpeg(libusb_device_handle *devh)
{
	(void)devh;
	init_jpeg_calls++;
	last_commit_seq = ++seq;
	return 0;
}

int LIBUSB_CALL libusb_control_transfer(libusb_device_handle *dev_handle,
	uint8_t bmRequestType, uint8_t bRequest, uint16_t wValue, uint16_t wIndex,
	unsigned char *data, uint16_t wLength, unsigned int timeout)
{
	(void)dev_handle; (void)bmRequestType; (void)wIndex; (void)data; (void)timeout;
	uint8_t selector = (uint8_t)(wValue >> 8);
	if (bRequest == SET_CUR && selector == VS_PROBE_CONTROL)
		probe_set_calls++;
	else if (bRequest == GET_CUR && selector == VS_PROBE_CONTROL)
		probe_get_calls++;
	else if (bRequest == SET_CUR && selector == VS_COMMIT_CONTROL) {
		commit_set_calls++;
		last_commit_seq = ++seq;
	}
	return wLength;
}

int LIBUSB_CALL libusb_submit_transfer(struct libusb_transfer *t)
{
	int i = index_of(t);
	CHECK(!in_flight[i]);
	if (submits++ == fail_submit_at)
		return LIBUSB_ERROR_IO;
	in_flight[i] = true;
	return 0;
}

int LIBUSB_CALL libusb_cancel_transfer(struct libusb_transfer *t)
{
	int i = index_of(t);
	if (!in_flight[i])
		return LIBUSB_ERROR_NOT_FOUND;
	cancels++;
	cancelling[i] = true;
	return 0;
}

/* The event thread: cancelled transfers complete as such. */
int LIBUSB_CALL libusb_wait_for_event(libusb_context *ctx, struct timeval *tv)
{
	(void)ctx;
	CHECK(tv != NULL);
	bool any = false;
	for (int i = 0; i < N_TRANSFERS; i++) {
		if (!cancelling[i])
			continue;
		cancelling[i] = in_flight[i] = false;
		transfers[i].status = LIBUSB_TRANSFER_CANCELLED;
		iso_transfer_cb(&transfers[i]);
		any = true;
	}
	CHECK(any); /* waiting with nothing cancelled would never end */
	return 0;
}

int LIBUSB_CALL libusb_set_interface_alt_setting(libusb_device_handle *dev, int iface, int alt)
{
	(void)dev;
	CHECK(iface == 1 && (alt == 0 || alt == 2));
	if (alt == 0) {
		for (int i = 0; i < N_TRANSFERS; i++)
			CHECK(!in_flight[i]); /* reaped before the endpoint goes */
		alt_clears++;
	} else {
		if (alt_sets > 0 && stream.product_id == CV1_PID)
			CHECK(last_commit_seq > 0 && last_commit_seq == seq);
		alt_sets++;
		seq++;
	}
	return 0;
}

void LIBUSB_CALL libusb_lock_event_waiters(libusb_context *ctx) { (void)ctx; }
void LIBUSB_CALL libusb_unlock_event_waiters(libusb_context *ctx) { (void)ctx; }
void ohmd_lock_mutex(ohmd_mutex *m) { CHECK(m == (void *)1); }
void ohmd_unlock_mutex(ohmd_mutex *m) { CHECK(m == (void *)1); }
void ohmd_destroy_mutex(ohmd_mutex *m) { CHECK(m == (void *)1); }
void *ohmd_allocfn(ohmd_context *ctx, const char *message, size_t n)
{
	(void)ctx; (void)message;
	allocations++;
	return calloc(1, n);
}

static void frame_cb(struct rift_sensor_uvc_stream *s, ohmd_video_frame *frame, void *data)
{
	(void)s; (void)frame; (void)data;
}

/* A header-only packet of one image. */
static void feed(int fid, uint32_t pts)
{
	struct uvc_payload_header header = {
		.bHeaderLength = sizeof header, .bmHeaderInfo = 0x84 | fid,
		.dwPresentationTime = __cpu_to_le32(pts),
	};
	process_payload(&stream, (unsigned char *)&header, sizeof header);
}
/* Two incomplete images after a (re)start: whether the first is counted, then the second is. */
static bool first_image_counted(void)
{
	uint32_t before = stream.n_discards;
	feed(0, 1); /* observed */
	feed(1, 2); /* first boundary */
	feed(0, 3); /* the first image ends incomplete */
	bool counted = stream.n_discards != before;
	feed(1, 4);
	CHECK(stream.n_discards == before + counted + 1 && !stream.waking);
	return counted;
}

static int n_in_flight(void)
{
	int n = 0;
	for (int i = 0; i < N_TRANSFERS; i++)
		n += in_flight[i];
	return n;
}

int main(void)
{
	stream.product_id = CV1_PID;
	stream.usb2_mode = false;
	stream.packet_size = 16384;
	stream.alt_setting = 2;
	stream.frame_size = 64;
	stream.frames_lock = (void *)1;
	stream.num_transfers = N_TRANSFERS;
	stream.transfer = calloc(N_TRANSFERS, sizeof *stream.transfer);
	stream.parked = calloc(N_TRANSFERS, sizeof *stream.parked);
	CHECK(stream.transfer && stream.parked);
	for (int i = 0; i < N_TRANSFERS; i++) {
		transfers[i].user_data = &stream;
		stream.transfer[i] = &transfers[i];
	}

	int first_allocations = -1;
	for (int cycle = 1; cycle <= 200; cycle++) {
		CHECK(rift_sensor_uvc_stream_start(&stream, 5, frame_cb, NULL) == 0);
		CHECK(stream.video_running && stream.active_transfers == N_TRANSFERS && n_in_flight() == N_TRANSFERS);
		if (first_allocations < 0)
			first_allocations = allocations;
		CHECK(allocations == first_allocations); /* a restart reuses its frames */
		/* first start uses setup's commit; each restart after stop re-commits before alt set */
		CHECK(init_regs_calls == cycle - 1 && probe_set_calls == cycle - 1
			&& probe_get_calls == cycle - 1 && commit_set_calls == cycle - 1 && init_jpeg_calls == 0);
		/* an image is being assembled, and an analyser holds another */
		stream.cur_frame = stream.free_frames[--stream.n_free_frames];
		ohmd_video_frame *held = stream.free_frames[--stream.n_free_frames];
		CHECK(rift_sensor_uvc_stream_stop(&stream) == 0);
		CHECK(!stream.video_running && stream.active_transfers == 0 && n_in_flight() == 0);
		CHECK(stream.cur_frame == NULL && stream.n_free_frames == 4);
		rift_sensor_uvc_stream_release_frame(held, &stream); /* after the stop, as analysis does */
		CHECK(stream.n_free_frames == 5 && stream.n_alloced_frames == 5);
		CHECK(alt_sets == cycle && alt_clears == cycle);
	}
	CHECK(cancels == 200 * N_TRANSFERS);

	/* USB 2 JPEG restart also re-runs JPEG init before selecting the streaming alt setting. */
	stream.usb2_mode = true;
	stream.packet_size = 2048;
	CHECK(rift_sensor_uvc_stream_start(&stream, 5, frame_cb, NULL) == 0);
	CHECK(init_jpeg_calls == 1);
	CHECK(rift_sensor_uvc_stream_stop(&stream) == 0);

	/* A failed recommit leaves needs_recommit set and touches neither alt setting nor transfers. */
	int prev_alt_sets = alt_sets;
	fail_init_regs_once = 1;
	CHECK(rift_sensor_uvc_stream_start(&stream, 5, frame_cb, NULL) == LIBUSB_ERROR_IO);
	CHECK(stream.needs_recommit && alt_sets == prev_alt_sets && !stream.video_running && n_in_flight() == 0);
	CHECK(rift_sensor_uvc_stream_start(&stream, 5, frame_cb, NULL) == 0);
	CHECK(!stream.needs_recommit && init_jpeg_calls == 2);

	/* A running stream refuses a second start. */
	CHECK(rift_sensor_uvc_stream_start(&stream, 5, frame_cb, NULL) == -EBUSY);
	CHECK(rift_sensor_uvc_stream_stop(&stream) == 0);

	/* The third submission fails: the two before it are cancelled and reaped, and the next
	 * start succeeds with nothing left over. */
	submits = 0;
	fail_submit_at = 2;
	CHECK(rift_sensor_uvc_stream_start(&stream, 5, frame_cb, NULL) == LIBUSB_ERROR_IO);
	CHECK(stream.start_status.error_code == LIBUSB_ERROR_IO);
	CHECK(!stream.video_running && stream.active_transfers == 0 && n_in_flight() == 0);
	fail_submit_at = -1;
	CHECK(rift_sensor_uvc_stream_start(&stream, 5, frame_cb, NULL) == 0);
	CHECK(stream.active_transfers == N_TRANSFERS && stream.n_free_frames == 5);
	CHECK(rift_sensor_uvc_stream_stop(&stream) == 0);
	CHECK(allocations == first_allocations);

	/* Standby keeps the streaming alternate setting and UVC setup: no clear, commit or alt set. */
	CHECK(rift_sensor_uvc_stream_start(&stream, 5, frame_cb, NULL) == 0);
	CHECK(first_image_counted());
	int sets = alt_sets, clears = alt_clears, commits = commit_set_calls;
	for (int cycle = 1; cycle <= 100; cycle++) {
		stream.cur_frame = stream.free_frames[--stream.n_free_frames];
		rift_sensor_uvc_stream_pause(&stream);
		CHECK(!stream.video_running && stream.active_transfers == 0 && n_in_flight() == 0);
		CHECK(stream.cur_frame == NULL && stream.n_free_frames == 5 && !stream.needs_recommit);
		CHECK(rift_sensor_uvc_stream_resume(&stream) == 0);
		CHECK(stream.video_running && stream.active_transfers == N_TRANSFERS && n_in_flight() == N_TRANSFERS);
		CHECK(!first_image_counted());
	}
	CHECK(alt_sets == sets && alt_clears == clears && commit_set_calls == commits);
	CHECK(allocations == first_allocations);
	/* resuming a running stream is refused */
	CHECK(rift_sensor_uvc_stream_resume(&stream) == -EBUSY);
	/* standby, then suspended: only the alternate setting is left to clear */
	rift_sensor_uvc_stream_pause(&stream);
	int cancelled = cancels;
	CHECK(rift_sensor_uvc_stream_stop(&stream) == 0);
	CHECK(cancels == cancelled && alt_clears == clears + 1 && stream.needs_recommit);
	/* a suspended stream cannot resume in place; a start recommits it */
	CHECK(rift_sensor_uvc_stream_resume(&stream) == -EBUSY && n_in_flight() == 0);
	CHECK(rift_sensor_uvc_stream_start(&stream, 5, frame_cb, NULL) == 0);
	CHECK(commit_set_calls == commits + 1 && alt_sets == sets + 1);
	/* a resume whose submission fails leaves the rest for the stop that follows */
	rift_sensor_uvc_stream_pause(&stream);
	submits = 0;
	fail_submit_at = 1;
	CHECK(rift_sensor_uvc_stream_resume(&stream) == LIBUSB_ERROR_IO && n_in_flight() == 1);
	fail_submit_at = -1;
	CHECK(rift_sensor_uvc_stream_stop(&stream) == 0);
	CHECK(n_in_flight() == 0 && stream.active_transfers == 0 && stream.needs_recommit);

	/* Our transfers are not libusb's to free. */
	for (int i = 0; i < N_TRANSFERS; i++)
		stream.transfer[i] = NULL;
	CHECK(rift_sensor_uvc_stream_clear(&stream) == 0);
	CHECK(!stream.alloced_frames && !stream.free_frames && !stream.transfer);
	puts("test_uvc_suspend ok");
	return 0;
}
