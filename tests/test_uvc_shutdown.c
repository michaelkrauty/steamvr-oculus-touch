// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 michaelkrauty

/* Exercise real callbacks, retry maintenance and stop with libusb's callback
 * lock contract. No USB devices are opened. Every failed completion must return,
 * even when no sibling transfer remains, so a peer can stop independently. */
#include <fcntl.h>
#include <pthread.h>
#include <stdatomic.h>
#include <time.h>
#include <unistd.h>

#include "sensor/uvc.c"
#include "test_util.h"

int esp570_setup_unknown_3(libusb_device_handle *devh) { (void)devh; return 0; }
int rift_sensor_esp770u_init_regs(libusb_device_handle *devh) { (void)devh; return 0; }
int rift_sensor_esp770u_init_jpeg(libusb_device_handle *devh) { (void)devh; return 0; }

static pthread_mutex_t waiters = PTHREAD_MUTEX_INITIALIZER;
static atomic_int submissions;
static atomic_bool submit_ok;
static int alt_result, alt_errno, submit_errno, clear_result, clears;
static bool alt_logging;
static int submit_error = LIBUSB_ERROR_IO;
static struct rift_sensor_uvc_stream stream;
static struct libusb_transfer transfers[6];
static struct libusb_transfer *tracked_transfers;
static int successful_submits[6];
/* A stream whose stop begins while a completion is resubmitting. */
static struct rift_sensor_uvc_stream *stop_during_submit;

int LIBUSB_CALL libusb_submit_transfer(struct libusb_transfer *transfer)
{
	atomic_fetch_add(&submissions, 1);
	if (stop_during_submit)
		rift_sensor_uvc_stream_request_stop(stop_during_submit);
	if (!submit_ok) {
		errno = submit_errno;
		return submit_error;
	}
	if (tracked_transfers) {
		int i;
		for (i = 0; i < 6 && transfer != &tracked_transfers[i]; i++) {}
		CHECK(i < 6);
		successful_submits[i]++;
	}
	return 0;
}

int LIBUSB_CALL libusb_set_interface_alt_setting(libusb_device_handle *dev, int interface, int alt)
{
	(void)dev;
	CHECK(interface == 1 && (alt == 0 || alt == 1));
	if (alt != 0) {
		if (alt_errno >= 0) errno = alt_errno;
		/* Model libusb's log output replacing an ioctl error before returning. */
		if (alt_logging) errno = ENOSPC;
		return alt_result;
	}
	clears++;
	return clear_result;
}

void LIBUSB_CALL libusb_lock_event_waiters(libusb_context *ctx)
{
	(void)ctx;
	struct timespec deadline;
	CHECK(clock_gettime(CLOCK_REALTIME, &deadline) == 0);
	deadline.tv_sec += 2;
	/* A callback may not hold this lock indefinitely waiting for its own stop. */
	CHECK(pthread_mutex_timedlock(&waiters, &deadline) == 0);
}

void LIBUSB_CALL libusb_unlock_event_waiters(libusb_context *ctx)
{
	(void)ctx;
	CHECK(pthread_mutex_unlock(&waiters) == 0);
}

int LIBUSB_CALL libusb_wait_for_event(libusb_context *ctx, struct timeval *tv)
{
	(void)ctx;
	(void)tv;
	CHECK(false); /* the callback must retire its last transfer before unlocking */
	return 0;
}

void ohmd_lock_mutex(ohmd_mutex *mutex) { CHECK(mutex == (void *)1); }
void ohmd_unlock_mutex(ohmd_mutex *mutex) { CHECK(mutex == (void *)1); }
void ohmd_destroy_mutex(ohmd_mutex *mutex) { CHECK(mutex == (void *)1); }

void ohmd_sleep(double seconds)
{
	(void)seconds;
	struct timespec delay = {0, 500000};
	nanosleep(&delay, NULL);
}

static void *complete_transfers(void *unused)
{
	(void)unused;
	for (int i = 0; i < 6; i++) {
		CHECK(pthread_mutex_lock(&waiters) == 0);
		iso_transfer_cb(&transfers[i]);
		CHECK(pthread_mutex_unlock(&waiters) == 0);
	}
	return NULL;
}

/* The engine's log goes to stdout in this unity build. A pipe holds these few lines. */
static int log_pipe[2] = {-1, -1}, saved_stdout = -1;
static char log_text[4096];

static void capture_log(void)
{
	fflush(stdout);
	CHECK(pipe(log_pipe) == 0);
	CHECK(fcntl(log_pipe[0], F_SETFL, O_NONBLOCK) == 0);
	saved_stdout = dup(1);
	CHECK(saved_stdout >= 0 && dup2(log_pipe[1], 1) == 1);
}

/* Returns everything logged since capture_log, and keeps capturing. */
static const char *captured_log(void)
{
	fflush(stdout);
	size_t used = strlen(log_text);
	ssize_t n;
	while ((n = read(log_pipe[0], log_text + used, sizeof log_text - 1 - used)) > 0)
		used += (size_t)n;
	log_text[used] = 0;
	return log_text;
}

static void end_capture(void)
{
	captured_log();
	CHECK(dup2(saved_stdout, 1) == 1);
	close(saved_stdout);
	close(log_pipe[0]);
	close(log_pipe[1]);
	fputs(log_text, stdout);
	log_text[0] = 0;
}

static int count_lines(const char *text, const char *needle)
{
	int n = 0;
	for (const char *at = text; (at = strstr(at, needle)) != NULL; at += strlen(needle))
		n++;
	return n;
}

static int allocation_count, fail_allocation;
void *ohmd_allocfn(ohmd_context *ctx, const char *message, size_t n)
{
    (void)ctx; (void)message;
    if (++allocation_count == fail_allocation) return NULL;
    return calloc(1, n);
}
static void outstanding_frame_lifetime(void)
{
    struct rift_sensor_uvc_stream s = {0};
    s.alt_setting = 1; s.frame_size = 16;
    allocation_count = fail_allocation = 0;
    CHECK(rift_sensor_uvc_stream_start(&s, 5, NULL, NULL) == 0);
    CHECK(rift_sensor_uvc_stream_stop(&s) == 0);
    CHECK(s.alloced_frames != NULL && s.n_alloced_frames == 5);
    /* An analyser may still access and return this frame after transfers stop. */
    s.frames_lock = (void *)1;
    ohmd_video_frame *frame = s.free_frames[--s.n_free_frames];
    frame->data[0] = 42;
    rift_sensor_uvc_stream_release_frame(frame, &s);
    CHECK(s.n_free_frames == 5);
    CHECK(rift_sensor_uvc_stream_clear(&s) == 0);
    CHECK(s.alloced_frames == NULL && s.n_alloced_frames == 0);
}

static void startup_allocation_failures(void)
{
    for (int fail = 1; fail <= 12; fail++) {
        struct rift_sensor_uvc_stream s = {0};
        s.alt_setting = 1; s.frame_size = 16;
        allocation_count = 0; fail_allocation = fail;
        CHECK(rift_sensor_uvc_stream_start(&s, 5, NULL, NULL) == -ENOMEM);
        CHECK(s.start_status.error_kind == OHMD_CV1TOUCH_STREAM_ERROR_LIKELY_USB_MEMORY);
        CHECK(s.start_status.error_code == LIBUSB_ERROR_NO_MEM && s.start_status.os_error == ENOMEM);
        CHECK(!s.video_running && s.active_transfers == 0);
        CHECK(rift_sensor_uvc_stream_clear(&s) == 0);
        CHECK(!s.alloced_frames && !s.free_frames);
        CHECK(s.n_alloced_frames == 0 && s.active_transfers == 0);
    }
}

static void startup_error_diagnostics(void)
{
	struct rift_sensor_uvc_stream s = {0};
	s.alt_setting = 1;
	alt_result = LIBUSB_ERROR_OTHER;
	/* Quiet and logging-enabled system libraries get the same qualified
	 * result. Even EIO followed by logging's ENOSPC must never claim proof. */
	for (int logging = 0; logging < 2; logging++) {
		alt_logging = logging;
		alt_errno = ENOSPC;
		CHECK(rift_sensor_uvc_stream_start(&s, 5, NULL, NULL) == LIBUSB_ERROR_OTHER);
		CHECK(s.start_status.error_kind == OHMD_CV1TOUCH_STREAM_ERROR_LIKELY_USB_BANDWIDTH);
		CHECK(s.start_status.error_code == LIBUSB_ERROR_OTHER && s.start_status.os_error == ENOSPC);
		CHECK(s.start_status.alt_setting == 0);
		alt_errno = EIO;
		CHECK(rift_sensor_uvc_stream_start(&s, 5, NULL, NULL) == LIBUSB_ERROR_OTHER);
		CHECK(s.start_status.error_kind == (logging ? OHMD_CV1TOUCH_STREAM_ERROR_LIKELY_USB_BANDWIDTH : OHMD_CV1TOUCH_STREAM_ERROR_OTHER));
		CHECK(s.start_status.os_error == (logging ? ENOSPC : EIO));
	}
	alt_logging = false;
	alt_errno = EACCES;
	CHECK(rift_sensor_uvc_stream_start(&s, 5, NULL, NULL) == LIBUSB_ERROR_OTHER);
	CHECK(s.start_status.error_kind == OHMD_CV1TOUCH_STREAM_ERROR_OTHER);
	CHECK(s.start_status.os_error == EACCES);
	/* An error which supplies no errno must not inherit a preceding ENOSPC. */
	errno = ENOSPC;
	alt_errno = -1;
	CHECK(rift_sensor_uvc_stream_start(&s, 5, NULL, NULL) == LIBUSB_ERROR_OTHER);
	CHECK(s.start_status.error_kind == OHMD_CV1TOUCH_STREAM_ERROR_OTHER);
	CHECK(s.start_status.os_error == 0);
	alt_result = alt_errno = 0;
}

static void startup_submission_failures(void)
{
	/* usbfs can reject the first iso URB for bandwidth after the alternate
	 * setting succeeded. Exercise the real start/stop path, not the helper. */
	for (int attempt = 0; attempt < 3; attempt++) {
		const int errors[] = {ENOSPC, EACCES, 0};
		struct rift_sensor_uvc_stream s = {0};
		s.alt_setting = 1; s.frame_size = 16;
		s.num_transfers = 1;
		s.transfer = calloc(1, sizeof *s.transfer);
		CHECK(s.transfer != NULL);
		s.transfer[0] = libusb_alloc_transfer(0);
		CHECK(s.transfer[0] != NULL);
		allocation_count = fail_allocation = 0;
		submit_ok = false;
		submit_errno = errors[attempt];
		CHECK(rift_sensor_uvc_stream_start(&s, 5, NULL, NULL) == LIBUSB_ERROR_IO);
		CHECK(s.start_status.error_kind == (attempt == 0
			? OHMD_CV1TOUCH_STREAM_ERROR_LIKELY_USB_BANDWIDTH
			: OHMD_CV1TOUCH_STREAM_ERROR_OTHER));
		CHECK(s.start_status.error_code == LIBUSB_ERROR_IO);
		CHECK(s.start_status.os_error == errors[attempt] && s.start_status.alt_setting == 0);
		CHECK(!s.video_running && s.active_transfers == 0);
		CHECK(rift_sensor_uvc_stream_clear(&s) == 0);
		CHECK(!s.alloced_frames && !s.free_frames && !s.transfer);
	}
	submit_errno = 0;
	submit_ok = true;
}

static void device_gone_is_retained_only_for_no_device(void)
{
    uint32_t gone = 0;
    struct libusb_transfer *parked[1];
    struct rift_sensor_uvc_stream s = {0};
    s.device_gone = &gone;
    s.parked = parked;
    s.video_running = true;
    struct libusb_transfer t = {0};
    t.user_data = &s;
    s.active_transfers = 1;
    t.status = LIBUSB_TRANSFER_ERROR;
    iso_transfer_cb(&t);
    CHECK(gone == 0 && s.active_transfers == 0);
    /* Independent synthetic completions reuse t; discard its previous queue entry. */
    s.n_parked = 0;
    s.active_transfers = 1;
    t.status = LIBUSB_TRANSFER_NO_DEVICE;
    iso_transfer_cb(&t);
    CHECK(gone == 1 && s.active_transfers == 0);
    /* Later cancellations must not clear the retained evidence. */
    s.active_transfers = 1;
    t.status = LIBUSB_TRANSFER_CANCELLED;
    iso_transfer_cb(&t);
    CHECK(gone == 1);
    gone = 0;
    submit_ok = false;
    submit_error = LIBUSB_ERROR_NO_DEVICE;
    t.status = LIBUSB_TRANSFER_COMPLETED;
    s.active_transfers = 1;
    iso_transfer_cb(&t);
    CHECK(gone == 1 && s.active_transfers == 0 && s.n_parked == 0);
    gone = 0;
    s.parked[0] = &t;
    s.n_parked = 1;
    resubmit_parked(&s);
    CHECK(gone == 1 && s.n_parked == 0 && s.active_transfers == 0);
    gone = 0;
    submit_error = LIBUSB_ERROR_IO;
    s.parked[0] = &t;
    s.n_parked = 1;
    resubmit_parked(&s);
    CHECK(gone == 0 && s.n_parked == 1);
}

/* Stopping a stream makes two USB calls fail on purpose. A stop clears the alternate setting
 * and so removes the endpoint that a completion running meanwhile resubmits to (libusb:
 * LIBUSB_ERROR_IO). A sensor unplugged while open has no alternate setting left to clear:
 * when its transfers reported it gone the stop does not try, and otherwise libusb says
 * NO_DEVICE and leaves errno as it was. Neither is a failure worth a warning; a real one
 * still is. */
static void expected_stop_failures_are_quiet(void)
{
	struct libusb_transfer *parked[1];
	struct rift_sensor_uvc_stream s = {0};
	struct libusb_transfer t = {0};
	s.parked = parked;
	t.user_data = &s;
	t.status = LIBUSB_TRANSFER_COMPLETED;
	submit_ok = false;
	submit_error = LIBUSB_ERROR_IO;
	capture_log();
	/* Streaming: the failed submission is parked for a retry and reported. */
	s.video_running = true;
	s.active_transfers = 1;
	iso_transfer_cb(&t);
	CHECK(s.n_parked == 1 && s.active_transfers == 0);
	CHECK(count_lines(captured_log(), "[WW] Parked USB xfer: LIBUSB_ERROR_IO") == 1);
	/* Stopped while the completion ran: nothing to retry or report. */
	s.n_parked = 0;
	s.active_transfers = 1;
	stop_during_submit = &s;
	iso_transfer_cb(&t);
	stop_during_submit = NULL;
	CHECK(!s.video_running && s.n_parked == 0 && s.active_transfers == 0);
	CHECK(count_lines(captured_log(), "[WW]") == 1);
	errno = EINVAL;
	clear_result = LIBUSB_ERROR_NO_DEVICE;
	CHECK(rift_sensor_uvc_stream_stop(&s) == 0);
	CHECK(count_lines(captured_log(), "[WW]") == 1);
	/* Its transfers reported it gone, as on Windows, where clearing may fail otherwise. */
	uint32_t gone = 1;
	s.device_gone = &gone;
	clear_result = LIBUSB_ERROR_IO;
	clears = 0;
	CHECK(rift_sensor_uvc_stream_stop(&s) == 0);
	CHECK(clears == 0 && count_lines(captured_log(), "[WW]") == 1);
	gone = 0;
	CHECK(rift_sensor_uvc_stream_stop(&s) == 0);
	CHECK(clears == 1);
	CHECK(count_lines(captured_log(), "[WW] Failed to clear USB alt setting to 0 for sensor: LIBUSB_ERROR_IO") == 1);
	CHECK(count_lines(captured_log(), "[WW]") == 2);
	end_capture();
	clear_result = 0;
	submit_ok = true;
}

/* A completed libusb transfer is no longer in flight. Recoverable completion
 * errors must retain ownership in the maintenance queue, not just decrement
 * active_transfers. Run each status separately so every fail-before is visible. */
static void completion_error_recovery(enum libusb_transfer_status status)
{
	uint32_t gone = 0;
	struct libusb_transfer t[6] = {0};
	struct libusb_transfer *parked[6] = {0};
	struct rift_sensor_uvc_stream s = {0};
	s.video_running = true;
	s.active_transfers = s.num_transfers = 6;
	s.parked = parked;
	s.device_gone = &gone;
	submit_ok = true;
	atomic_store(&submissions, 0);
	tracked_transfers = t;
	memset(successful_submits, 0, sizeof successful_submits);
	bool retained = true;
	for (int i = 0; i < 6; i++) {
		t[i].user_data = &s;
		t[i].status = status;
		CHECK(pthread_mutex_lock(&waiters) == 0);
		iso_transfer_cb(&t[i]);
		CHECK(pthread_mutex_unlock(&waiters) == 0);
		CHECK(s.active_transfers == 5 - i);
		/* One ownership transition, no immediate resubmit or callback retry loop. */
		retained = retained && s.n_parked == i + 1 && parked[i] == &t[i];
		CHECK(atomic_load(&submissions) == 0);
	}
	printf("completion status=%d: running=%d active=%d parked=%d gone=%u submits=%d\n",
		status, s.video_running, s.active_transfers, s.n_parked, gone,
		atomic_load(&submissions));
	/* Maintenance is intentionally invoked with zero in-flight transfers. */
	rift_sensor_uvc_stream_retry(&s, 1);
	rift_sensor_uvc_stream_retry(&s, 10000001);
	printf("after maintenance: running=%d active=%d parked=%d gone=%u submits=%d\n",
		s.video_running, s.active_transfers, s.n_parked, gone,
		atomic_load(&submissions));
	fflush(stdout);
	CHECK(retained);
	CHECK(s.video_running && !gone && s.active_transfers == 6 && !s.n_parked);
	CHECK(atomic_load(&submissions) == 6);
	for (int i = 0; i < 6; i++)
		CHECK(successful_submits[i] == 1);

	/* A persistent submit failure must remain bounded even if every completion
	 * failed. No callback loop; one failed submit per maintenance interval. */
	for (int i = 0; i < 6; i++) {
		CHECK(pthread_mutex_lock(&waiters) == 0);
		iso_transfer_cb(&t[i]);
		CHECK(pthread_mutex_unlock(&waiters) == 0);
	}
	CHECK(s.active_transfers == 0 && s.n_parked == 6);
	for (int i = 0; i < 6; i++)
		CHECK(parked[i] == &t[i]);
	submit_ok = false;
	submit_error = LIBUSB_ERROR_IO;
	for (int interval = 0; interval < 3; interval++) {
		uint64_t now = 20000001 + interval * 10000000;
		rift_sensor_uvc_stream_retry(&s, now);
		CHECK(atomic_load(&submissions) == 7 + interval);
		CHECK(s.n_parked == 6 && s.active_transfers == 0);
		for (uint64_t offset = 1; offset < 10000000; offset += 1000000)
			rift_sensor_uvc_stream_retry(&s, now + offset);
		CHECK(atomic_load(&submissions) == 7 + interval);
	}
	submit_ok = true;
	rift_sensor_uvc_stream_retry(&s, 50000001);
	CHECK(s.active_transfers == 6 && s.n_parked == 0);
	CHECK(atomic_load(&submissions) == 15);
	for (int i = 0; i < 6; i++)
		CHECK(successful_submits[i] == 2);

	/* Successful retry followed by another error must park again, not spin.
	 * Stop with all transfers parked: maintenance must not resurrect them. */
	CHECK(pthread_mutex_lock(&waiters) == 0);
	for (int i = 0; i < 6; i++)
		iso_transfer_cb(&t[i]);
	CHECK(pthread_mutex_unlock(&waiters) == 0);
	CHECK(s.active_transfers == 0 && s.n_parked == 6);
	rift_sensor_uvc_stream_retry(&s, 50000002);
	CHECK(atomic_load(&submissions) == 15);
	rift_sensor_uvc_stream_request_stop(&s);
	CHECK(rift_sensor_uvc_stream_stop(&s) == 0);
	rift_sensor_uvc_stream_retry(&s, 60000001);
	CHECK(s.active_transfers == 0 && s.n_parked == 6);
	CHECK(atomic_load(&submissions) == 15);
	tracked_transfers = NULL;
}

static void terminal_completion_controls(void)
{
	for (int running = 0; running <= 1; running++) {
		for (int status = LIBUSB_TRANSFER_COMPLETED; status <= LIBUSB_TRANSFER_OVERFLOW; status++) {
			if (running && status != LIBUSB_TRANSFER_CANCELLED && status != LIBUSB_TRANSFER_NO_DEVICE)
				continue;
			uint32_t gone = 0;
			struct libusb_transfer *parked[1] = {0};
			struct rift_sensor_uvc_stream s = {0};
			struct libusb_transfer t = {0};
			s.video_running = running;
			s.active_transfers = 1;
			s.parked = parked;
			s.device_gone = &gone;
			t.user_data = &s;
			t.status = status;
			atomic_store(&submissions, 0);
			CHECK(pthread_mutex_lock(&waiters) == 0);
			iso_transfer_cb(&t);
			CHECK(pthread_mutex_unlock(&waiters) == 0);
			rift_sensor_uvc_stream_retry(&s, 1);
			CHECK(!s.active_transfers && !s.n_parked && !atomic_load(&submissions));
			CHECK(gone == (status == LIBUSB_TRANSFER_NO_DEVICE));
		}
	}
	puts("terminal/stopped completion controls: ok");
}

int main(int argc, char **argv)
{
	alarm(5);
	if (argc == 2) {
		const char *names[] = {"completion-error", "completion-timeout", "completion-stall", "completion-overflow"};
		const enum libusb_transfer_status statuses[] = {LIBUSB_TRANSFER_ERROR,
			LIBUSB_TRANSFER_TIMED_OUT, LIBUSB_TRANSFER_STALL, LIBUSB_TRANSFER_OVERFLOW};
		if (!strcmp(argv[1], "completion-controls")) {
			terminal_completion_controls();
			return 0;
		}
		for (int i = 0; i < 4; i++) {
			if (!strcmp(argv[1], names[i])) {
				completion_error_recovery(statuses[i]);
				return 0;
			}
		}
		CHECK(false);
	}
	struct libusb_transfer *parked[6];
	stream.video_running = true;
	stream.active_transfers = 6;
	stream.parked = parked;
	for (int i = 0; i < 6; i++) {
		transfers[i].user_data = &stream;
		transfers[i].status = LIBUSB_TRANSFER_COMPLETED;
	}
	pthread_t worker;
	CHECK(pthread_create(&worker, NULL, complete_transfers, NULL) == 0);
	while (atomic_load(&submissions) < 6)
		ohmd_sleep(0.0005);
	/* An earlier sensor is torn down while its peer owns the callback lock.
	 * This also models cleanup after an individual sensor fails startup. */
	struct rift_sensor_uvc_stream earlier = {0};
	earlier.video_running = true;
	CHECK(rift_sensor_uvc_stream_stop(&earlier) == 0);
	CHECK(pthread_join(worker, NULL) == 0);
	CHECK(stream.video_running && stream.active_transfers == 0);
	CHECK(stream.n_parked == 6);

	/* Persistent failure attempts only once per maintenance interval. */
	rift_sensor_uvc_stream_retry(&stream, 1);
	CHECK(atomic_load(&submissions) == 7);
	rift_sensor_uvc_stream_retry(&stream, 2);
	CHECK(atomic_load(&submissions) == 7);
	CHECK(stream.n_parked == 6 && stream.active_transfers == 0);
	/* Once the transport recovers, all parked transfers resume without a
	 * callback, a new frame, or a daemon/device reopen. */
	submit_ok = true;
	rift_sensor_uvc_stream_retry(&stream, 10000001);
	CHECK(atomic_load(&submissions) == 13);
	CHECK(stream.n_parked == 0 && stream.active_transfers == 6);

	/* Two-phase stop first publishes flags without waiting on USB locks. */
	CHECK(pthread_mutex_lock(&waiters) == 0);
	rift_sensor_uvc_stream_request_stop(&earlier);
	rift_sensor_uvc_stream_request_stop(&stream);
	CHECK(!earlier.video_running && !stream.video_running);
	for (int i = 0; i < 6; i++)
		iso_transfer_cb(&transfers[i]);
	CHECK(pthread_mutex_unlock(&waiters) == 0);
	CHECK(rift_sensor_uvc_stream_stop(&stream) == 0);
	rift_sensor_uvc_stream_retry(&stream, 20000001);
	CHECK(atomic_load(&submissions) == 13);
	CHECK(stream.active_transfers == 0);
	outstanding_frame_lifetime();
	startup_allocation_failures();
	startup_error_diagnostics();
	struct rift_sensor_uvc_stream classification = {0};
	stream_start_failed(&classification, LIBUSB_ERROR_NO_MEM, 0);
	CHECK(classification.start_status.error_kind == OHMD_CV1TOUCH_STREAM_ERROR_LIKELY_USB_MEMORY);
	stream_start_failed(&classification, LIBUSB_ERROR_NOT_SUPPORTED, 0);
	CHECK(classification.start_status.error_kind == OHMD_CV1TOUCH_STREAM_ERROR_OTHER);
#ifdef __linux__
	stream_start_failed(&classification, LIBUSB_ERROR_OTHER, ENOMEM);
	CHECK(classification.start_status.error_kind == OHMD_CV1TOUCH_STREAM_ERROR_LIKELY_USB_MEMORY);
	stream_start_failed(&classification, LIBUSB_ERROR_OTHER, ENOSPC);
	CHECK(classification.start_status.error_kind == OHMD_CV1TOUCH_STREAM_ERROR_LIKELY_USB_BANDWIDTH);
#endif
	startup_submission_failures();
	device_gone_is_retained_only_for_no_device();
	expected_stop_failures_are_quiet();
	alarm(0);
	puts("test_uvc_shutdown: ok");
	return 0;
}
