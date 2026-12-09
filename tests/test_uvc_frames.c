// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 michaelkrauty

/* Real UVC assembly, pooled-buffer reuse and blob extraction; no device is opened. */
#include <fcntl.h>
#include <unistd.h>
#include "sensor/uvc.c"
#include "rift-sensor-blobwatch.c"
#include "rift-sensor-flicker.c"
#include "test_util.h"

int esp570_setup_unknown_3(libusb_device_handle *devh) { (void)devh; return 0; }
int rift_sensor_esp770u_init_regs(libusb_device_handle *devh) { (void)devh; return 0; }
int rift_sensor_esp770u_init_jpeg(libusb_device_handle *devh) { (void)devh; return 0; }

#define WIDTH 128
#define HEIGHT 128
#define FRAME_BYTES (WIDTH * HEIGHT)
static rift_sensor_uvc_stream stream;
static unsigned char image[FRAME_BYTES];
static int callbacks, last_bytes, last_blobs, packet_number, delivered_packet;
static uint64_t submitted_ns, delivered_ns, first_pixel_ns;
static uint64_t captured_start_ts[8];
static ohmd_video_frame *held_frame;
static bool retain_frame;

struct dev_mem_slot {
    unsigned char *ptr;
    size_t len;
};

static struct dev_mem_slot dev_mem_slots[64];
static size_t dev_mem_live_count, dev_mem_live_bytes, dev_mem_peak_bytes;
static size_t dev_mem_budget_bytes = SIZE_MAX;
static size_t dev_mem_max_single_bytes = SIZE_MAX;
static size_t dev_mem_fail_size;
static int dev_mem_fail_after = -1;
static int dev_mem_size_hits;
static int dev_mem_alloc_calls, dev_mem_free_calls;

static void reset_dev_mem(size_t budget_bytes, size_t max_single_bytes,
                          size_t fail_size, int fail_after)
{
    CHECK(dev_mem_live_count == 0 && dev_mem_live_bytes == 0);
    memset(dev_mem_slots, 0, sizeof dev_mem_slots);
    dev_mem_live_count = dev_mem_live_bytes = dev_mem_peak_bytes = 0;
    dev_mem_budget_bytes = budget_bytes;
    dev_mem_max_single_bytes = max_single_bytes;
    dev_mem_fail_size = fail_size;
    dev_mem_fail_after = fail_after;
    dev_mem_size_hits = 0;
    dev_mem_alloc_calls = dev_mem_free_calls = 0;
}

unsigned char *LIBUSB_CALL libusb_dev_mem_alloc(libusb_device_handle *dev, size_t length)
{
    (void)dev;
    dev_mem_alloc_calls++;
    if (length > dev_mem_max_single_bytes)
        return NULL;
    if (dev_mem_fail_after >= 0 && length == dev_mem_fail_size) {
        if (dev_mem_size_hits >= dev_mem_fail_after)
            return NULL;
        dev_mem_size_hits++;
    }
    if (length > dev_mem_budget_bytes || dev_mem_live_bytes > dev_mem_budget_bytes - length)
        return NULL;
    unsigned char *buf = malloc(length);
    CHECK(buf != NULL);
    size_t slot = 0;
    while (slot < 64 && dev_mem_slots[slot].ptr != NULL)
        slot++;
    CHECK(slot < 64);
    dev_mem_slots[slot].ptr = buf;
    dev_mem_slots[slot].len = length;
    dev_mem_live_count++;
    dev_mem_live_bytes += length;
    if (dev_mem_live_bytes > dev_mem_peak_bytes)
        dev_mem_peak_bytes = dev_mem_live_bytes;
    return buf;
}

int LIBUSB_CALL libusb_dev_mem_free(libusb_device_handle *dev, unsigned char *buffer, size_t length)
{
    (void)dev;
    dev_mem_free_calls++;
    size_t slot = 0;
    while (slot < 64 && dev_mem_slots[slot].ptr != buffer)
        slot++;
    CHECK(slot < 64 && dev_mem_slots[slot].len == length);
    dev_mem_slots[slot].ptr = NULL;
    dev_mem_slots[slot].len = 0;
    dev_mem_live_count--;
    dev_mem_live_bytes -= length;
    free(buffer);
    return 0;
}

void *ohmd_allocfn(ohmd_context *ctx, const char *message, size_t size)
{ (void)ctx; (void)message; return calloc(1, size); }
void ohmd_lock_mutex(ohmd_mutex *mutex) { CHECK(mutex == (void *)1); }
void ohmd_unlock_mutex(ohmd_mutex *mutex) { CHECK(mutex == (void *)1); }
void ohmd_destroy_mutex(ohmd_mutex *mutex) { CHECK(mutex == (void *)1); }
int LIBUSB_CALL libusb_set_interface_alt_setting(libusb_device_handle *dev, int iface, int alt)
{ (void)dev; CHECK(iface == 1 && (alt == 0 || alt == 2)); return 0; }
int LIBUSB_CALL libusb_submit_transfer(struct libusb_transfer *transfer)
{ CHECK(transfer != NULL); return 0; }
void LIBUSB_CALL libusb_lock_event_waiters(libusb_context *ctx) { (void)ctx; }
void LIBUSB_CALL libusb_unlock_event_waiters(libusb_context *ctx) { (void)ctx; }
int LIBUSB_CALL libusb_wait_for_event(libusb_context *ctx, struct timeval *timeout)
{ (void)ctx; (void)timeout; CHECK(false); return -1; }

/* The engine's log goes to stdout in this unity build. A pipe holds these few lines. */
static int log_pipe[2] = {-1, -1}, saved_stdout = -1;
static char log_text[8192];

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

static uint64_t clock_ns(void)
{
    struct timespec now;
    CHECK(clock_gettime(CLOCK_MONOTONIC, &now) == 0);
    return (uint64_t)now.tv_sec * 1000000000 + now.tv_nsec;
}

static int count_blobs(unsigned char *data)
{
    blobwatch *bw = blobwatch_new(BLOB_THRESHOLD_CV1);
    CHECK(bw != NULL);
    blobservation *ob = NULL;
    blobwatch_process(bw, data, WIDTH, HEIGHT, 0, NULL, 0, &ob);
    CHECK(ob != NULL);
    int count = ob->num_blobs;
    blobwatch_release_observation(bw, ob);
    blobwatch_free(bw);
    return count;
}

static void captured(rift_sensor_uvc_stream *s, ohmd_video_frame *frame, void *user)
{
    (void)user;
    CHECK(s == &stream && frame->owner == s);
    delivered_ns = clock_ns();
    delivered_packet = packet_number;
    if (callbacks < 8)
        captured_start_ts[callbacks] = frame->start_ts;
    callbacks++;
    last_bytes = frame->data_size;
    last_blobs = frame->format == OHMD_VIDEO_FRAME_FORMAT_GRAY8 ? count_blobs(frame->data) : 0;
    if (retain_frame) held_frame = frame;
    else rift_sensor_uvc_stream_release_frame(frame, s);
}

static void feed(unsigned fid, uint32_t pts, unsigned flags, const unsigned char *data, size_t size)
{
    unsigned char packet[FRAME_BYTES + 12] = {12, 0};
    CHECK(size <= FRAME_BYTES);
    packet[1] = 0x8c | fid | flags;
    for (int i = 0; i < 4; i++) packet[2 + i] = pts >> (8 * i);
    if (size) memcpy(packet + 12, data, size);
    packet_number++;
    submitted_ns = clock_ns();
    process_payload(&stream, packet, size + 12);
}

static void full(unsigned fid, uint32_t pts)
{
    int before = callbacks;
    for (int i = 0; i < FRAME_BYTES; i += 4096) {
        feed(fid, pts, 0, image + i, 4096);
        CHECK(callbacks == before + (i + 4096 == FRAME_BYTES));
    }
    CHECK(delivered_packet == packet_number);
    CHECK(last_bytes == FRAME_BYTES);
    CHECK(stream.n_free_frames == 1 && stream.cur_frame == NULL);
}

/* A complete raw image, then the separate 12-byte end header the sensor sends.
 * Exact size delivers on the completing payload packet. The end header adds nothing. */
static void full_eof(unsigned fid, uint32_t pts)
{
    int before = callbacks;
    for (int i = 0; i < FRAME_BYTES; i += 4096) {
        feed(fid, pts, 0, image + i, 4096);
        CHECK(callbacks == before + (i + 4096 == FRAME_BYTES));
    }
    CHECK(delivered_packet == packet_number);
    CHECK(last_bytes == FRAME_BYTES);
    CHECK(stream.n_free_frames == 1 && stream.cur_frame == NULL);
    uint32_t bad = stream.bad_packets, discards = stream.n_discards;
    feed(fid, pts, 2, NULL, 0);
    CHECK(callbacks == before + 1 && delivered_packet != packet_number);
    CHECK(stream.bad_packets == bad && stream.n_discards == discards);
}

static void begin(void)
{
    memset(&stream, 0, sizeof stream);
    memset(image, 0, sizeof image);
    callbacks = packet_number = delivered_packet = 0;
    held_frame = NULL; retain_frame = false;
    stream.frame_size = FRAME_BYTES;
    stream.stride = stream.width = WIDTH;
    stream.height = HEIGHT;
    stream.format = OHMD_VIDEO_FRAME_FORMAT_GRAY8;
    stream.alt_setting = 2;
    stream.frames_lock = (void *)1;
    stream.skip_frame = true;
    CHECK(rift_sensor_uvc_stream_start(&stream, 1, captured, NULL) == 0);
}

static void start(void)
{
    begin();
    /* Observe an initial identity before the first trustworthy FID transition. */
    feed(0, 0, 0, NULL, 0);
}

static void finish(void)
{
    CHECK(stream.n_free_frames + (stream.cur_frame != NULL) == stream.n_alloced_frames);
    CHECK(rift_sensor_uvc_stream_stop(&stream) == 0);
    CHECK(rift_sensor_uvc_stream_clear(&stream) == 0);
    CHECK(!stream.free_frames && !stream.alloced_frames);
}

static void stale_tail(void)
{
    start();
    for (int y = 100; y < 106; y++) memset(image + y * WIDTH + 20, 200, 6);
    full(1, 1000);
    CHECK(last_blobs == 1);
    memset(image, 0, sizeof image);
    feed(0, 2000, 2, image, FRAME_BYTES / 2);
    int retained = count_blobs(stream.alloced_frames[0]->data);
    printf("stale tail: old spot still produces %d blob; short callbacks=%d, bytes=%d\n",
        retained, callbacks - 1, last_bytes);
    CHECK(retained == 1); /* Returning the real pooled buffer does not clear pixels. */
    CHECK(callbacks == 1); /* The short image must never be analysed. */
    full(1, 3000);
    CHECK(last_blobs == 0 && callbacks == 2);
    finish();
}

static void nearly_complete(void)
{
    start();
    feed(1, 1000, 2, image, FRAME_BYTES - 1);
    CHECK(callbacks == 0);
    full(0, 2000);
    finish();
}

static void header_only(void)
{
    start();
    feed(1, 1000, 0, NULL, 0);
    /* No pixels in the first frame: its header still advances the identity. */
    full(0, 2000);
    feed(0, 2000, 2, NULL, 0); /* A trailing header-only EOF is harmless. */
    CHECK(callbacks == 1);
    full(1, 3000);
    finish();
}

static void fid_changed_without_pts(void)
{
    start();
    feed(1, 1000, 0, image, 1024);
    feed(0, 1000, 0, image, FRAME_BYTES / 2);
    feed(0, 1000, 0, image, FRAME_BYTES / 2);
    CHECK(callbacks == 0);
    full(0, 2000);
    finish();
}

static void pts_changed_without_fid(void)
{
    start();
    feed(1, 1000, 0, image, FRAME_BYTES / 2);
    feed(1, 2000, 0, image, FRAME_BYTES / 2);
    CHECK(callbacks == 0);
    full(0, 3000);
    finish();
}

static void malformed_header(void)
{
    start();
    feed(1, 1000, 0, image, FRAME_BYTES / 2);
    unsigned char bad[12] = {3};
    process_payload(&stream, bad, sizeof bad);
    feed(1, 1000, 0, image, FRAME_BYTES / 2);
    CHECK(callbacks == 0);
    full(0, 2000);
    finish();
}

static void error_flag(void)
{
    start();
    feed(1, 1000, 0, image, FRAME_BYTES / 2);
    feed(1, 1000, 0x40, NULL, 0);
    feed(1, 1000, 0, image, FRAME_BYTES / 2);
    CHECK(callbacks == 0);
    full(0, 2000);
    finish();
}

static void opening_error(bool jpeg)
{
    start();
    full(1, 1000);
    if (jpeg) stream.format = OHMD_VIDEO_FRAME_FORMAT_JPEG;
    unsigned char encoded[] = {0xff, 0xd8, 0xff, 0xda, 0, 2, 0xff, 0xd9};
    feed(0, 2000, 0x40, NULL, 0); /* ERR belongs to the new image, not the delivered one. */
    feed(0, 2000, 2, jpeg ? encoded : image, jpeg ? sizeof encoded : FRAME_BYTES);
    CHECK(callbacks == 1 && stream.discards[UVC_DISCARD_CAMERA_ERROR] == 1);
    if (jpeg) {
        feed(1, 3000, 0, encoded, sizeof encoded);
        CHECK(callbacks == 2 && last_bytes == sizeof encoded);
    } else full(1, 3000);
    finish();
}

static void bad_traffic(bool after_rejection)
{
    start();
    stream.sensor_id = 3;
    capture_log();
    if (after_rejection) feed(1, 1000, 2, image, 100);
    unsigned char bad[12] = {3};
    for (int i = 0; i < 100; i++) process_payload(&stream, bad, sizeof bad);
    CHECK(stream.n_discards == (unsigned)after_rejection);
    CHECK(count_lines(captured_log(), "Sensor 3 video:") == 0);
    stream.discard_window_start = uvc_now(&stream) - UVC_DISCARD_REPORT_NS;
    process_payload(&stream, bad, sizeof bad);
    CHECK(count_lines(captured_log(), "Sensor 3 video:") == 1);
    CHECK(stream.n_discards == 0);
    if (after_rejection) CHECK(strstr(captured_log(), "discarded 1 damaged image"));
    for (int i = 0; i < 100; i++) process_payload(&stream, bad, sizeof bad);
    CHECK(count_lines(captured_log(), "Sensor 3 video:") == 1);
    stream.discard_window_start = uvc_now(&stream) - UVC_DISCARD_REPORT_NS;
    process_payload(&stream, bad, sizeof bad);
    CHECK(count_lines(captured_log(), "Sensor 3 video:") == 2 && stream.n_discards == 0);
    end_capture();
    finish();
}

/* Repeated raw overruns still report when no next boundary ever arrives. */
static void raw_overrun_report(void)
{
    start();
    stream.sensor_id = 3;
    capture_log();
    full(1, 1000);
    feed(1, 1000, 0, image, 1);
    CHECK(stream.reject_next_frame && stream.n_discards == 1);
    for (int i = 0; i < 100; i++) feed(1, 1000, 0, image, 1);
    CHECK(stream.n_discards == 1 && stream.discards[UVC_DISCARD_TOO_LONG] == 1);
    CHECK(count_lines(captured_log(), "Sensor 3 video:") == 0);
    stream.discard_window_start = uvc_now(&stream) - UVC_DISCARD_REPORT_NS;
    feed(1, 1000, 0, image, 1);
    CHECK(count_lines(captured_log(), "Sensor 3 video:") == 1);
    CHECK(strstr(captured_log(), "discarded 1 damaged image in the last 10 s (1 too long)"));
    CHECK(strstr(captured_log(), "101 more damaged packets while skipping images"));
    CHECK(stream.n_discards == 0 && stream.bad_packets == 0);
    for (int i = 0; i < 100; i++) feed(1, 1000, 0, image, 1);
    CHECK(count_lines(captured_log(), "Sensor 3 video:") == 1);
    CHECK(stream.n_discards == 0 && stream.bad_packets == 100 && callbacks == 1);
    feed(0, 2000, 0, image, FRAME_BYTES); /* Only the following image is tainted. */
    CHECK(callbacks == 1);
    full(1, 3000);
    CHECK(callbacks == 2 && count_lines(captured_log(), "Sensor 3 video:") == 1);
    end_capture();
    finish();
}

static void quality_counts(void)
{
    uint64_t rejected = UINT64_C(4294967295), other_rejected = 0;
    start();
    stream.frames_dropped = &rejected;
    feed(1, 1000, 2, image, 100);
    CHECK(rejected == UINT64_C(4294967296));
    for (int i = 0; i < 5; i++) feed(1, 1000, 0x40, NULL, 0);
    CHECK(rejected == UINT64_C(4294967296));
    full(0, 2000);
    for (int i = 0; i < 100; i++) feed(0, 2000, 0, image, 1);
    CHECK(rejected == UINT64_C(4294967297));
    stream.discard_window_start = uvc_now(&stream) - UVC_DISCARD_REPORT_NS;
    feed(0, 2000, 0, image, 1); /* Reporting clears only its window counters. */
    CHECK(rejected == UINT64_C(4294967297) && stream.n_discards == 0);
    feed(1, 3000, 0, image, FRAME_BYTES);
    CHECK(callbacks == 1 && rejected == UINT64_C(4294967297));
    full(0, 4000);
    struct rift_sensor_uvc_stream other = { .frames_dropped = &other_rejected };
    count_discard(&other, UVC_DISCARD_INCOMPLETE, true);
    CHECK(other_rejected == 1 && rejected == UINT64_C(4294967297));
    CHECK(rift_sensor_uvc_stream_stop(&stream) == 0);
    CHECK(rift_sensor_uvc_stream_clear(&stream) == 0);
    stream.frames_lock = (void *)1; /* Recreate the fixture lock after clear. */
    CHECK(rift_sensor_uvc_stream_start(&stream, 1, captured, NULL) == 0);
    CHECK(stream.frames_dropped == &rejected && rejected == UINT64_C(4294967297));
    finish();
}

static void truncated_header(void)
{
    const unsigned char header[12] = {12, 0x8d, 0xe8, 0x03};
    for (size_t n = 1; n < sizeof header; n++) {
        start();
        feed(1, 1000, 0, image, FRAME_BYTES / 2);
        unsigned char *bad = malloc(n);
        CHECK(bad != NULL);
        memcpy(bad, header, n); /* A plausible prefix, missing only its final bytes. */
        process_payload(&stream, bad, n);
        free(bad);
        CHECK(stream.discards[UVC_DISCARD_HEADER] == 1 && stream.n_discards == 1);
        feed(1, 1000, 0, image, FRAME_BYTES / 2);
        CHECK(callbacks == 0);
        full(0, 2000);
        finish();
    }
}


static void initial_boundary(void)
{
    start();
    /* The first observed image might already be missing its opening packets. */
    feed(0, 0, 0, image, FRAME_BYTES);
    CHECK(callbacks == 0);
    full(1, 1000);
    finish();
}

/* The first packet is left over from an earlier stream (frame ID 0, PTS A). The first
 * image reuses frame ID 0 with PTS B and is delivered; the next image, frame ID 1 and
 * PTS C, follows. Each image ends with a separate header-only end packet. */
static void startup_same_fid(void)
{
    begin();
    uint64_t dropped = 0;
    stream.frames_dropped = &dropped;
    feed(0, 1000, 0, image, FRAME_BYTES);
    CHECK(callbacks == 0 && stream.bad_packets == 0 && stream.n_discards == 0 && dropped == 0);
    for (int y = 100; y < 106; y++) memset(image + y * WIDTH + 20, 200, 6);
    full_eof(0, 2000);
    CHECK(callbacks == 1 && last_blobs == 1);
    CHECK(stream.bad_packets == 0 && stream.n_discards == 0 && dropped == 0);
    memset(image, 0, sizeof image);
    full_eof(1, 3000);
    CHECK(callbacks == 2 && last_blobs == 0 && last_bytes == FRAME_BYTES);
    CHECK(stream.bad_packets == 0 && stream.n_discards == 0 && dropped == 0);

    /* The same struct starts again with the relaxed rule armed, not left closed. */
    CHECK(rift_sensor_uvc_stream_stop(&stream) == 0);
    CHECK(rift_sensor_uvc_stream_clear(&stream) == 0);
    callbacks = packet_number = delivered_packet = 0;
    stream.frames_lock = (void *)1;
    CHECK(rift_sensor_uvc_stream_start(&stream, 1, captured, NULL) == 0);
    CHECK(stream.frames_dropped == &dropped && !stream.have_boundary);
    feed(0, 4000, 0, image, FRAME_BYTES);
    full_eof(0, 5000);
    CHECK(callbacks == 1 && stream.bad_packets == 0 && stream.n_discards == 0 && dropped == 0);
    finish();
}

/* Opening frame ID 1 and a first image with frame ID 0: both fields change, which
 * already started an image. That image is still delivered and nothing is counted. */
static void startup_new_fid(void)
{
    begin();
    uint64_t dropped = 0;
    stream.frames_dropped = &dropped;
    feed(1, 1000, 0, image, FRAME_BYTES);
    CHECK(callbacks == 0 && dropped == 0);
    for (int y = 100; y < 106; y++) memset(image + y * WIDTH + 20, 200, 6);
    full_eof(0, 2000);
    CHECK(callbacks == 1 && last_blobs == 1);
    CHECK(stream.bad_packets == 0 && stream.n_discards == 0 && dropped == 0);
    memset(image, 0, sizeof image);
    full_eof(1, 3000);
    CHECK(callbacks == 2 && last_blobs == 0 && last_bytes == FRAME_BYTES);
    CHECK(stream.bad_packets == 0 && stream.n_discards == 0 && dropped == 0);
    finish();
}

/* Packets that repeat the opening frame ID and timestamp are the leftover. A short
 * EOF and a payload longer than one image are still not delivered and not counted. */
static void startup_matching_tail(void)
{
    begin();
    uint64_t dropped = 0;
    stream.frames_dropped = &dropped;
    feed(0, 1000, 0, image, 4096);
    feed(0, 1000, 2, image, FRAME_BYTES / 2);
    CHECK(callbacks == 0 && stream.bad_packets == 0 && stream.n_discards == 0 && dropped == 0);
    unsigned char *packet = calloc(1, FRAME_BYTES + 1 + 12);
    CHECK(packet != NULL);
    packet[0] = 12;
    packet[1] = 0x8c;
    for (int i = 0; i < 4; i++) packet[2 + i] = (unsigned char)(1000 >> (8 * i));
    packet_number++;
    process_payload(&stream, packet, FRAME_BYTES + 1 + 12);
    free(packet);
    CHECK(callbacks == 0 && stream.bad_packets == 0 && stream.n_discards == 0 && dropped == 0);
    CHECK(stream.discards[UVC_DISCARD_TOO_LONG] == 0);
    CHECK(stream.discards[UVC_DISCARD_INCOMPLETE] == 0);
    full_eof(1, 2000);
    CHECK(callbacks == 1 && stream.bad_packets == 0 && stream.n_discards == 0 && dropped == 0);
    finish();
}

/* Before the first boundary a frame-ID change with the latched PTS is one damaged
 * packet, not a new image. The image that then arrives with a new PTS is kept. */
static void startup_fid_only(void)
{
    begin();
    uint64_t dropped = 0;
    stream.frames_dropped = &dropped;
    feed(0, 1000, 0, image, 4096);
    feed(1, 1000, 0, image, 4096);
    CHECK(callbacks == 0 && stream.bad_packets == 1 && stream.n_discards == 0 && dropped == 0);
    CHECK(stream.discards[UVC_DISCARD_SEQUENCE] == 0);
    full_eof(0, 2000);
    CHECK(callbacks == 1 && stream.bad_packets == 1 && stream.n_discards == 0 && dropped == 0);
    full_eof(1, 3000);
    CHECK(callbacks == 2 && stream.bad_packets == 1 && stream.n_discards == 0 && dropped == 0);
    finish();
}

/* The opening header carries no presentation time, so a same frame ID with a new
 * timestamp is not an image start. Each of its packets, including the end header,
 * counts as a damaged packet and nothing is delivered or dropped. The next frame
 * ID, with its own timestamp, is kept. Removing the have_pts gate delivers the
 * same-frame-ID image instead. */
static void startup_no_pts(void)
{
    begin();
    uint64_t dropped = 0;
    stream.frames_dropped = &dropped;
    unsigned char opening[12 + 4096] = {12, 0x88};
    packet_number++;
    process_payload(&stream, opening, sizeof opening);
    CHECK(callbacks == 0 && stream.bad_packets == 0 && stream.n_discards == 0 && dropped == 0);
    CHECK(stream.have_frame_id && !stream.have_pts && !stream.have_boundary && stream.skip_frame);

    uint32_t packets = 0;
    for (int i = 0; i < FRAME_BYTES; i += 4096) {
        feed(0, 1000, 0, image + i, 4096);
        packets++;
        CHECK(callbacks == 0);
    }
    feed(0, 1000, 2, NULL, 0);
    packets++;
    CHECK(callbacks == 0 && stream.bad_packets == packets && stream.n_discards == 0 && dropped == 0);
    CHECK(stream.discards[UVC_DISCARD_SEQUENCE] == 0);
    CHECK(stream.discards[UVC_DISCARD_INCOMPLETE] == 0);

    full_eof(1, 2000);
    CHECK(callbacks == 1 && last_bytes == FRAME_BYTES);
    CHECK(stream.bad_packets == packets && stream.n_discards == 0 && dropped == 0);
    finish();
}

static void overflow(void)
{
    start();
    feed(1, 1000, 0, image, FRAME_BYTES - 1);
    feed(1, 1000, 2, image, 2);
    CHECK(callbacks == 0 && stream.cur_frame != NULL);
    CHECK(stream.cur_frame->data_size == 0 && stream.n_free_frames == 0);
    full(0, 2000);
    finish();
}

static void trailing_data(void)
{
    start();
    full(1, 1000);
    feed(1, 1000, 2, image, 1);
    CHECK(callbacks == 1);
    feed(0, 2000, 2, image, FRAME_BYTES);
    CHECK(callbacks == 1); /* The boundary following an overrun is tainted too. */
    full(1, 3000);
    finish();
}

static void buffer_retention(void)
{
    start();
    retain_frame = true;
    feed(1, 1000, 0, image, FRAME_BYTES);
    CHECK(callbacks == 1 && held_frame != NULL && stream.n_free_frames == 0);
    CHECK(stream.cur_frame == NULL);
    feed(0, 2000, 0, image, 4096); /* No buffer: discard this whole candidate. */
    rift_sensor_uvc_stream_release_frame(held_frame, &stream);
    held_frame = NULL;
    retain_frame = false;
    feed(0, 2000, 2, image, FRAME_BYTES - 4096);
    CHECK(callbacks == 1 && stream.n_free_frames == 1);
    full(1, 3000);
    feed(0, 4000, 0, image, 4096);
    for (int i = 0; i < 20; i++) feed(0, 4000, 0x40, NULL, 0);
    CHECK(stream.cur_frame != NULL && stream.n_free_frames == 0);
    full(1, 5000);
    feed(0, 6000, 2, image, 100);
    CHECK(stream.cur_frame != NULL && stream.n_free_frames == 0);
    finish(); /* Clear also reclaims the assembler-owned buffer on a drop. */
}

static void packet_error(void)
{
    start();
    feed(1, 1000, 0, image, FRAME_BYTES / 2);
    struct libusb_transfer *transfer = libusb_alloc_transfer(1);
    CHECK(transfer != NULL);
    transfer->user_data = &stream;
    transfer->status = LIBUSB_TRANSFER_COMPLETED;
    transfer->num_iso_packets = 1;
    transfer->buffer = image;
    transfer->iso_packet_desc[0].status = LIBUSB_TRANSFER_ERROR;
    transfer->iso_packet_desc[0].actual_length = 0;
    stream.active_transfers = 1;
    iso_transfer_cb(transfer);
    feed(1, 1000, 0, image, FRAME_BYTES / 2);
    CHECK(callbacks == 0);
    transfer->status = LIBUSB_TRANSFER_CANCELLED;
    iso_transfer_cb(transfer);
    libusb_free_transfer(transfer);
    CHECK(stream.active_transfers == 0);
    full(0, 2000);
    finish();
}

static void timestamp(void)
{
    start();
    feed(1, UINT32_MAX, 0, NULL, 0);
    CHECK(stream.cur_frame == NULL);
    feed(1, UINT32_MAX, 0, image, FRAME_BYTES / 2);
    first_pixel_ns = stream.cur_frame->start_ts;
    CHECK(first_pixel_ns >= submitted_ns && first_pixel_ns <= clock_ns());
    /* Header-only continuation and a continuation without PTS keep the stamp. */
    feed(1, UINT32_MAX, 0, NULL, 0);
    unsigned char packet[FRAME_BYTES / 2 + 12] = {12, 0x89};
    process_payload(&stream, packet, sizeof packet);
    CHECK(callbacks == 1 && stream.alloced_frames[0]->start_ts == first_pixel_ns);
    full(0, 0); /* Timestamp wrap is a different PTS, not an error. */
    finish();
}

static void jpeg_assembly(void)
{
    start();
    stream.format = OHMD_VIDEO_FRAME_FORMAT_JPEG;
    unsigned char jpeg[] = {0xff, 0xd8, 0xff, 0xda, 0, 2, 0xff, 0xd9};
    unsigned char padded[] = {0xff, 0xd8, 0xff, 0xda, 0, 2, 0xff, 0xd9, 0, 0, 0, 0};
    feed(1, 1000, 2, jpeg, 4); /* EOF delivers; the decoder checks whether data ran out. */
    CHECK(callbacks == 1 && last_bytes == 4);
    feed(0, 2000, 0, jpeg, sizeof jpeg - 1);
    CHECK(callbacks == 1);
    feed(0, 2000, 0, jpeg + sizeof jpeg - 1, 1); /* Split EOI, immediate delivery without EOF. */
    CHECK(callbacks == 2 && last_bytes == sizeof jpeg);
    feed(0, 2000, 2, padded + sizeof jpeg, 4); /* Padding after a delivered JPEG cannot change it. */
    feed(1, 3000, 2, padded, sizeof padded); /* EOI need not end the payload. */
    CHECK(callbacks == 3 && last_bytes == sizeof padded);
    feed(0, 4000, 0, image, FRAME_BYTES - 1);
    feed(0, 4000, 2, jpeg, 2); /* The buffer still bounds a JPEG. */
    CHECK(callbacks == 3 && stream.discards[UVC_DISCARD_TOO_LONG] == 1);
    feed(1, 5000, 2, jpeg, sizeof jpeg);
    CHECK(callbacks == 4);
    finish();
}

static void missing_pts(void)
{
    start();
    unsigned char packet[1024 + 12] = {12, 0x89};
    process_payload(&stream, packet, sizeof packet); /* FID transition without PTS. */
    feed(1, 1000, 2, image, FRAME_BYTES - 1024);
    CHECK(callbacks == 0);
    full(0, 2000);
    finish();
}

static void missing_header_end(void)
{
    start();
    feed(1, 1000, 0, image, FRAME_BYTES / 2);
    unsigned char packet[12] = {12, 0x0d, 0xe8, 0x03};
    process_payload(&stream, packet, sizeof packet); /* EOH must be set. */
    feed(1, 1000, 2, image, FRAME_BYTES / 2);
    CHECK(callbacks == 0);
    full(0, 2000);
    finish();
}

/* A stall loses an even number of whole images: the next has the delivered image's FID
 * but a new PTS. It and the image after it both arrive; a partial one still does not. */
static void same_fid_after_stall(void)
{
    start();
    full(1, 1000);
    full(1, 4000);
    full(0, 5000);
    CHECK(callbacks == 3 && stream.n_discards == 0);
    feed(0, 8000, 0, image, FRAME_BYTES / 2); /* the rest of this image was lost */
    full(1, 9000);
    CHECK(callbacks == 4 && stream.discards[UVC_DISCARD_INCOMPLETE] == 1);
    finish();
}

/* Damage in the idle gap after a delivered image never costs the next complete image. */
static void gap_damage(void)
{
    start();
    struct libusb_transfer *parked[1] = {0};
    stream.parked = parked;
    full(1, 1000);
    struct libusb_transfer *transfer = libusb_alloc_transfer(1);
    CHECK(transfer != NULL);
    transfer->user_data = &stream;
    transfer->status = LIBUSB_TRANSFER_COMPLETED;
    transfer->num_iso_packets = 1;
    transfer->buffer = image;
    transfer->iso_packet_desc[0].status = LIBUSB_TRANSFER_ERROR;
    stream.active_transfers = 1;
    iso_transfer_cb(transfer);
    full(0, 2000);

    transfer->status = LIBUSB_TRANSFER_ERROR;
    iso_transfer_cb(transfer);
    CHECK(stream.active_transfers == 0);
    full(1, 3000);

    unsigned char bad[12] = {3};
    process_payload(&stream, bad, sizeof bad);
    process_payload(&stream, bad, 5);
    feed(0, 3000, 0x40, NULL, 0);
    feed(0, 3000, 0, NULL, 0); /* A lone FID toggle in the gap */
    full(0, 4000);
    CHECK(callbacks == 4 && stream.n_discards == 0);
    CHECK(stream.n_parked == 1 && parked[0] == transfer);
    /* This synthetic transfer is freed here, rather than owned by setup/clear. */
    stream.n_parked = 0;
    stream.parked = NULL;
    libusb_free_transfer(transfer);
    finish();
}

/* Each discarded image counts once, by reason; the log summary is rate-limited. */
static void discard_summary(void)
{
    start();
    struct libusb_transfer *parked[1] = {0};
    stream.parked = parked;
    stream.sensor_id = 3;
    capture_log();
    feed(1, 1000, 2, image, 100); /* incomplete */
    feed(0, 2000, 0, image, 100);
    for (int i = 0; i < 5; i++) /* one image, five bad packets */
        feed(0, 2000, 0x40, NULL, 0);
    feed(1, 3000, 0, image, 100);
    process_payload(&stream, image, 3);
    feed(0, 4000, 0, image, FRAME_BYTES - 1);
    feed(0, 4000, 0, image, 2);
    feed(1, 5000, 0, image, 100);
    feed(1, 6000, 0, image, 100); /* new PTS without FID toggle mid-image */
    feed(0, 7000, 0, image, 100);
    stream.active_transfers = 1;
    struct libusb_transfer *transfer = libusb_alloc_transfer(0);
    CHECK(transfer != NULL);
    transfer->user_data = &stream;
    transfer->status = LIBUSB_TRANSFER_ERROR;
    iso_transfer_cb(transfer);
    CHECK(stream.n_parked == 1 && parked[0] == transfer);
    /* This synthetic transfer is freed here, rather than owned by setup/clear. */
    stream.n_parked = 0;
    stream.parked = NULL;
    libusb_free_transfer(transfer);
    full(1, 8000);
    feed(1, 8000, 0, image, 1); /* taints the next image */
    CHECK(stream.discards[UVC_DISCARD_INCOMPLETE] == 1);
    CHECK(stream.discards[UVC_DISCARD_CAMERA_ERROR] == 1);
    CHECK(stream.discards[UVC_DISCARD_HEADER] == 1);
    CHECK(stream.discards[UVC_DISCARD_TOO_LONG] == 2);
    CHECK(stream.discards[UVC_DISCARD_SEQUENCE] == 1);
    CHECK(stream.discards[UVC_DISCARD_TRANSFER] == 1);
    CHECK(stream.n_discards == 7);
    CHECK(count_lines(captured_log(), "video: discarded") == 0);

    /* Ten seconds later the next discard logs everything once. */
    stream.discard_window_start -= UVC_DISCARD_REPORT_NS;
    feed(0, 9000, 0, image, FRAME_BYTES); /* the tainted image */
    feed(1, 10000, 2, image, 100);
    CHECK(count_lines(captured_log(), "Sensor 3 video: discarded 8 damaged images in the last 10 s "
        "(2 incomplete, 2 too long, 1 with a damaged header, 1 marked faulty by the camera, "
        "1 hit by a USB transfer error, 1 out of sequence)") == 1);
    CHECK(stream.n_discards == 0 && stream.discards[UVC_DISCARD_INCOMPLETE] == 0);

    for (int i = 0; i < 50; i++)
        feed(i & 1, 11000 + i * 1000, 2, image, 100);
    CHECK(stream.n_discards == 50);
    CHECK(count_lines(captured_log(), "video: discarded") == 1);

    /* An episode that ended is reported by the next delivered image. */
    full(0, 70000);
    CHECK(count_lines(captured_log(), "video: discarded") == 1);
    stream.discard_window_start -= UVC_DISCARD_REPORT_NS;
    full(1, 71000);
    CHECK(count_lines(captured_log(), "Sensor 3 video: discarded 50 damaged images in the last ") == 1);
    CHECK(count_lines(captured_log(), "video: discarded") == 2 && stream.n_discards == 0);
    full(0, 72000);
    CHECK(count_lines(captured_log(), "video: discarded") == 2);
    end_capture();
    finish();
}

/* No free buffer: one warning when skipping starts and one when a buffer is back. */
static void starvation_log(void)
{
    start();
    capture_log();
    retain_frame = true;
    feed(1, 1000, 0, image, FRAME_BYTES);
    CHECK(callbacks == 1 && held_frame != NULL);
    for (int i = 0; i < 3; i++)
        feed(i & 1, 2000 + i * 1000, 0, image, FRAME_BYTES);
    CHECK(callbacks == 1 && stream.n_discards == 0);
    CHECK(count_lines(captured_log(), "No frame provided for pixel data. Skipping frames") == 1);
    CHECK(count_lines(captured_log(), "Got capture frame after") == 0);
    retain_frame = false;
    rift_sensor_uvc_stream_release_frame(held_frame, &stream);
    full(1, 5000);
    CHECK(count_lines(captured_log(), "Got capture frame after") == 1);
    full(0, 6000);
    CHECK(count_lines(captured_log(), "No frame provided for pixel data") == 1);
    CHECK(count_lines(captured_log(), "Got capture frame after") == 1);
    end_capture();
    finish();
}

static int compare_u64(const void *a, const void *b)
{
    uint64_t x = *(const uint64_t *)a, y = *(const uint64_t *)b;
    return (x > y) - (x < y);
}

static void latency(void)
{
    start();
    uint64_t times[2000];
    for (unsigned i = 0; i < 2000; i++) {
        full((i + 1) & 1, 1000 + i * 1000);
        times[i] = delivered_ns - submitted_ns;
    }
    qsort(times, 2000, sizeof *times, compare_u64);
    printf("delivery_ns n=2000 p50=%llu p95=%llu p99=%llu max=%llu; callback on completing packet\n",
        (unsigned long long)times[999], (unsigned long long)times[1899],
        (unsigned long long)times[1979], (unsigned long long)times[1999]);
    finish();
}

static bool test_wanted(void *data) { return *(bool *)data; }

static void idle_resume(void)
{
    start();
    bool wanted = false;
    uint64_t received = 0;
    stream.wanted_cb = test_wanted;
    stream.wanted_data = &wanted;
    stream.frames_received = &received;
    memset(image, 42, sizeof image);
    feed(1, 100, 0, image, FRAME_BYTES / 2);
    CHECK(callbacks == 0 && received == 0);
    CHECK(stream.n_free_frames == 1 && stream.cur_frame == NULL);
    wanted = true;
    feed(1, 100, 2, image, FRAME_BYTES / 2);
    feed(1, 100, 2, NULL, 0);
    CHECK(callbacks == 0 && received == 1 && stream.n_free_frames == 1);
    retain_frame = true;
    feed(0, 200, 0, image, FRAME_BYTES / 2);
    CHECK(stream.cur_frame && callbacks == 0);
    uint64_t first = stream.cur_frame->start_ts;
    CHECK(first >= submitted_ns);
    feed(0, 200, 2, image, FRAME_BYTES / 2);
    CHECK(callbacks == 1 && received == 1 && held_frame->cv1touch_after_idle);
    CHECK(held_frame->start_ts == first && held_frame->data_size == FRAME_BYTES);
    CHECK(memcmp(held_frame->data, image, FRAME_BYTES) == 0);
    rift_sensor_uvc_stream_release_frame(held_frame, &stream);
    retain_frame = false;
    full(1, 300);
    CHECK(!stream.free_frames[0]->cv1touch_after_idle);
    finish();
}

static void idle_discards(void)
{
    unsigned char expected[sizeof stream.discards];
    for (int pass = 0; pass < 2; ++pass) {
        start();
        bool wanted = pass == 0;
        uint64_t received = 0, dropped = 0;
        stream.wanted_cb = test_wanted;
        stream.wanted_data = &wanted;
        stream.frames_received = &received;
        stream.frames_dropped = &dropped;
        feed(1, 100, 0, image, 16);
        feed(1, 100, 0, image, FRAME_BYTES); /* too long */
        feed(0, 200, 0, image, 16);
        feed(1, 200, 0, image, 16); /* sequence */
        feed(1, 300, 0x40, image, 16); /* camera */
        feed(0, 400, 2, image, 16); /* incomplete */
        feed(1, 500, 0, image, FRAME_BYTES);
        feed(1, 500, 0, image, 16); /* trailing */
        feed(0, 600, 2, image, FRAME_BYTES); /* rejected next image */
        CHECK(dropped == 5);
        CHECK(callbacks == wanted && received == !wanted);
        if (wanted) memcpy(expected, stream.discards, sizeof expected);
        else CHECK(memcmp(expected, stream.discards, sizeof expected) == 0);
        finish();
    }
}

static void idle_jpeg(void)
{
    start();
    bool wanted = false;
    stream.format = OHMD_VIDEO_FRAME_FORMAT_JPEG;
    stream.wanted_cb = test_wanted;
    stream.wanted_data = &wanted;
    retain_frame = true;
    feed(1, 100, 2, image, 16);
    CHECK(callbacks == 1 && last_bytes == 16 && held_frame != NULL);
    CHECK(held_frame->cv1touch_idle && !held_frame->cv1touch_after_idle);
    rift_sensor_uvc_stream_release_frame(held_frame, &stream);
    held_frame = NULL;
    /* A second idle JPEG keeps the idle gap open until a wanted frame arrives. */
    feed(0, 200, 2, image, 16);
    CHECK(callbacks == 2 && held_frame != NULL);
    CHECK(held_frame->cv1touch_idle && !held_frame->cv1touch_after_idle);
    rift_sensor_uvc_stream_release_frame(held_frame, &stream);
    held_frame = NULL;
    /* First wanted JPEG after idle carries cv1touch_after_idle and clears cv1touch_idle. */
    wanted = true;
    feed(1, 300, 2, image, 16);
    CHECK(callbacks == 3 && held_frame != NULL);
    CHECK(!held_frame->cv1touch_idle && held_frame->cv1touch_after_idle);
    rift_sensor_uvc_stream_release_frame(held_frame, &stream);
    held_frame = NULL;
    /* Subsequent wanted JPEG clears cv1touch_after_idle. */
    feed(0, 400, 2, image, 16);
    CHECK(callbacks == 4 && held_frame != NULL);
    CHECK(!held_frame->cv1touch_idle && !held_frame->cv1touch_after_idle);
    rift_sensor_uvc_stream_release_frame(held_frame, &stream);
    held_frame = NULL;
    retain_frame = false;
    finish();
}

static void write_iso_packet(unsigned char *buf, struct libusb_transfer *t, int index,
                             unsigned fid, uint32_t pts, unsigned flags,
                             const unsigned char *data, size_t size)
{
    unsigned char *dst = buf + (size_t)index * t->iso_packet_desc[0].length;
    dst[0] = 12;
    dst[1] = (unsigned char)(0x8c | fid | flags);
    for (int b = 0; b < 4; b++)
        dst[2 + b] = (unsigned char)(pts >> (8 * b));
    if (size)
        memcpy(dst + 12, data, size);
    t->iso_packet_desc[index].actual_length = (unsigned int)(size + 12);
    t->iso_packet_desc[index].status = LIBUSB_TRANSFER_COMPLETED;
}

static void iso_timestamp(void)
{
    begin();
    const int n_pkts = 32;
    const unsigned int stride = FRAME_BYTES / 2 + 12;
    unsigned char *buf = calloc((size_t)n_pkts, stride);
    CHECK(buf != NULL);
    struct libusb_transfer *t = libusb_alloc_transfer(n_pkts);
    CHECK(t != NULL);
    libusb_fill_iso_transfer(t, NULL, 0x81, buf, (int)((unsigned int)n_pkts * stride),
                             n_pkts, iso_transfer_cb, &stream, 1000);
    libusb_set_iso_packet_lengths(t, stride);
    t->status = LIBUSB_TRANSFER_COMPLETED;
    for (int i = 0; i < n_pkts; i++) {
        t->iso_packet_desc[i].status = LIBUSB_TRANSFER_COMPLETED;
        t->iso_packet_desc[i].actual_length = 0;
    }
    /* Packet 0 opens the stream; frame 1 starts at packet 2, frame 2 starts at packet 18. */
    write_iso_packet(buf, t, 0, 0, 0, 0, NULL, 0);
    write_iso_packet(buf, t, 2, 1, 1000, 0, image, FRAME_BYTES / 2);
    write_iso_packet(buf, t, 3, 1, 1000, 0, image + FRAME_BYTES / 2, FRAME_BYTES / 2);
    write_iso_packet(buf, t, 18, 0, 2000, 0, image, FRAME_BYTES / 2);
    write_iso_packet(buf, t, 31, 0, 2000, 0, image + FRAME_BYTES / 2, FRAME_BYTES / 2);

    stream.active_transfers = 1;
    uint64_t before = clock_ns();
    iso_transfer_cb(t);
    uint64_t after = clock_ns();
    CHECK(callbacks == 2);
    CHECK(captured_start_ts[1] - captured_start_ts[0] == (18 - 2) * UVC_ISO_PACKET_INTERVAL_NS);
    CHECK(captured_start_ts[0] >= before - 29 * UVC_ISO_PACKET_INTERVAL_NS);
    CHECK(captured_start_ts[0] <= after - 29 * UVC_ISO_PACKET_INTERVAL_NS);
    CHECK(captured_start_ts[1] >= before - 13 * UVC_ISO_PACKET_INTERVAL_NS);
    CHECK(captured_start_ts[1] <= after - 13 * UVC_ISO_PACKET_INTERVAL_NS);

    /* A frame starting on the last packet of a transfer receives zero backward offset. */
    for (int i = 0; i < n_pkts; i++)
        t->iso_packet_desc[i].actual_length = 0;
    write_iso_packet(buf, t, 31, 1, 3000, 0, image, FRAME_BYTES / 2);
    before = clock_ns();
    iso_transfer_cb(t);
    after = clock_ns();
    CHECK(stream.cur_frame != NULL);
    CHECK(stream.cur_frame->start_ts >= before && stream.cur_frame->start_ts <= after);

    /* Non-underflowing skip_frame_start elapsed duration if compensated packet_ts precedes it. */
    capture_log();
    stream.skip_frame_start = 5000000;
    unsigned char hdr[FRAME_BYTES / 2 + 12] = {12, 0x8c | 0, 0xa0, 0x0f, 0, 0};
    process_payload_at(&stream, hdr, sizeof hdr, 1000000);
    CHECK(stream.skip_frame_start == 0);
    CHECK(strstr(captured_log(), "Got capture frame after 0.000000 sec") != NULL);
    end_capture();

    t->status = LIBUSB_TRANSFER_CANCELLED;
    iso_transfer_cb(t);
    CHECK(stream.active_transfers == 0);
    libusb_free_transfer(t);
    free(buf);
    finish();
}

static void verify_transfer_setup(int frame_size, int packet_size, bool compressed, bool whole_ms,
                                  int expected_n, int expected_per, int expected_dev_mem,
                                  const char *expected_log)
{
    struct rift_sensor_uvc_stream s;
    memset(&s, 0, sizeof s);
    s.frame_size = frame_size;
    s.format = compressed ? OHMD_VIDEO_FRAME_FORMAT_JPEG : OHMD_VIDEO_FRAME_FORMAT_GRAY8;
    capture_log();
    CHECK(setup_iso_transfers(&s, packet_size, compressed, whole_ms) == 0);
    const char *log = captured_log();
    CHECK(strstr(log, expected_log) != NULL);
    end_capture();

    CHECK(s.num_transfers == expected_n);
    CHECK(s.transfer != NULL && s.parked != NULL);
    int dev_mem_seen = 0;
    int heap_cap = compressed ? UVC_LINUX_COMPRESSED_MAX_TRANSFER_BYTES : UVC_LINUX_MAX_TRANSFER_BYTES;
    for (int i = 0; i < s.num_transfers; i++) {
        struct libusb_transfer *t = s.transfer[i];
        CHECK(t != NULL && t->buffer != NULL);
        CHECK(t->num_iso_packets == expected_per);
        CHECK(t->length == expected_per * packet_size);
        if (t->flags & LIBUSB_TRANSFER_FREE_BUFFER) {
            if (!whole_ms)
                CHECK(t->length <= heap_cap);
        } else {
            dev_mem_seen++;
        }
    }
    CHECK(dev_mem_seen == expected_dev_mem);
    CHECK(dev_mem_live_count == (size_t)expected_dev_mem);
    CHECK(dev_mem_live_bytes == (size_t)expected_dev_mem * (size_t)(expected_per * packet_size));
    CHECK(rift_sensor_uvc_stream_clear(&s) == 0);
    CHECK(s.transfer == NULL && s.parked == NULL && s.num_transfers == 0);
    CHECK(dev_mem_live_count == 0 && dev_mem_live_bytes == 0);
}

static void transfer_stepdown(void)
{
    /* Linux USB 3.0 raw: full dev_mem succeeds at 512 KiB (5 x 32 = 2.5 MiB). */
    reset_dev_mem(2560 * 1024, SIZE_MAX, 0, -1);
    verify_transfer_setup(1280 * 960, 16384, false, false, 5, 32, 5,
        "UVC: 5 of 5 transfers read into device memory (32 packets x 16384 B)");
    CHECK(dev_mem_alloc_calls == 5 && dev_mem_free_calls == 5);
    CHECK(dev_mem_peak_bytes == 2560 * 1024);

    /* Partial dev_mem failure at 512 KiB frees partial buffers and steps down to 256 KiB (10 x 16). */
    reset_dev_mem(2560 * 1024, SIZE_MAX, 512 * 1024, 2);
    verify_transfer_setup(1280 * 960, 16384, false, false, 10, 16, 10,
        "UVC: 10 of 10 transfers read into device memory (16 packets x 16384 B)");
    CHECK(dev_mem_alloc_calls == 13 && dev_mem_free_calls == 12); /* 3 tries at 512 KiB + 10 at 256 KiB */
    CHECK(dev_mem_peak_bytes == 2560 * 1024);

    /* 512 KiB and 256 KiB both fail -> step down to 128 KiB (20 x 8) with partial dev_mem + heap. */
    reset_dev_mem(12 * 128 * 1024, SIZE_MAX, 0, -1);
    verify_transfer_setup(1280 * 960, 16384, false, false, 20, 8, 12,
        "UVC: 12 of 20 transfers read into device memory (8 packets x 16384 B)");
    CHECK(dev_mem_peak_bytes <= 12 * 128 * 1024);

    /* Complete dev_mem failure on Linux raw -> safe 128 KiB heap fallback (20 x 8). */
    reset_dev_mem(0, 0, 0, -1);
    verify_transfer_setup(1280 * 960, 16384, false, false, 20, 8, 0,
        "UVC: 0 of 20 transfers read into device memory (8 packets x 16384 B)");
    CHECK(dev_mem_alloc_calls == 22 && dev_mem_free_calls == 0); /* 1 probe each at 512/256 KiB + 20 at 128 KiB */

    /* Linux USB 2.0 compressed: full dev_mem succeeds at 64 KiB (8 x 32 = 512 KiB). */
    reset_dev_mem(512 * 1024, SIZE_MAX, 0, -1);
    verify_transfer_setup(1280 * 960, 2048, true, false, 8, 32, 8,
        "UVC: 8 of 8 transfers read into device memory (32 packets x 2048 B)");
    CHECK(dev_mem_peak_bytes == 512 * 1024);

    /* Partial dev_mem failure at 64 KiB frees partial buffers and steps down to 32 KiB (16 x 16). */
    reset_dev_mem(512 * 1024, SIZE_MAX, 64 * 1024, 4);
    verify_transfer_setup(1280 * 960, 2048, true, false, 16, 16, 16,
        "UVC: 16 of 16 transfers read into device memory (16 packets x 2048 B)");
    CHECK(dev_mem_free_calls == 20); /* 4 partial 64 KiB frees + 16 final frees */
    CHECK(dev_mem_peak_bytes == 512 * 1024);

    /* Partial budget on Linux compressed -> 32 KiB fallback mixes dev_mem + heap safely. */
    reset_dev_mem(8 * 32 * 1024, SIZE_MAX, 0, -1);
    verify_transfer_setup(1280 * 960, 2048, true, false, 16, 16, 8,
        "UVC: 8 of 16 transfers read into device memory (16 packets x 2048 B)");

    /* Complete dev_mem failure on Linux compressed -> safe 32 KiB heap fallback (16 x 16). */
    reset_dev_mem(0, 0, 0, -1);
    verify_transfer_setup(1280 * 960, 2048, true, false, 16, 16, 0,
        "UVC: 0 of 16 transfers read into device memory (16 packets x 2048 B)");

    /* Windows whole_ms preserves 5 x 32 raw and 8 x 32 compressed on heap without step-down. */
    reset_dev_mem(0, 0, 0, -1);
    verify_transfer_setup(1280 * 960, 16384, false, true, 5, 32, 0,
        "UVC: 0 of 5 transfers read into device memory (32 packets x 16384 B)");
    CHECK(dev_mem_alloc_calls == 5 && dev_mem_free_calls == 0);
    reset_dev_mem(0, 0, 0, -1);
    verify_transfer_setup(1280 * 960, 2048, true, true, 8, 32, 0,
        "UVC: 0 of 8 transfers read into device memory (32 packets x 2048 B)");
    CHECK(dev_mem_alloc_calls == 8 && dev_mem_free_calls == 0);
}

int main(int argc, char **argv)
{
    CHECK(argc == 2);
    if (!strcmp(argv[1], "stale-tail")) stale_tail();
    else if (!strcmp(argv[1], "nearly-complete")) nearly_complete();
    else if (!strcmp(argv[1], "header-only")) header_only();
    else if (!strcmp(argv[1], "fid-sequence")) fid_changed_without_pts();
    else if (!strcmp(argv[1], "pts-sequence")) pts_changed_without_fid();
    else if (!strcmp(argv[1], "malformed-header")) malformed_header();
    else if (!strcmp(argv[1], "error-flag")) error_flag();
    else if (!strcmp(argv[1], "truncated-header")) truncated_header();
    else if (!strcmp(argv[1], "initial-boundary")) initial_boundary();
    else if (!strcmp(argv[1], "startup-same-fid")) startup_same_fid();
    else if (!strcmp(argv[1], "startup-new-fid")) startup_new_fid();
    else if (!strcmp(argv[1], "startup-matching-tail")) startup_matching_tail();
    else if (!strcmp(argv[1], "startup-fid-only")) startup_fid_only();
    else if (!strcmp(argv[1], "startup-no-pts")) startup_no_pts();
    else if (!strcmp(argv[1], "overflow")) overflow();
    else if (!strcmp(argv[1], "trailing-data")) trailing_data();
    else if (!strcmp(argv[1], "buffer-retention")) buffer_retention();
    else if (!strcmp(argv[1], "packet-error")) packet_error();
    else if (!strcmp(argv[1], "timestamp")) timestamp();
    else if (!strcmp(argv[1], "jpeg")) jpeg_assembly();
    else if (!strcmp(argv[1], "missing-pts")) missing_pts();
    else if (!strcmp(argv[1], "missing-header-end")) missing_header_end();
    else if (!strcmp(argv[1], "same-fid-after-stall")) same_fid_after_stall();
    else if (!strcmp(argv[1], "gap-damage")) gap_damage();
    else if (!strcmp(argv[1], "discard-summary")) discard_summary();
    else if (!strcmp(argv[1], "starvation-log")) starvation_log();
    else if (!strcmp(argv[1], "opening-error-raw")) opening_error(false);
    else if (!strcmp(argv[1], "opening-error-jpeg")) opening_error(true);
    else if (!strcmp(argv[1], "bad-traffic-start")) bad_traffic(false);
    else if (!strcmp(argv[1], "bad-traffic-rejected")) bad_traffic(true);
    else if (!strcmp(argv[1], "raw-overrun-report")) raw_overrun_report();
    else if (!strcmp(argv[1], "quality-counts")) quality_counts();
    else if (!strcmp(argv[1], "latency")) latency();
    else if (!strcmp(argv[1], "idle-resume")) idle_resume();
    else if (!strcmp(argv[1], "idle-discards")) idle_discards();
    else if (!strcmp(argv[1], "idle-jpeg")) idle_jpeg();
    else if (!strcmp(argv[1], "iso-timestamp")) iso_timestamp();
    else if (!strcmp(argv[1], "transfer-stepdown")) transfer_stepdown();
    else CHECK(false);
    return 0;
}
