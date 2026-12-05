// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 michaelkrauty

/* The actual analysis preparation must reject incomplete decoded/raw images. */
#include "platform-posix.c"
#include "omath.c"
#include "rift-sensor.c"
#include "sensor/uvc.c"
#if HAVE_LIBJPEG
#include "ohmd-jpeg.c"
#endif
#include "ohmd-video.c"
#include "test_util.h"
#include <fcntl.h>
#include <unistd.h>

void *ohmd_allocfn(ohmd_context *ctx, const char *message, size_t size)
{ (void)ctx; (void)message; return calloc(1, size); }

void rift_pose_finder_exp_info_to_dev_state(rift_pose_finder *pf,
	const rift_tracked_device_exposure_info *info, rift_sensor_frame_device_state *state)
{ (void)pf; (void)info; (void)state; CHECK(false); }

uint64_t ohmd_monotonic_conv(uint64_t ticks, uint64_t src_per_sec, uint64_t dst_per_sec)
{ return ticks / src_per_sec * dst_per_sec + ticks % src_per_sec * dst_per_sec / src_per_sec; }

uint64_t ohmd_monotonic_per_sec(ohmd_context *ctx)
{ return ctx && ctx->monotonic_ticks_per_sec ? ctx->monotonic_ticks_per_sec : 1000000000ULL; }

/* The capture callback's queue-reclaim path; the fixtures never empty the capture queue. */
static bool allow_tracker_release;
static int tracker_releases, history_resets, bw_calls, bw_last_w, bw_last_h;
static rift_sensor_ctx *inline_fast_sensor;
static blobservation dummy_obs = { .num_blobs = 1 };

void rift_tracker_frame_release(rift_tracker_ctx *ctx, uint64_t local_ts, uint64_t frame_local_ts,
	rift_tracker_exposure_info *info, const char *source)
{
	(void)ctx; (void)local_ts; (void)frame_local_ts; (void)info; (void)source;
	CHECK(allow_tracker_release);
	tracker_releases++;
}
void blobwatch_release_observation(blobwatch *bw, blobservation *ob)
{
	(void)bw;
	CHECK(allow_tracker_release && ob == &dummy_obs);
}
void blobwatch_reset_history(blobwatch *bw) { (void)bw; history_resets++; }
void blobwatch_clear_labels(blobwatch *bw, int id) { (void)bw; (void)id; }
void blobwatch_update_labels(blobwatch *bw, blobservation *ob, int id) { (void)bw; (void)ob; (void)id; CHECK(false); }
void blobwatch_process(blobwatch *bw, uint8_t *frame, int width, int height,
	uint8_t led_pattern_phase, rift_led *leds, uint8_t num_leds, blobservation **output)
{
	(void)bw; (void)frame; (void)led_pattern_phase; (void)leds; (void)num_leds;
	CHECK(frame != NULL);
	bw_calls++;
	bw_last_w = width;
	bw_last_h = height;
	*output = &dummy_obs;
	if (inline_fast_sensor != NULL)
		inline_fast_sensor->shutdown = true;
}
void rift_pose_finder_process_blobs_fast(rift_pose_finder *pf, rift_sensor_analysis_frame *frame,
	rift_tracked_device **devs, uint32_t skip)
{ (void)pf; (void)frame; (void)devs; (void)skip; }
void rift_pose_finder_set_camera_pose(rift_pose_finder *pf, const posef *pose)
{ (void)pose; pf->have_camera_pose = true; }
void rift_pose_finder_set_inspection_pose(rift_pose_finder *pf, int id, const posef *world, const posef *cam)
{ (void)pf; (void)id; (void)world; (void)cam; CHECK(false); }
void rift_pose_finder_set_inspection_candidate(rift_pose_finder *pf, int id, const blobservation *ob,
	uint64_t epoch, const uint64_t *tracks, const posef *world, const posef *cam)
{ (void)pf; (void)id; (void)ob; (void)epoch; (void)tracks; (void)world; (void)cam; CHECK(false); }
bool rift_pose_finder_filter_inspection_labels(rift_pose_finder *pf, int id, blobservation *ob,
	const uint64_t *tracks)
{ (void)pf; (void)id; (void)ob; (void)tracks; CHECK(false); return false; }
uint32_t rift_tracker_get_search_skip(rift_tracker_ctx *ctx) { (void)ctx; return 0; }

static int tracker_frames, releases;

bool rift_tracker_frame_captured(rift_tracker_ctx *ctx, uint64_t local_ts, uint64_t frame_start_local_ts,
	rift_tracker_exposure_info *info, const char *source)
{
	(void)ctx; (void)local_ts; (void)frame_start_local_ts; (void)source;
	memset(info, 0, sizeof *info);
	tracker_frames++;
	return true;
}

static void count_release(ohmd_video_frame *frame, void *owner)
{ (void)frame; (void)owner; releases++; }

static void raw_layout(void)
{
	ohmd_context ctx = {0};
	ohmd_monotonic_init(&ctx);
	rift_sensor_device dev = {0};
	dev.calib.width = dev.calib.height = 128;
	rift_sensor_ctx sensor = { .ohmd_ctx = &ctx, .dev = &dev };
	unsigned char pixels[128 * 128] = {0};
	ohmd_video_frame video = { .format = OHMD_VIDEO_FRAME_FORMAT_GRAY8,
		.width = 128, .height = 128, .stride = 128, .data = pixels,
		.data_size = sizeof pixels, .data_block_size = sizeof pixels };
	rift_sensor_analysis_frame frame = { .vframe = &video };
	CHECK(init_frame_analyse(&sensor, &frame, RIFT_MAX_TRACKED_DEVICES));
	video.data_size--;
	CHECK(!init_frame_analyse(&sensor, &frame, RIFT_MAX_TRACKED_DEVICES));
	video.data_size = sizeof pixels;
	video.data_block_size--;
	CHECK(!init_frame_analyse(&sensor, &frame, RIFT_MAX_TRACKED_DEVICES));
	video.data_block_size = sizeof pixels;
	video.stride++;
	CHECK(!init_frame_analyse(&sensor, &frame, RIFT_MAX_TRACKED_DEVICES));
	/* Packed and complete for its own size, but not the camera's. */
	video.stride = video.width = 127;
	video.data_size = 127 * 128;
	CHECK(!init_frame_analyse(&sensor, &frame, RIFT_MAX_TRACKED_DEVICES));
	video.stride = video.width = 128;
	video.height = 127;
	video.data_size = 128 * 127;
	CHECK(!init_frame_analyse(&sensor, &frame, RIFT_MAX_TRACKED_DEVICES));
	video.height = 128;
	video.data_size = sizeof pixels;
	CHECK(init_frame_analyse(&sensor, &frame, RIFT_MAX_TRACKED_DEVICES));
	CHECK(dev.cv1touch_frames_dropped == 5 && dev.cv1touch_frames_decoded == 0);
}

/* A short raw image is released before the capture callback queues it for analysis. */
static void capture_guard(void)
{
	ohmd_context ctx = {0};
	ohmd_monotonic_init(&ctx);
	rift_sensor_device dev = {0};
	dev.calib.width = dev.calib.height = 128;
	rift_sensor_ctx sensor = { .ohmd_ctx = &ctx, .dev = &dev };
	sensor.sensor_lock = ohmd_create_mutex(&ctx);
	sensor.fast_analysis_q_cond = ohmd_create_cond(&ctx);
	CHECK(sensor.sensor_lock && sensor.fast_analysis_q_cond);
	INIT_QUEUE(&sensor.capture_frame_q);
	INIT_QUEUE(&sensor.fast_analysis_q);
	INIT_QUEUE(&sensor.long_analysis_q);
	rift_sensor_analysis_frame slot = {0};
	PUSH_QUEUE(&sensor.capture_frame_q, &slot);
	unsigned char pixels[128 * 128] = {0};
	ohmd_video_frame video = { .format = OHMD_VIDEO_FRAME_FORMAT_GRAY8,
		.width = 128, .height = 128, .stride = 128, .data = pixels,
		.data_size = sizeof pixels - 1, .data_block_size = sizeof pixels,
		.releasefn = count_release };
	frame_captured_cb(&dev, &video, &sensor);
	CHECK(releases == 1 && tracker_frames == 0);
	CHECK(sensor.cv1touch_frames_received == 0 && dev.cv1touch_frames_dropped == 1);
	CHECK(POP_QUEUE(&sensor.fast_analysis_q) == NULL);
	video.data_size = sizeof pixels;
	frame_captured_cb(&dev, &video, &sensor);
	CHECK(releases == 1 && tracker_frames == 1);
	CHECK(POP_QUEUE(&sensor.fast_analysis_q) == &slot && slot.vframe == &video);
	ohmd_destroy_cond(sensor.fast_analysis_q_cond);
	ohmd_destroy_mutex(sensor.sensor_lock);
}

#if HAVE_LIBJPEG
static unsigned char *encode_image_mode(unsigned long *size, unsigned restart_interval, bool progressive, int width, int height)
{
	struct jpeg_compress_struct encoder = {0};
	struct jpeg_error_mgr errors;
	encoder.err = jpeg_std_error(&errors);
	jpeg_create_compress(&encoder);
	unsigned char *data = NULL;
	jpeg_mem_dest(&encoder, &data, size);
	encoder.image_width = width;
	encoder.image_height = height;
	encoder.input_components = 1;
	encoder.in_color_space = JCS_GRAYSCALE;
	jpeg_set_defaults(&encoder);
	jpeg_set_quality(&encoder, 90, TRUE);
	if (progressive) jpeg_simple_progression(&encoder);
	encoder.restart_interval = restart_interval;
	jpeg_start_compress(&encoder, TRUE);
	unsigned char row[1280];
	CHECK(width <= (int)sizeof row);
	while (encoder.next_scanline < encoder.image_height) {
		for (int x = 0; x < width; x++)
			row[x] = (x * 73 + encoder.next_scanline * 31) & 255;
		JSAMPROW rows[] = {row};
		CHECK(jpeg_write_scanlines(&encoder, rows, 1) == 1);
	}
	jpeg_finish_compress(&encoder);
	jpeg_destroy_compress(&encoder);
	return data;
}

static unsigned char *encode_image(unsigned long *size, unsigned restart_interval)
{
	return encode_image_mode(size, restart_interval, false, 128, 128);
}

static unsigned char *encode_ycbcr422_image(unsigned long *size, unsigned restart_interval, int width, int height)
{
	struct jpeg_compress_struct encoder = {0};
	struct jpeg_error_mgr errors;
	encoder.err = jpeg_std_error(&errors);
	jpeg_create_compress(&encoder);
	unsigned char *data = NULL;
	jpeg_mem_dest(&encoder, &data, size);
	encoder.image_width = width;
	encoder.image_height = height;
	encoder.input_components = 3;
	encoder.in_color_space = JCS_YCbCr;
	jpeg_set_defaults(&encoder);
	encoder.comp_info[0].h_samp_factor = 2;
	encoder.comp_info[0].v_samp_factor = 1;
	encoder.comp_info[1].h_samp_factor = 1;
	encoder.comp_info[1].v_samp_factor = 1;
	encoder.comp_info[2].h_samp_factor = 1;
	encoder.comp_info[2].v_samp_factor = 1;
	jpeg_set_quality(&encoder, 85, TRUE);
	encoder.restart_interval = restart_interval;
	jpeg_start_compress(&encoder, TRUE);
	unsigned char *row = malloc((size_t)width * 3);
	CHECK(row != NULL);
	while (encoder.next_scanline < encoder.image_height) {
		for (int x = 0; x < width; x++) {
			row[3 * x + 0] = (unsigned char)((x * 73 + encoder.next_scanline * 31) & 255);
			row[3 * x + 1] = 128;
			row[3 * x + 2] = 128;
		}
		JSAMPROW rows[] = {row};
		CHECK(jpeg_write_scanlines(&encoder, rows, 1) == 1);
	}
	free(row);
	jpeg_finish_compress(&encoder);
	jpeg_destroy_compress(&encoder);
	return data;
}

static size_t find_scan_start(const unsigned char *data, size_t size)
{
	size_t pos = 2;
	while (pos + 4 <= size) {
		CHECK(data[pos] == 0xff);
		while (pos < size && data[pos] == 0xff)
			pos++;
		CHECK(pos + 3 <= size);
		unsigned char marker = data[pos++];
		size_t seg_len = ((size_t)data[pos] << 8) | data[pos + 1];
		CHECK(seg_len >= 2 && seg_len <= size - pos);
		pos += seg_len;
		if (marker == 0xda)
			return pos;
	}
	CHECK(false);
	return 0;
}

static unsigned char *insert_app1_thumbnail(const unsigned char *src, size_t src_len, size_t *out_len)
{
	const unsigned char app[] = {0xff, 0xe1, 0, 10, 0xff, 0xd8, 1, 2, 0xff, 0xd9, 3, 4};
	unsigned char *buf = malloc(src_len + sizeof app);
	CHECK(buf != NULL);
	memcpy(buf, src, 2);
	memcpy(buf + 2, app, sizeof app);
	memcpy(buf + 2 + sizeof app, src + 2, src_len - 2);
	*out_len = src_len + sizeof app;
	return buf;
}

static unsigned char *strip_marker_segments(const unsigned char *src, size_t src_len,
	unsigned char drop_marker, size_t *out_len)
{
	unsigned char *buf = malloc(src_len);
	CHECK(buf != NULL && src_len >= 4 && src[0] == 0xff && src[1] == 0xd8);
	size_t in_pos = 2, out_pos = 2;
	buf[0] = 0xff;
	buf[1] = 0xd8;
	while (in_pos + 4 <= src_len) {
		size_t start = in_pos;
		CHECK(src[in_pos] == 0xff);
		while (in_pos < src_len && src[in_pos] == 0xff)
			in_pos++;
		unsigned char marker = src[in_pos++];
		size_t seg_len = ((size_t)src[in_pos] << 8) | src[in_pos + 1];
		CHECK(seg_len >= 2 && seg_len <= src_len - in_pos);
		in_pos += seg_len;
		if (marker != drop_marker) {
			memcpy(buf + out_pos, src + start, in_pos - start);
			out_pos += in_pos - start;
		}
		if (marker == 0xda) {
			memcpy(buf + out_pos, src + in_pos, src_len - in_pos);
			out_pos += src_len - in_pos;
			break;
		}
	}
	*out_len = out_pos;
	return buf;
}

static void advance_past_startup(rift_sensor_ctx *sensor, ohmd_video_frame *good_idle)
{
	rift_sensor_analysis_frame frame = { .vframe = good_idle };
	for (unsigned i = 0; i < JPEG_IDLE_STARTUP_FULL; i++) {
		CHECK(!init_frame_analyse(sensor, &frame, RIFT_MAX_TRACKED_DEVICES));
	}
	CHECK(sensor->jpeg_idle_inited && sensor->jpeg_idle_full_remaining == 0 &&
		sensor->jpeg_idle_tier1_streak == 0);
}

static void jpeg_quality(bool corrupt)
{
	ohmd_context ctx = {0};
	ohmd_monotonic_init(&ctx);
	rift_sensor_device dev = {0};
	dev.calib.width = dev.calib.height = 128;
	rift_sensor_ctx sensor = { .ohmd_ctx = &ctx, .dev = &dev };
	unsigned long size = 0;
	unsigned char *data = encode_image(&size, 0);
	ohmd_video_frame input = { .format = OHMD_VIDEO_FRAME_FORMAT_JPEG,
		.width = 128, .height = 128, .stride = 128, .data = data,
		.data_size = size, .data_block_size = size, .pts = 123, .start_ts = 456 };
	ohmd_jpeg_decoder *decoder = ohmd_jpeg_decoder_new(&ctx);
	CHECK(decoder != NULL);
	if (corrupt) {
		/* Retain a valid JPEG header and EOI, but remove half the entropy data.
		 * libjpeg can conceal this with invented rows and still return success. */
		input.data_size = size / 2;
		data[input.data_size - 2] = 0xff;
		data[input.data_size - 1] = 0xd9;
	}
	for (int attempt = 0; attempt < 5; attempt++) {
		ohmd_video_frame *output = NULL;
		bool decoded = ohmd_jpeg_decoder_decode(decoder, &input, &output);
		CHECK(decoded == !corrupt);
		if (decoded) {
			CHECK(output != NULL && output->pts == 123 && output->start_ts == 456);
			rift_sensor_analysis_frame frame = { .vframe = output };
			CHECK(init_frame_analyse(&sensor, &frame, RIFT_MAX_TRACKED_DEVICES));
			output->data_size--;
			CHECK(!init_frame_analyse(&sensor, &frame, RIFT_MAX_TRACKED_DEVICES));
			output->data_size++;
			ohmd_video_frame_release(output);
		} else {
			CHECK(output == NULL);
		}
		CHECK(decoder->n_free_frames == decoder->n_alloced_frames);
	}
	/* A failed decode must neither leak a pooled output nor stall the decoder. */
	free(data);
	data = encode_image(&size, 0);
	input.data = data;
	input.data_size = input.data_block_size = size;
	ohmd_video_frame *output = NULL;
	CHECK(ohmd_jpeg_decoder_decode(decoder, &input, &output));
	CHECK(valid_raw_frame(&dev, output));
	ohmd_video_frame_release(output);
	CHECK(decoder->n_alloced_frames == 1 && decoder->n_free_frames == 1);
	input.width--;
	CHECK(!ohmd_jpeg_decoder_decode(decoder, &input, &output) && output == NULL);
	CHECK(decoder->n_free_frames == 1);
	ohmd_jpeg_decoder_free(decoder);
	free(data);
}

static int jpeg_deliveries;
static ohmd_video_frame *assembled_jpeg;

static void jpeg_assembled(rift_sensor_uvc_stream *stream, ohmd_video_frame *frame, void *data)
{
	(void)stream; (void)data;
	jpeg_deliveries++;
	assembled_jpeg = frame;
}

static void jpeg_packet(rift_sensor_uvc_stream *stream, unsigned identity, const unsigned char *data, size_t size)
{
	unsigned char *packet = calloc(1, size + 12);
	CHECK(packet != NULL);
	packet[0] = 12; packet[1] = 0x8c | (identity & 1); packet[2] = identity;
	memcpy(packet + 12, data, size);
	process_payload(stream, packet, size + 12);
	free(packet);
}

/* A valid APP1 contains thumbnail-like EOI bytes exactly at a USB packet boundary. */
static void jpeg_embedded_eoi(void)
{
	ohmd_context ctx = {0};
	ohmd_monotonic_init(&ctx);
	unsigned long size = 0;
	unsigned char *data = encode_image(&size, 0);
	const unsigned char app[] = {0xff, 0xe1, 0, 10, 0xff, 0xd8, 1, 2, 0xff, 0xd9, 3, 4};
	unsigned char *encoded = malloc(size + sizeof app);
	unsigned char *pixels = malloc(size + sizeof app);
	CHECK(encoded && pixels);
	memcpy(encoded, data, 2);
	memcpy(encoded + 2, app, sizeof app);
	memcpy(encoded + 2 + sizeof app, data + 2, size - 2);
	ohmd_video_frame buffer = {.data = pixels, .data_block_size = size + sizeof app};
	ohmd_video_frame *free_frames[] = {&buffer};
	rift_sensor_uvc_stream stream = {.ohmd_ctx = &ctx, .format = OHMD_VIDEO_FRAME_FORMAT_JPEG,
		.width = 128, .height = 128, .stride = 128, .frame_size = size + sizeof app,
		.have_frame_id = true, .frame_cb = jpeg_assembled, .frames_lock = ohmd_create_mutex(&ctx),
		.free_frames = free_frames, .n_free_frames = 1, .n_alloced_frames = 1};
	buffer.owner = &stream;
	CHECK(stream.frames_lock != NULL);
	ohmd_jpeg_decoder *decoder = ohmd_jpeg_decoder_new(&ctx);
	for (unsigned identity = 1; identity <= 3; identity++) {
		/* Split the segment length as well as the embedded EOI. */
		jpeg_packet(&stream, identity, encoded, 5);
		jpeg_packet(&stream, identity, encoded + 5, 7); /* ends at the thumbnail's FF D9 */
		CHECK(jpeg_deliveries == (int)identity - 1 && stream.cur_frame == &buffer);
		jpeg_packet(&stream, identity, encoded + 12, size + sizeof app - 13);
		CHECK(jpeg_deliveries == (int)identity - 1);
		jpeg_packet(&stream, identity, encoded + size + sizeof app - 1, 1); /* outer EOI */
		CHECK(jpeg_deliveries == (int)identity && assembled_jpeg == &buffer && stream.cur_frame == NULL);
		CHECK(buffer.data_size == size + sizeof app && !memcmp(buffer.data, encoded, buffer.data_size));
		ohmd_video_frame *decoded = NULL;
		CHECK(ohmd_jpeg_decoder_decode(decoder, &buffer, &decoded));
		CHECK(decoded->data_size == 128 * 128);
		ohmd_video_frame_release(decoded);
		rift_sensor_uvc_stream_release_frame(&buffer, &stream);
		CHECK(stream.n_free_frames == 1);
	}
	ohmd_jpeg_decoder_free(decoder);
	ohmd_destroy_mutex(stream.frames_lock);
	free(pixels); free(encoded); free(data);
}

enum jpeg_edit { PADDING, EXTRANEOUS, EXTRANEOUS_HEADER, TRUNCATED, MISSING_EOI, BAD_CODE, RESYNC, PROGRESSION };

/* Decodes an edited libjpeg image; the edits are what a USB 2 sensor's MJPEG may contain. */
static bool decode_edited(enum jpeg_edit edit, int *warnings, char *message, size_t message_size)
{
	ohmd_context ctx = {0};
	ohmd_monotonic_init(&ctx);
	unsigned long size = 0;
	unsigned char *data = encode_image_mode(&size, edit == RESYNC ? 1 : 0, edit == PROGRESSION, 128, 128);
	unsigned char *edited = calloc(1, size + 64);
	CHECK(edited != NULL && size > 1024 && data[size - 2] == 0xff && data[size - 1] == 0xd9);
	memcpy(edited, data, size);
	size_t edited_size = size;
	switch (edit) {
	case PADDING: /* zeros after EOI */
		edited_size += 32;
		break;
	case EXTRANEOUS: /* encoder padding between the last entropy byte and EOI */
		memset(edited + size - 2, 0x55, 16);
		memcpy(edited + size - 2 + 16, data + size - 2, 2);
		edited_size += 16;
		break;
	case EXTRANEOUS_HEADER: /* stray bytes between SOI and the next marker */
		memset(edited + 2, 0x12, 4);
		memcpy(edited + 6, data + 2, size - 2);
		edited_size += 4;
		break;
	case TRUNCATED: /* the last packets never arrived, EOF delivered the rest */
		edited_size = size * 6 / 10;
		break;
	case MISSING_EOI:
		edited_size = size - 2;
		break;
	case BAD_CODE: /* all-ones bits are no Huffman code; libjpeg-turbo warns near the end */
		for (int i = 0; i < 4; i++) {
			edited[size - 200 + 2 * i] = 0xff;
			edited[size - 200 + 2 * i + 1] = 0;
		}
		break;
	case PROGRESSION: { /* Remove the first (DC) scan, retain the valid later AC scans. */
		size_t begin = 2;
		while (begin + 4 < size && data[begin + 1] != 0xda)
			begin += 2 + ((unsigned)data[begin + 2] << 8) + data[begin + 3];
		CHECK(begin + 4 < size && data[begin] == 0xff && data[begin + 1] == 0xda);
		size_t end = begin + 2 + ((unsigned)data[begin + 2] << 8) + data[begin + 3];
		while (end + 1 < size) {
			if (data[end] == 0xff && data[end + 1] != 0 && data[end + 1] != 0xff &&
					(data[end + 1] < 0xd0 || data[end + 1] > 0xd7)) break;
			end++;
		}
		CHECK(end + 1 < size);
		memmove(edited + begin, data + end, size - end);
		edited_size -= end - begin;
		break;
	}
	case RESYNC: { /* a restart marker carries the wrong number */
		int seen = 0;
		for (size_t i = 400; i + 1 < size; i++)
			if (data[i] == 0xff && (data[i + 1] & 0xf8) == 0xd0 && ++seen == 3) {
				edited[i + 1] = 0xd0 | ((data[i + 1] + 4) & 7);
				break;
			}
		CHECK(seen == 3);
		break;
	}
	}
	ohmd_jpeg_decoder *decoder = ohmd_jpeg_decoder_new(&ctx);
	CHECK(decoder != NULL);
	ohmd_video_frame input = { .format = OHMD_VIDEO_FRAME_FORMAT_JPEG,
		.width = 128, .height = 128, .stride = 128, .data = edited,
		.data_size = edited_size, .data_block_size = size + 64 };
	ohmd_video_frame *output = NULL;
	bool decoded = ohmd_jpeg_decoder_decode(decoder, &input, &output);
	CHECK(decoded == (output != NULL));
	*warnings = ohmd_jpeg_decoder_warnings(decoder);
	snprintf(message, message_size, "%s", ohmd_jpeg_decoder_message(decoder));
	if (decoded) {
		rift_sensor_device dev = {0};
		dev.calib.width = dev.calib.height = 128;
		CHECK(valid_raw_frame(&dev, output));
		ohmd_video_frame_release(output);
	}
	CHECK(decoder->n_free_frames == decoder->n_alloced_frames);
	ohmd_jpeg_decoder_free(decoder);
	free(edited);
	free(data);
	return decoded;
}

static void jpeg_edit(enum jpeg_edit edit)
{
	int warnings = -1;
	char message[JMSG_LENGTH_MAX];
	bool decoded = decode_edited(edit, &warnings, message, sizeof message);
	printf("decoded=%d warnings=%d message=\"%s\"\n", decoded, warnings, message);
	switch (edit) {
	case PADDING:
		CHECK(decoded && warnings == 0);
		break;
	case EXTRANEOUS:
		CHECK(decoded && warnings == 1 && strstr(message, "extraneous bytes before marker 0xd9"));
		break;
	case EXTRANEOUS_HEADER:
		CHECK(!decoded && strstr(message, "extraneous bytes before marker 0xe0"));
		break;
	case TRUNCATED:
	case MISSING_EOI:
		CHECK(!decoded && strstr(message, "Premature end of JPEG file"));
		break;
	case BAD_CODE:
		CHECK(!decoded && strstr(message, "bad Huffman code"));
		break;
	case PROGRESSION:
		CHECK(!decoded && strstr(message, "progression"));
		break;
	case RESYNC:
		CHECK(!decoded && strstr(message, "instead of RST"));
		break;
	}
}

/* Only warnings that mean libjpeg filled in damaged data reject the image. */
static void jpeg_warning_codes(void)
{
	static const int concealing[] = { JWRN_JPEG_EOF, JWRN_HIT_MARKER, JWRN_HUFF_BAD_CODE, JWRN_MUST_RESYNC, JWRN_BOGUS_PROGRESSION,
#if JPEG_LIB_VERSION >= 70 || defined(C_ARITH_CODING_SUPPORTED) || defined(D_ARITH_CODING_SUPPORTED)
		JWRN_ARITH_BAD_CODE,
#endif
	};
	static const int harmless[] = { JWRN_JFIF_MAJOR, JWRN_ADOBE_XFORM, JWRN_BOGUS_ICC };
	struct jpeg_error_mgr err = {0};
	for (size_t i = 0; i < sizeof concealing / sizeof *concealing; i++) {
		err.msg_code = concealing[i];
		CHECK(jpeg_warning_conceals_damage(&err));
	}
	for (size_t i = 0; i < sizeof harmless / sizeof *harmless; i++) {
		err.msg_code = harmless[i];
		CHECK(!jpeg_warning_conceals_damage(&err));
	}
	err.msg_code = JWRN_EXTRANEOUS_DATA;
	err.msg_parm.i[1] = JPEG_EOI;
	CHECK(!jpeg_warning_conceals_damage(&err));
	err.msg_parm.i[1] = 0xc4; /* before a Huffman table */
	CHECK(jpeg_warning_conceals_damage(&err));
}

static void keep_input(ohmd_video_frame *frame, void *owner)
{ (void)frame; (void)owner; }

/* Decode failures and accepted warnings: at most one line per sensor every 10 s. */
static void jpeg_counters(void)
{
	ohmd_context ctx = {0};
	ohmd_monotonic_init(&ctx);
	rift_sensor_device dev = {0};
	dev.calib.width = dev.calib.height = 128;
	dev.cv1touch_video_format = OHMD_CV1TOUCH_VIDEO_JPEG;
	rift_sensor_ctx sensor = { .ohmd_ctx = &ctx, .dev = &dev };
	unsigned long size = 0;
	unsigned char *data = encode_image(&size, 0);
	ohmd_video_frame input = { .format = OHMD_VIDEO_FRAME_FORMAT_JPEG,
		.width = 128, .height = 128, .stride = 128, .data = data,
		.data_size = size / 2, .data_block_size = size, .releasefn = count_release };
	rift_sensor_analysis_frame frame = { .vframe = &input };
	CHECK(!init_frame_analyse(&sensor, &frame, RIFT_MAX_TRACKED_DEVICES));
	CHECK(dev.cv1touch_frames_dropped == 1 && dev.cv1touch_frames_decoded == 0);
	CHECK(frame.vframe == &input && releases == 0);
	input.data_size = size;
	CHECK(init_frame_analyse(&sensor, &frame, RIFT_MAX_TRACKED_DEVICES));
	CHECK(dev.cv1touch_frames_dropped == 1 && dev.cv1touch_frames_decoded == 1);
	CHECK(frame.vframe->format == OHMD_VIDEO_FRAME_FORMAT_GRAY8 && releases == 1);
	CHECK(dev.cv1touch_video_format == OHMD_CV1TOUCH_VIDEO_JPEG);
	ohmd_video_frame_release(frame.vframe);
	/* Decodable pixels with the wrong camera layout must not count as decoded. */
	dev.calib.width = 127;
	frame.vframe = &input;
	CHECK(!init_frame_analyse(&sensor, &frame, RIFT_MAX_TRACKED_DEVICES));
	CHECK(dev.cv1touch_frames_dropped == 2 && dev.cv1touch_frames_decoded == 1);
	CHECK(frame.vframe != &input && releases == 2);
	ohmd_video_frame_release(frame.vframe);
	dev.calib.width = 128;
	frame.vframe = &input;
	CHECK(init_frame_analyse(&sensor, &frame, RIFT_MAX_TRACKED_DEVICES));
	CHECK(dev.cv1touch_frames_dropped == 2 && dev.cv1touch_frames_decoded == 2 && releases == 3);
	ohmd_video_frame_release(frame.vframe);
	CHECK(sensor.cv1touch_frames_received == 0); /* Analysis is not acquisition. */
	ohmd_jpeg_decoder_free(sensor.jpeg_decoder);
	free(data);
}

static void jpeg_idle_validate(void)
{
	ohmd_context ctx = {0};
	ohmd_monotonic_init(&ctx);
	rift_sensor_device dev = {0};
	dev.calib.width = dev.calib.height = 128;
	dev.cv1touch_video_format = OHMD_CV1TOUCH_VIDEO_JPEG;
	rift_sensor_ctx sensor = { .ohmd_ctx = &ctx, .dev = &dev };
	unsigned long size = 0;
	unsigned char *data = encode_image(&size, 0);
	ohmd_video_frame input = { .format = OHMD_VIDEO_FRAME_FORMAT_JPEG,
		.width = 128, .height = 128, .stride = 128, .data = data,
		.data_size = size, .data_block_size = size, .cv1touch_idle = true,
		.releasefn = count_release };
	rift_sensor_analysis_frame frame = { .vframe = &input };
	releases = 0;

	/* Valid idle JPEG increments frames_decoded without allocating a GRAY8 frame or analysing. */
	CHECK(!init_frame_analyse(&sensor, &frame, RIFT_MAX_TRACKED_DEVICES));
	CHECK(dev.cv1touch_frames_decoded == 1 && dev.cv1touch_frames_dropped == 0);
	CHECK(frame.vframe == &input && releases == 0);

	/* Truncated idle JPEG is caught by validation and counted as dropped. */
	input.data_size = size / 2;
	CHECK(!init_frame_analyse(&sensor, &frame, RIFT_MAX_TRACKED_DEVICES));
	CHECK(dev.cv1touch_frames_decoded == 1 && dev.cv1touch_frames_dropped == 1);
	CHECK(frame.vframe == &input && releases == 0);

	/* Decodable idle JPEG with mismatched camera layout is dropped, not counted decoded. */
	input.data_size = size;
	dev.calib.width = 127;
	CHECK(!init_frame_analyse(&sensor, &frame, RIFT_MAX_TRACKED_DEVICES));
	CHECK(dev.cv1touch_frames_decoded == 1 && dev.cv1touch_frames_dropped == 2);
	dev.calib.width = 128;

	/* First active frame after idle resets back to full 1:1 GRAY8 decode and preserves after_idle. */
	input.cv1touch_idle = false;
	input.cv1touch_after_idle = true;
	frame.vframe = &input;
	CHECK(init_frame_analyse(&sensor, &frame, RIFT_MAX_TRACKED_DEVICES));
	CHECK(dev.cv1touch_frames_decoded == 2 && dev.cv1touch_frames_dropped == 2);
	CHECK(frame.vframe != &input && releases == 1);
	CHECK(frame.vframe->format == OHMD_VIDEO_FRAME_FORMAT_GRAY8);
	CHECK(frame.vframe->width == 128 && frame.vframe->height == 128 && frame.vframe->stride == 128);
	CHECK(frame.vframe->cv1touch_after_idle && !frame.vframe->cv1touch_idle);
	ohmd_video_frame_release(frame.vframe);

	ohmd_jpeg_decoder_free(sensor.jpeg_decoder);
	free(data);
}

static void jpeg_summary(void)
{
	ohmd_context ctx = {0};
	ohmd_monotonic_init(&ctx);
	rift_sensor_device dev = {0};
	dev.calib.width = dev.calib.height = 128;
	rift_sensor_ctx sensor = { .ohmd_ctx = &ctx, .dev = &dev, .id = 3 };
	unsigned long size = 0;
	unsigned char *good = encode_image(&size, 0);
	unsigned char *padded = calloc(1, size + 16);
	CHECK(padded != NULL);
	memcpy(padded, good, size - 2);
	memset(padded + size - 2, 0x55, 16);
	memcpy(padded + size + 14, good + size - 2, 2);
	ohmd_video_frame input = { .format = OHMD_VIDEO_FRAME_FORMAT_JPEG,
		.width = 128, .height = 128, .stride = 128, .data = good,
		.data_block_size = size + 16, .releasefn = keep_input };

	/* The engine's log goes to stdout in this unity build; a pipe holds these few lines. */
	int pipe_fds[2];
	CHECK(pipe(pipe_fds) == 0 && fcntl(pipe_fds[0], F_SETFL, O_NONBLOCK) == 0);
	fflush(stdout);
	int saved_stdout = dup(1);
	CHECK(saved_stdout >= 0 && dup2(pipe_fds[1], 1) == 1);

	uint64_t second = 1000000000;
	rift_sensor_analysis_frame frame = {0};
#define DECODE(image, bytes, ts, ok) do { \
		input.data = (image); \
		input.data_size = (bytes); \
		input.start_ts = (ts); \
		frame.vframe = &input; \
		CHECK(decode_frame(&sensor, &frame) == (ok)); \
		if (ok) \
			ohmd_video_frame_release(frame.vframe); \
	} while (0)
	for (int i = 0; i < 5; i++)
		DECODE(good, size / 2, 100 * second + i * second / 50, false);
	DECODE(padded, size + 16, 101 * second, true);
	CHECK(sensor.jpeg_failed == 5 && sensor.jpeg_warned == 1);
	DECODE(good, size, 109 * second, true);
	CHECK(sensor.jpeg_failed == 5 && sensor.jpeg_warned == 1);
	DECODE(good, size, 110 * second, true);
	CHECK(sensor.jpeg_failed == 0 && sensor.jpeg_warned == 0);

	for (int i = 0; i < 20; i++)
		DECODE(good, size / 2, 111 * second + i * second / 50, false);
	DECODE(good, size, 121 * second, true);
	DECODE(padded, size + 16, 122 * second, true);
	DECODE(padded, size + 16, 125 * second, true);
	DECODE(good, size, 132 * second, true);
#undef DECODE

	fflush(stdout);
	CHECK(dup2(saved_stdout, 1) == 1);
	close(saved_stdout);
	static char log[8192];
	ssize_t n = read(pipe_fds[0], log, sizeof log - 1);
	log[n > 0 ? n : 0] = 0;
	close(pipe_fds[0]);
	close(pipe_fds[1]);
	fputs(log, stdout);
	CHECK(strstr(log, "Sensor 3 video: discarded 5 damaged images in the last 10 s (5 could not be decoded), "
		"and kept 1 despite decoder warnings; latest decoder message: Corrupt JPEG data: "));
	CHECK(strstr(log, "Sensor 3 video: discarded 20 damaged images in the last 10 s (20 could not be decoded); "
		"latest decoder message: Premature end of JPEG file"));
	CHECK(strstr(log, "Sensor 3 video: kept 2 images despite decoder warnings in the last 10 s; latest decoder message: Corrupt JPEG data: "));
	int lines = 0;
	for (const char *at = log; (at = strstr(at, "Sensor 3 video:")) != NULL; at++)
		lines++;
	CHECK(lines == 3);
	ohmd_jpeg_decoder_free(sensor.jpeg_decoder);
	free(padded);
	free(good);
}

/* Scenario 1: valid DRI=0 and DRI=80 4:2:2 / GRAY8 JPEGs (including embedded APP1 thumbnail EOI,
 * FF fill bytes, absent DHT, and progressive SOF2 deferral) plus structural header/bound guards. */
static void jpeg_tier1_valid(void)
{
	ohmd_context ctx = {0};
	ohmd_monotonic_init(&ctx);
	ohmd_jpeg_decoder *decoder = ohmd_jpeg_decoder_new(&ctx);
	CHECK(decoder != NULL);

	/* Valid 1280x960 4:2:2 YCbCr with DRI=0 and DRI=80, with and without embedded APP1 thumbnail EOI. */
	static const unsigned dris[] = {0, 80, 10000};
	for (size_t i = 0; i < sizeof dris / sizeof *dris; i++) {
		unsigned long sz = 0;
		unsigned char *raw = encode_ycbcr422_image(&sz, dris[i], 1280, 960);
		size_t app_sz = 0;
		unsigned char *with_app = insert_app1_thumbnail(raw, sz, &app_sz);
		ohmd_video_frame f1 = { .format = OHMD_VIDEO_FRAME_FORMAT_JPEG,
			.width = 1280, .height = 960, .stride = 1280,
			.data = raw, .data_size = sz, .data_block_size = sz };
		ohmd_video_frame f2 = { .format = OHMD_VIDEO_FRAME_FORMAT_JPEG,
			.width = 1280, .height = 960, .stride = 1280,
			.data = with_app, .data_size = app_sz, .data_block_size = app_sz };
		CHECK(ohmd_jpeg_decoder_validate_structure(&f1));
		CHECK(ohmd_jpeg_decoder_validate(decoder, &f1));
		CHECK(ohmd_jpeg_decoder_validate_structure(&f2));
		CHECK(ohmd_jpeg_decoder_validate(decoder, &f2));
		free(with_app);
		free(raw);
	}

	/* Valid 128x128 GRAY8 with DRI=0 and DRI=16 (with APP1 thumbnail EOI and FF fill bytes). */
	for (int d = 0; d < 2; d++) {
		unsigned long sz = 0;
		unsigned char *raw = encode_image(&sz, d ? 16 : 0);
		size_t app_sz = 0;
		unsigned char *with_app = insert_app1_thumbnail(raw, sz, &app_sz);
		/* Insert extra 0xFF fill bytes before EOI (valid per ITU-T T.81). */
		unsigned char *filled = malloc(app_sz + 3);
		CHECK(filled != NULL);
		memcpy(filled, with_app, app_sz - 2);
		filled[app_sz - 2] = 0xff;
		filled[app_sz - 1] = 0xff;
		filled[app_sz + 0] = 0xff;
		filled[app_sz + 1] = 0xff;
		filled[app_sz + 2] = 0xd9;
		ohmd_video_frame f = { .format = OHMD_VIDEO_FRAME_FORMAT_JPEG,
			.width = 128, .height = 128, .stride = 128,
			.data = filled, .data_size = app_sz + 3, .data_block_size = app_sz + 3 };
		CHECK(ohmd_jpeg_decoder_validate_structure(&f));
		CHECK(ohmd_jpeg_decoder_validate(decoder, &f));
		free(filled);
		free(with_app);
		free(raw);
	}

	/* Standard MJPEG without DHT is accepted by Tier 1 and libjpeg-turbo; missing DQT is rejected. */
	{
		unsigned long sz = 0;
		unsigned char *raw = encode_image(&sz, 16);
		size_t no_dht_sz = 0, no_dqt_sz = 0;
		unsigned char *no_dht = strip_marker_segments(raw, sz, 0xc4, &no_dht_sz);
		unsigned char *no_dqt = strip_marker_segments(raw, sz, 0xdb, &no_dqt_sz);
		ohmd_video_frame f_nodht = { .format = OHMD_VIDEO_FRAME_FORMAT_JPEG,
			.width = 128, .height = 128, .stride = 128,
			.data = no_dht, .data_size = no_dht_sz, .data_block_size = no_dht_sz };
		ohmd_video_frame f_nodqt = { .format = OHMD_VIDEO_FRAME_FORMAT_JPEG,
			.width = 128, .height = 128, .stride = 128,
			.data = no_dqt, .data_size = no_dqt_sz, .data_block_size = no_dqt_sz };
		CHECK(ohmd_jpeg_decoder_validate_structure(&f_nodht));
		CHECK(ohmd_jpeg_decoder_validate(decoder, &f_nodht));
		CHECK(!ohmd_jpeg_decoder_validate_structure(&f_nodqt));
		ohmd_jpeg_decoder *fresh = ohmd_jpeg_decoder_new(&ctx);
		CHECK(fresh != NULL);
		CHECK(!ohmd_jpeg_decoder_validate(fresh, &f_nodqt));
		ohmd_jpeg_decoder_free(fresh);
		free(no_dqt);
		free(no_dht);
		free(raw);
	}

	/* Non-baseline progressive SOF2 returns false from Tier 1 (defers to Tier 2, which accepts it). */
	{
		unsigned long sz = 0;
		unsigned char *prog = encode_image_mode(&sz, 0, true, 128, 128);
		ohmd_video_frame f = { .format = OHMD_VIDEO_FRAME_FORMAT_JPEG,
			.width = 128, .height = 128, .stride = 128,
			.data = prog, .data_size = sz, .data_block_size = sz };
		CHECK(!ohmd_jpeg_decoder_validate_structure(&f));
		CHECK(ohmd_jpeg_decoder_validate(decoder, &f));
		free(prog);
	}

	/* Dimension mismatch, stray header bytes, invalid bounds, and bad SOI fail Tier 1. */
	{
		unsigned long sz = 0;
		unsigned char *raw = encode_image(&sz, 0);
		ohmd_video_frame f = { .format = OHMD_VIDEO_FRAME_FORMAT_JPEG,
			.width = 128, .height = 128, .stride = 128,
			.data = raw, .data_size = sz, .data_block_size = sz };
		CHECK(!ohmd_jpeg_decoder_validate_structure(NULL));
		f.width = 127; f.stride = 127;
		CHECK(!ohmd_jpeg_decoder_validate_structure(&f));
		f.width = 128; f.stride = 128; f.data_block_size = sz - 1;
		CHECK(!ohmd_jpeg_decoder_validate_structure(&f));
		f.data_block_size = sz;
		raw[1] = 0x00; /* broken SOI */
		CHECK(!ohmd_jpeg_decoder_validate_structure(&f));
		raw[1] = 0xd8;
		/* Stray bytes before header marker (EXTRANEOUS_HEADER). */
		unsigned char *bad_hdr = malloc(sz + 4);
		CHECK(bad_hdr != NULL);
		memcpy(bad_hdr, raw, 2);
		memset(bad_hdr + 2, 0x12, 4);
		memcpy(bad_hdr + 6, raw + 2, sz - 2);
		f.data = bad_hdr; f.data_size = sz + 4; f.data_block_size = sz + 4;
		CHECK(!ohmd_jpeg_decoder_validate_structure(&f));
		free(bad_hdr);
		free(raw);
	}

	ohmd_jpeg_decoder_free(decoder);
}

/* Scenario 2: truncated DRI=80 frame with forged trailing FF D9 EOI is rejected on frame 1 by Tier 1. */
static void jpeg_tier1_forged_eoi(void)
{
	ohmd_context ctx = {0};
	ohmd_monotonic_init(&ctx);
	rift_sensor_device dev = {0};
	dev.calib.width = 1280;
	dev.calib.height = 960;
	dev.cv1touch_video_format = OHMD_CV1TOUCH_VIDEO_JPEG;
	rift_sensor_ctx sensor = { .ohmd_ctx = &ctx, .dev = &dev };

	unsigned long sz = 0;
	unsigned char *good = encode_ycbcr422_image(&sz, 80, 1280, 960);
	size_t scan = find_scan_start(good, sz);
	size_t trunc_sz = scan + (sz - scan) / 2;
	CHECK(trunc_sz >= scan + 4);
	unsigned char *forged = malloc(trunc_sz);
	CHECK(forged != NULL);
	memcpy(forged, good, trunc_sz);
	forged[trunc_sz - 2] = 0xff;
	forged[trunc_sz - 1] = 0xd9;

	ohmd_video_frame good_f = { .format = OHMD_VIDEO_FRAME_FORMAT_JPEG,
		.width = 1280, .height = 960, .stride = 1280,
		.data = good, .data_size = sz, .data_block_size = sz,
		.cv1touch_idle = true, .releasefn = keep_input };
	ohmd_video_frame forged_f = good_f;
	forged_f.data = forged;
	forged_f.data_size = trunc_sz;
	forged_f.data_block_size = trunc_sz;

	CHECK(ohmd_jpeg_decoder_validate_structure(&good_f));
	CHECK(!ohmd_jpeg_decoder_validate_structure(&forged_f));

	/* Enter steady-state Tier 1 idle mode (after startup checks + 1 clean Tier 1 frame). */
	advance_past_startup(&sensor, &good_f);
	rift_sensor_analysis_frame frame = { .vframe = &good_f };
	CHECK(!init_frame_analyse(&sensor, &frame, RIFT_MAX_TRACKED_DEVICES));
	CHECK(sensor.jpeg_idle_tier1_streak == 1 && dev.cv1touch_frames_decoded == JPEG_IDLE_STARTUP_FULL + 1);

	/* Forged EOI truncated frame is rejected immediately on frame 1 and escalates to suspect mode. */
	frame.vframe = &forged_f;
	CHECK(!init_frame_analyse(&sensor, &frame, RIFT_MAX_TRACKED_DEVICES));
	CHECK(dev.cv1touch_frames_decoded == JPEG_IDLE_STARTUP_FULL + 1);
	CHECK(dev.cv1touch_frames_dropped == 1);
	CHECK(sensor.jpeg_idle_tier1_streak == 0);
	CHECK(sensor.jpeg_idle_full_remaining == JPEG_IDLE_SUSPECT_FRAMES);
	CHECK(sensor.jpeg_failed == 1 && ohmd_jpeg_decoder_message(sensor.jpeg_decoder)[0] != '\0');

	ohmd_jpeg_decoder_free(sensor.jpeg_decoder);
	free(forged);
	free(good);
}

/* Scenario 3: out-of-order RSTm and unstuffed 0xFF 0x55 garbage inside scan fail on frame 1 in Tier 1. */
static void jpeg_tier1_markers(void)
{
	ohmd_context ctx = {0};
	ohmd_monotonic_init(&ctx);
	rift_sensor_device dev = {0};
	dev.calib.width = dev.calib.height = 128;
	dev.cv1touch_video_format = OHMD_CV1TOUCH_VIDEO_JPEG;

	unsigned long sz = 0;
	unsigned char *good = encode_image(&sz, 16);
	size_t scan = find_scan_start(good, sz);

	/* Build out-of-order RSTm frame. */
	unsigned char *bad_rst = malloc(sz);
	CHECK(bad_rst != NULL);
	memcpy(bad_rst, good, sz);
	int seen_rst = 0;
	for (size_t i = scan; i + 1 < sz; i++) {
		if (bad_rst[i] == 0xff && (bad_rst[i + 1] & 0xf8) == 0xd0 && ++seen_rst == 3) {
			bad_rst[i + 1] = (unsigned char)(0xd0 | ((bad_rst[i + 1] + 4) & 7));
			break;
		}
	}
	CHECK(seen_rst == 3);

	/* Build unstuffed 0xFF 0x55 garbage inside scan (avoiding any existing marker bytes). */
	unsigned char *bad_garbage = malloc(sz);
	CHECK(bad_garbage != NULL);
	memcpy(bad_garbage, good, sz);
	size_t inject = 0;
	for (size_t i = scan + 16; i + 8 < sz - 2; i++) {
		if (bad_garbage[i - 1] != 0xff && bad_garbage[i] != 0xff &&
				bad_garbage[i + 1] != 0xff && bad_garbage[i + 2] != 0xff) {
			inject = i;
			break;
		}
	}
	CHECK(inject != 0);
	bad_garbage[inject] = 0xff;
	bad_garbage[inject + 1] = 0x55;

	/* Build invalid 0xFF 0xFF 0x00 fill-before-stuff, truncated, and missing-EOI frames. */
	unsigned char *bad_ff00 = malloc(sz);
	CHECK(bad_ff00 != NULL);
	memcpy(bad_ff00, good, sz);
	bad_ff00[inject] = 0xff;
	bad_ff00[inject + 1] = 0xff;
	bad_ff00[inject + 2] = 0x00;

	ohmd_video_frame good_f = { .format = OHMD_VIDEO_FRAME_FORMAT_JPEG,
		.width = 128, .height = 128, .stride = 128,
		.data = good, .data_size = sz, .data_block_size = sz,
		.cv1touch_idle = true, .releasefn = keep_input };
	ohmd_video_frame rst_f = good_f; rst_f.data = bad_rst;
	ohmd_video_frame garb_f = good_f; garb_f.data = bad_garbage;
	ohmd_video_frame ff00_f = good_f; ff00_f.data = bad_ff00;
	ohmd_video_frame trunc_f = good_f; trunc_f.data_size = sz / 2;
	ohmd_video_frame noeoi_f = good_f; noeoi_f.data_size = sz - 2;

	CHECK(ohmd_jpeg_decoder_validate_structure(&good_f));
	CHECK(!ohmd_jpeg_decoder_validate_structure(&rst_f));
	CHECK(!ohmd_jpeg_decoder_validate_structure(&garb_f));
	CHECK(!ohmd_jpeg_decoder_validate_structure(&ff00_f));
	CHECK(!ohmd_jpeg_decoder_validate_structure(&trunc_f));
	CHECK(!ohmd_jpeg_decoder_validate_structure(&noeoi_f));

	/* Both bad_rst and bad_garbage fail immediately on frame 1 in steady-state Tier 1 idle. */
	ohmd_video_frame *cases[2] = { &rst_f, &garb_f };
	for (int c = 0; c < 2; c++) {
		dev.cv1touch_frames_decoded = 0;
		dev.cv1touch_frames_dropped = 0;
		rift_sensor_ctx sensor = { .ohmd_ctx = &ctx, .dev = &dev };
		advance_past_startup(&sensor, &good_f);
		rift_sensor_analysis_frame frame = { .vframe = &good_f };
		CHECK(!init_frame_analyse(&sensor, &frame, RIFT_MAX_TRACKED_DEVICES));
		CHECK(sensor.jpeg_idle_tier1_streak == 1);

		frame.vframe = cases[c];
		CHECK(!init_frame_analyse(&sensor, &frame, RIFT_MAX_TRACKED_DEVICES));
		CHECK(dev.cv1touch_frames_decoded == JPEG_IDLE_STARTUP_FULL + 1);
		CHECK(dev.cv1touch_frames_dropped == 1);
		CHECK(sensor.jpeg_idle_tier1_streak == 0);
		CHECK(sensor.jpeg_idle_full_remaining == JPEG_IDLE_SUSPECT_FRAMES);
		ohmd_jpeg_decoder_free(sensor.jpeg_decoder);
	}

	/* RST marker inside a DRI=0 scan must also fail Tier 1. */
	{
		unsigned long sz0 = 0;
		unsigned char *good0 = encode_image(&sz0, 0);
		size_t scan0 = find_scan_start(good0, sz0);
		unsigned char *stray_rst = malloc(sz0);
		CHECK(stray_rst != NULL);
		memcpy(stray_rst, good0, sz0);
		size_t pos0 = 0;
		for (size_t i = scan0 + 16; i + 4 < sz0 - 2; i++) {
			if (stray_rst[i - 1] != 0xff && stray_rst[i] != 0xff && stray_rst[i + 1] != 0xff) {
				pos0 = i;
				break;
			}
		}
		CHECK(pos0 != 0);
		stray_rst[pos0] = 0xff;
		stray_rst[pos0 + 1] = 0xd0;
		ohmd_video_frame f0 = good_f;
		f0.data = stray_rst; f0.data_size = sz0; f0.data_block_size = sz0;
		CHECK(!ohmd_jpeg_decoder_validate_structure(&f0));
		free(stray_rst);
		free(good0);
	}

	free(bad_ff00);
	free(bad_garbage);
	free(bad_rst);
	free(good);
}

/* Scenario 4: pure Huffman BAD_CODE corruption caught on next Tier 2 sample (<= stride),
 * flips to suspect mode, rejects every subsequent bad frame, logs exact libjpeg summary,
 * returns to Tier 1 only after JPEG_IDLE_SUSPECT_FRAMES clean frames; progressive SOF2 defers cleanly. */
static void jpeg_idle_adaptive(void)
{
	ohmd_context ctx = {0};
	ohmd_monotonic_init(&ctx);
	rift_sensor_device dev = {0};
	dev.calib.width = dev.calib.height = 128;
	dev.cv1touch_video_format = OHMD_CV1TOUCH_VIDEO_JPEG;
	rift_sensor_ctx sensor = { .ohmd_ctx = &ctx, .dev = &dev, .id = 4 };

	unsigned long sz = 0;
	unsigned char *good = encode_image(&sz, 16);
	size_t scan = find_scan_start(good, sz);

	/* Build pure Huffman BAD_CODE frame with valid headers, DRI=16 RST count/order, and EOI. */
	unsigned char *bad = malloc(sz);
	CHECK(bad != NULL);
	memcpy(bad, good, sz);
	size_t spot = 0;
	for (size_t i = sz - 250; i >= scan + 16; i--) {
		bool clean = bad[i - 1] != 0xff && bad[i + 8] != 0xff;
		for (size_t k = 0; clean && k < 8; k++)
			if (bad[i + k] == 0xff)
				clean = false;
		if (clean) {
			spot = i;
			break;
		}
	}
	CHECK(spot != 0);
	for (int k = 0; k < 4; k++) {
		bad[spot + 2 * k] = 0xff;
		bad[spot + 2 * k + 1] = 0x00;
	}

	ohmd_video_frame good_f = { .format = OHMD_VIDEO_FRAME_FORMAT_JPEG,
		.width = 128, .height = 128, .stride = 128,
		.data = good, .data_size = sz, .data_block_size = sz,
		.cv1touch_idle = true, .releasefn = keep_input };
	ohmd_video_frame bad_f = good_f;
	bad_f.data = bad;

	/* Confirm BAD_CODE is invisible to Tier 1 structure scan but rejected by Tier 2 libjpeg. */
	CHECK(ohmd_jpeg_decoder_validate_structure(&bad_f));
	ohmd_jpeg_decoder *probe = ohmd_jpeg_decoder_new(&ctx);
	CHECK(probe != NULL && !ohmd_jpeg_decoder_validate(probe, &bad_f));
	CHECK(strstr(ohmd_jpeg_decoder_message(probe), "bad Huffman code") != NULL);
	ohmd_jpeg_decoder_free(probe);

	/* Capture stdout to verify exact 10 s libjpeg summary log. */
	int pipe_fds[2];
	CHECK(pipe(pipe_fds) == 0 && fcntl(pipe_fds[0], F_SETFL, O_NONBLOCK) == 0);
	fflush(stdout);
	int saved_stdout = dup(1);
	CHECK(saved_stdout >= 0 && dup2(pipe_fds[1], 1) == 1);

	uint64_t ts = 100ULL * 1000000000ULL;
	const uint64_t step_ns = 20000000ULL; /* 50 Hz */
	rift_sensor_analysis_frame frame = {0};

	/* 1) Startup runs JPEG_IDLE_STARTUP_FULL Tier 2 checks. */
	for (unsigned i = 0; i < JPEG_IDLE_STARTUP_FULL; i++) {
		good_f.start_ts = ts; ts += step_ns;
		frame.vframe = &good_f;
		CHECK(!init_frame_analyse(&sensor, &frame, RIFT_MAX_TRACKED_DEVICES));
		CHECK(sensor.jpeg_idle_full_remaining == JPEG_IDLE_STARTUP_FULL - 1u - i);
		CHECK(sensor.jpeg_idle_tier1_streak == 0);
	}
	CHECK(dev.cv1touch_frames_decoded == JPEG_IDLE_STARTUP_FULL && dev.cv1touch_frames_dropped == 0);

	/* 2) Steady-state idle: 49 Tier 1 frames then 1 Tier 2 sample, advancing frames_decoded on every frame. */
	for (unsigned i = 1; i < JPEG_IDLE_SAMPLE_STRIDE; i++) {
		good_f.start_ts = ts; ts += step_ns;
		frame.vframe = &good_f;
		CHECK(!init_frame_analyse(&sensor, &frame, RIFT_MAX_TRACKED_DEVICES));
		CHECK(sensor.jpeg_idle_tier1_streak == i && sensor.jpeg_idle_full_remaining == 0);
	}
	good_f.start_ts = ts; ts += step_ns;
	frame.vframe = &good_f;
	CHECK(!init_frame_analyse(&sensor, &frame, RIFT_MAX_TRACKED_DEVICES));
	CHECK(sensor.jpeg_idle_tier1_streak == 0 && sensor.jpeg_idle_full_remaining == 0);
	CHECK(dev.cv1touch_frames_decoded == JPEG_IDLE_STARTUP_FULL + JPEG_IDLE_SAMPLE_STRIDE);

	/* 3) Inject pure Huffman BAD_CODE: caught within <= JPEG_IDLE_SAMPLE_STRIDE frames. */
	unsigned caught_at = 0;
	for (unsigned i = 1; i <= JPEG_IDLE_SAMPLE_STRIDE; i++) {
		bad_f.start_ts = ts; ts += step_ns;
		frame.vframe = &bad_f;
		uint64_t prev_dropped = dev.cv1touch_frames_dropped;
		CHECK(!init_frame_analyse(&sensor, &frame, RIFT_MAX_TRACKED_DEVICES));
		if (dev.cv1touch_frames_dropped > prev_dropped) {
			caught_at = i;
			break;
		}
	}
	CHECK(caught_at > 0 && caught_at <= JPEG_IDLE_SAMPLE_STRIDE);
	CHECK(sensor.jpeg_idle_full_remaining == JPEG_IDLE_SUSPECT_FRAMES);
	CHECK(sensor.jpeg_idle_tier1_streak == 0);

	/* 4) Every subsequent bad frame in suspect mode is rejected immediately. */
	uint64_t decoded_before_burst = dev.cv1touch_frames_decoded;
	uint64_t dropped_before_burst = dev.cv1touch_frames_dropped;
	for (unsigned i = 0; i < 10; i++) {
		bad_f.start_ts = ts; ts += step_ns;
		frame.vframe = &bad_f;
		CHECK(!init_frame_analyse(&sensor, &frame, RIFT_MAX_TRACKED_DEVICES));
		CHECK(sensor.jpeg_idle_full_remaining == JPEG_IDLE_SUSPECT_FRAMES);
	}
	CHECK(dev.cv1touch_frames_decoded == decoded_before_burst);
	CHECK(dev.cv1touch_frames_dropped == dropped_before_burst + 10);

	/* 5) Must require JPEG_IDLE_SUSPECT_FRAMES consecutive clean frames before returning to Tier 1. */
	for (unsigned i = 1; i <= JPEG_IDLE_SUSPECT_FRAMES; i++) {
		good_f.start_ts = ts; ts += step_ns;
		frame.vframe = &good_f;
		CHECK(!init_frame_analyse(&sensor, &frame, RIFT_MAX_TRACKED_DEVICES));
		CHECK(sensor.jpeg_idle_tier1_streak == 0);
		CHECK(sensor.jpeg_idle_full_remaining == JPEG_IDLE_SUSPECT_FRAMES - i);
	}
	CHECK(sensor.jpeg_idle_full_remaining == 0);
	/* Next clean frame returns to Tier 1! */
	good_f.start_ts = ts; ts += step_ns;
	frame.vframe = &good_f;
	CHECK(!init_frame_analyse(&sensor, &frame, RIFT_MAX_TRACKED_DEVICES));
	CHECK(sensor.jpeg_idle_tier1_streak == 1 && sensor.jpeg_idle_full_remaining == 0);

	/* Advance clock past 10 s summary window and trigger a Tier 2 sample to flush the log summary. */
	ts += 11ULL * 1000000000ULL;
	for (unsigned i = 1; i < JPEG_IDLE_SAMPLE_STRIDE; i++) {
		good_f.start_ts = ts; ts += step_ns;
		frame.vframe = &good_f;
		CHECK(!init_frame_analyse(&sensor, &frame, RIFT_MAX_TRACKED_DEVICES));
	}
	CHECK(sensor.jpeg_idle_tier1_streak == 0 && sensor.jpeg_failed == 0);

	/* 6) Valid non-baseline progressive SOF2 in steady-state Tier 1 defers to Tier 2 and is accepted. */
	{
		unsigned long psz = 0;
		unsigned char *prog = encode_image_mode(&psz, 0, true, 128, 128);
		ohmd_video_frame prog_f = good_f;
		prog_f.data = prog; prog_f.data_size = psz; prog_f.data_block_size = psz;
		prog_f.start_ts = ts; ts += step_ns;
		uint64_t dec_before = dev.cv1touch_frames_decoded;
		uint64_t drop_before = dev.cv1touch_frames_dropped;
		frame.vframe = &prog_f;
		CHECK(!init_frame_analyse(&sensor, &frame, RIFT_MAX_TRACKED_DEVICES));
		CHECK(dev.cv1touch_frames_decoded == dec_before + 1);
		CHECK(dev.cv1touch_frames_dropped == drop_before);
		free(prog);
	}

	fflush(stdout);
	CHECK(dup2(saved_stdout, 1) == 1);
	close(saved_stdout);
	static char log[8192];
	ssize_t n = read(pipe_fds[0], log, sizeof log - 1);
	log[n > 0 ? n : 0] = 0;
	close(pipe_fds[0]);
	close(pipe_fds[1]);
	fputs(log, stdout);
	CHECK(strstr(log, "Sensor 4 video: discarded 11 damaged images in the last ") != NULL);
	CHECK(strstr(log, "bad Huffman code") != NULL);

	ohmd_jpeg_decoder_free(sensor.jpeg_decoder);
	free(bad);
	free(good);
}

/* Scenario 5: PADDING (bytes after EOI) and EXTRANEOUS (bytes before EOI) preserve pass/warning semantics. */
static void jpeg_idle_padding_extraneous(void)
{
	ohmd_context ctx = {0};
	ohmd_monotonic_init(&ctx);
	rift_sensor_device dev = {0};
	dev.calib.width = dev.calib.height = 128;
	dev.cv1touch_video_format = OHMD_CV1TOUCH_VIDEO_JPEG;
	rift_sensor_ctx sensor = { .ohmd_ctx = &ctx, .dev = &dev, .id = 5 };

	unsigned long sz = 0;
	unsigned char *good = encode_image(&sz, 16);
	unsigned char *padded = calloc(1, sz + 32);
	unsigned char *extra = calloc(1, sz + 16);
	CHECK(padded != NULL && extra != NULL);
	memcpy(padded, good, sz);
	memcpy(extra, good, sz - 2);
	memset(extra + sz - 2, 0x55, 16);
	memcpy(extra + sz + 14, good + sz - 2, 2);

	ohmd_video_frame good_f = { .format = OHMD_VIDEO_FRAME_FORMAT_JPEG,
		.width = 128, .height = 128, .stride = 128,
		.data = good, .data_size = sz, .data_block_size = sz,
		.cv1touch_idle = true, .releasefn = keep_input };
	ohmd_video_frame pad_f = good_f;
	pad_f.data = padded; pad_f.data_size = sz + 32; pad_f.data_block_size = sz + 32;
	ohmd_video_frame ext_f = good_f;
	ext_f.data = extra; ext_f.data_size = sz + 16; ext_f.data_block_size = sz + 16;

	CHECK(ohmd_jpeg_decoder_validate_structure(&pad_f));
	CHECK(ohmd_jpeg_decoder_validate_structure(&ext_f));

	advance_past_startup(&sensor, &good_f);

	/* PADDING across an entire Tier 1 + Tier 2 stride passes with 0 warnings and never enters suspect mode. */
	rift_sensor_analysis_frame frame = {0};
	uint64_t ts = 100ULL * 1000000000ULL;
	for (unsigned i = 0; i < JPEG_IDLE_SAMPLE_STRIDE; i++) {
		pad_f.start_ts = ts; ts += 20000000ULL;
		frame.vframe = &pad_f;
		CHECK(!init_frame_analyse(&sensor, &frame, RIFT_MAX_TRACKED_DEVICES));
		CHECK(sensor.jpeg_idle_full_remaining == 0 && sensor.jpeg_warned == 0);
	}
	CHECK(dev.cv1touch_frames_decoded == JPEG_IDLE_STARTUP_FULL + JPEG_IDLE_SAMPLE_STRIDE);
	CHECK(dev.cv1touch_frames_dropped == 0);

	/* EXTRANEOUS before EOI passes Tier 1 and on Tier 2 sample is kept with a warning and enters suspect mode. */
	for (unsigned i = 0; i < JPEG_IDLE_SAMPLE_STRIDE; i++) {
		ext_f.start_ts = ts; ts += 20000000ULL;
		frame.vframe = &ext_f;
		CHECK(!init_frame_analyse(&sensor, &frame, RIFT_MAX_TRACKED_DEVICES));
	}
	CHECK(dev.cv1touch_frames_decoded == JPEG_IDLE_STARTUP_FULL + 2 * JPEG_IDLE_SAMPLE_STRIDE);
	CHECK(dev.cv1touch_frames_dropped == 0);
	CHECK(sensor.jpeg_warned == 1 && sensor.jpeg_failed == 0);
	CHECK(sensor.jpeg_idle_full_remaining == JPEG_IDLE_SUSPECT_FRAMES);
	CHECK(strstr(ohmd_jpeg_decoder_message(sensor.jpeg_decoder), "extraneous bytes before marker 0xd9") != NULL);

	ohmd_jpeg_decoder_free(sensor.jpeg_decoder);
	free(extra);
	free(padded);
	free(good);
}

/* Scenario 6: idle -> active transition immediately runs full 1:1 GRAY8 decode and resets blobwatch history,
 * and active -> idle re-arms startup full Tier 2 checks. */
static void jpeg_idle_active_transition(void)
{
	ohmd_context ctx = {0};
	ohmd_monotonic_init(&ctx);
	rift_sensor_device dev = {0};
	dev.calib.width = dev.calib.height = 128;
	dev.cv1touch_video_format = OHMD_CV1TOUCH_VIDEO_JPEG;
	rift_sensor_ctx sensor = { .ohmd_ctx = &ctx, .dev = &dev };
	sensor.sensor_lock = ohmd_create_mutex(&ctx);
	sensor.fast_analysis_q_cond = ohmd_create_cond(&ctx);
	CHECK(sensor.sensor_lock && sensor.fast_analysis_q_cond);
	INIT_QUEUE(&sensor.capture_frame_q);
	INIT_QUEUE(&sensor.fast_analysis_q);
	INIT_QUEUE(&sensor.long_analysis_q);
	rift_sensor_analysis_frame slots[NUM_CAPTURE_BUFFERS] = {0};
	for (int i = 0; i < NUM_CAPTURE_BUFFERS; i++)
		PUSH_QUEUE(&sensor.capture_frame_q, &slots[i]);

	unsigned long sz = 0;
	unsigned char *good = encode_image(&sz, 16);
	ohmd_video_frame vframes[JPEG_IDLE_STARTUP_FULL + 3];
	memset(vframes, 0, sizeof vframes);
	for (size_t i = 0; i < sizeof vframes / sizeof *vframes; i++) {
		vframes[i].format = OHMD_VIDEO_FRAME_FORMAT_JPEG;
		vframes[i].width = 128;
		vframes[i].height = 128;
		vframes[i].stride = 128;
		vframes[i].data = good;
		vframes[i].data_size = sz;
		vframes[i].data_block_size = sz;
		vframes[i].cv1touch_idle = (i < JPEG_IDLE_STARTUP_FULL + 2);
		vframes[i].releasefn = count_release;
	}

	/* Deliver startup + 2 steady-state Tier 1 idle frames through frame_captured_cb -> fast_analysis_thread,
	 * followed by 1 active frame. Run fast_analysis_thread on a thread so cond_wait works naturally. */
	allow_tracker_release = true;
	releases = tracker_frames = tracker_releases = history_resets = bw_calls = 0;
	bw_last_w = bw_last_h = 0;
	inline_fast_sensor = &sensor;

	ohmd_thread *worker = ohmd_create_thread(&ctx, fast_analysis_thread, &sensor);
	CHECK(worker != NULL);
	for (size_t i = 0; i < JPEG_IDLE_STARTUP_FULL + 2; i++) {
		frame_captured_cb(&dev, &vframes[i], &sensor);
		/* Wait for this idle frame to finish before sending the next so none are reclaimed. */
		while (true) {
			ohmd_lock_mutex(sensor.sensor_lock);
			bool empty = sensor.fast_analysis_q.head == sensor.fast_analysis_q.tail &&
				__atomic_load_n(&dev.cv1touch_frames_decoded, __ATOMIC_RELAXED) == i + 1;
			ohmd_unlock_mutex(sensor.sensor_lock);
			if (empty)
				break;
			ohmd_sleep(0.001);
		}
	}
	/* Idle frames must have entered Tier 1, never reset blobwatch, and never run blobwatch_process. */
	CHECK(sensor.jpeg_idle_tier1_streak == 2 && sensor.jpeg_idle_full_remaining == 0);
	CHECK(history_resets == 0 && bw_calls == 0 && tracker_frames == 0);
	CHECK(sensor.idle_gap);

	/* Now deliver the first active frame: must reset blobwatch history once, decode 1:1 GRAY8, and analyse immediately. */
	frame_captured_cb(&dev, &vframes[JPEG_IDLE_STARTUP_FULL + 2], &sensor);
	ohmd_destroy_thread(worker);
	inline_fast_sensor = NULL;

	CHECK(history_resets == 1);
	CHECK(bw_calls == 1 && bw_last_w == 128 && bw_last_h == 128);
	CHECK(tracker_frames == 1);
	CHECK(dev.cv1touch_frames_decoded == JPEG_IDLE_STARTUP_FULL + 3 && dev.cv1touch_frames_dropped == 0);
	/* Active -> idle re-arms startup full Tier 2 checks. */
	CHECK(sensor.jpeg_idle_tier1_streak == 0 && sensor.jpeg_idle_full_remaining == JPEG_IDLE_STARTUP_FULL);

	allow_tracker_release = false;
	ohmd_jpeg_decoder_free(sensor.jpeg_decoder);
	ohmd_destroy_cond(sensor.fast_analysis_q_cond);
	ohmd_destroy_mutex(sensor.sensor_lock);
	free(good);
}
#endif

/* Verify sensor_images_wanted() is genuinely lock-free and preserves demand across transitions. */
static void sensor_demand_lockfree(void)
{
	ohmd_context ctx = {0};
	ohmd_monotonic_init(&ctx);
	rift_sensor_ctx sensor = { .ohmd_ctx = &ctx };
	strcpy(sensor.serial_no, "CAMERA1");

	/* With sensor_lock == NULL, any mutex acquisition inside sensor_images_wanted() would crash. */
	CHECK(sensor_images_wanted(&sensor));
	rift_sensor_set_images_wanted(&sensor, false);
	CHECK(!sensor_images_wanted(&sensor));

	/* Now attach a real non-recursive mutex and test transitions plus calls while sensor_lock is HELD. */
	sensor.sensor_lock = ohmd_create_mutex(&ctx);
	CHECK(sensor.sensor_lock != NULL);
	ohmd_cv1touch_sensor_pose pose = { .serial = "CAMERA1", .orient = {0, 0, 0, 1}, .pos = {0, 0, 1} };
	CHECK(rift_sensor_set_cv1touch_pose(&sensor, &pose));
	CHECK(sensor.image_demand_active && sensor_images_wanted(&sensor));

	/* Calling sensor_images_wanted() while holding sensor_lock must never deadlock. */
	ohmd_lock_mutex(sensor.sensor_lock);
	CHECK(sensor_images_wanted(&sensor));
	ohmd_unlock_mutex(sensor.sensor_lock);

	/* Bidirectional handoff: have_pending_pose -> pending_clear with inspection mask. */
	CHECK(rift_sensor_clear_cv1touch_pose(&sensor, "CAMERA1", 0, 0x2));
	CHECK(sensor.image_demand_active && sensor_images_wanted(&sensor));

	/* Apply pending clear -> pf.inspection_mask keeps image_demand_active true. */
	ohmd_lock_mutex(sensor.sensor_lock);
	apply_pending_pose(&sensor);
	CHECK(sensor.pf.inspection_mask == 0x2 && !sensor.pending_clear);
	CHECK(sensor.image_demand_active && sensor_images_wanted(&sensor));
	ohmd_unlock_mutex(sensor.sensor_lock);

	/* Apply pose clears inspection_mask and drops image_demand_active cleanly back to false. */
	CHECK(rift_sensor_set_cv1touch_pose(&sensor, &pose));
	ohmd_lock_mutex(sensor.sensor_lock);
	apply_pending_pose(&sensor);
	CHECK(sensor.pf.inspection_mask == 0 && !sensor.have_pending_pose);
	CHECK(!sensor.image_demand_active && !sensor_images_wanted(&sensor));
	ohmd_unlock_mutex(sensor.sensor_lock);

	/* long_analysis_finished clears demand when no pending work remains. */
	ohmd_lock_mutex(sensor.sensor_lock);
	__atomic_store_n(&sensor.long_analysis_busy, true, __ATOMIC_RELAXED);
	update_image_demand_locked(&sensor);
	CHECK(sensor.image_demand_active && sensor_images_wanted(&sensor));
	long_analysis_finished(&sensor);
	CHECK(!sensor.image_demand_active && !sensor_images_wanted(&sensor));
	ohmd_unlock_mutex(sensor.sensor_lock);

	/* accept_from_ns: future -> wanted, past -> unwanted, 0 -> unwanted (without locking). */
	uint64_t now = ohmd_monotonic_get(&ctx);
	rift_sensor_accept_frames_from(&sensor, now + 60ULL * ohmd_monotonic_per_sec(&ctx));
	ohmd_lock_mutex(sensor.sensor_lock);
	CHECK(sensor_images_wanted(&sensor));
	ohmd_unlock_mutex(sensor.sensor_lock);
	rift_sensor_accept_frames_from(&sensor, 1);
	CHECK(!sensor_images_wanted(&sensor));
	rift_sensor_accept_frames_from(&sensor, 0);
	CHECK(!sensor_images_wanted(&sensor));

	ohmd_destroy_mutex(sensor.sensor_lock);
}

int main(int argc, char **argv)
{
	CHECK(argc == 2);
	if (!strcmp(argv[1], "layout")) raw_layout();
	else if (!strcmp(argv[1], "capture-guard")) capture_guard();
	else if (!strcmp(argv[1], "demand-lockfree")) sensor_demand_lockfree();
#if HAVE_LIBJPEG
	else if (!strcmp(argv[1], "jpeg")) jpeg_quality(false);
	else if (!strcmp(argv[1], "jpeg-corrupt")) jpeg_quality(true);
	else if (!strcmp(argv[1], "jpeg-padding")) jpeg_edit(PADDING);
	else if (!strcmp(argv[1], "jpeg-extraneous")) jpeg_edit(EXTRANEOUS);
	else if (!strcmp(argv[1], "jpeg-extraneous-header")) jpeg_edit(EXTRANEOUS_HEADER);
	else if (!strcmp(argv[1], "jpeg-truncated")) jpeg_edit(TRUNCATED);
	else if (!strcmp(argv[1], "jpeg-missing-eoi")) jpeg_edit(MISSING_EOI);
	else if (!strcmp(argv[1], "jpeg-bad-code")) jpeg_edit(BAD_CODE);
	else if (!strcmp(argv[1], "jpeg-resync")) jpeg_edit(RESYNC);
	else if (!strcmp(argv[1], "jpeg-warning-codes")) jpeg_warning_codes();
	else if (!strcmp(argv[1], "jpeg-summary")) jpeg_summary();
	else if (!strcmp(argv[1], "jpeg-counters")) jpeg_counters();
	else if (!strcmp(argv[1], "jpeg-idle-validate")) jpeg_idle_validate();
	else if (!strcmp(argv[1], "jpeg-embedded-eoi")) jpeg_embedded_eoi();
	else if (!strcmp(argv[1], "jpeg-progression")) jpeg_edit(PROGRESSION);
	else if (!strcmp(argv[1], "jpeg-tier1-valid")) jpeg_tier1_valid();
	else if (!strcmp(argv[1], "jpeg-tier1-forged-eoi")) jpeg_tier1_forged_eoi();
	else if (!strcmp(argv[1], "jpeg-tier1-markers")) jpeg_tier1_markers();
	else if (!strcmp(argv[1], "jpeg-idle-adaptive")) jpeg_idle_adaptive();
	else if (!strcmp(argv[1], "jpeg-idle-padding-extraneous")) jpeg_idle_padding_extraneous();
	else if (!strcmp(argv[1], "jpeg-idle-active-transition")) jpeg_idle_active_transition();
#endif
	else CHECK(false);
	puts("test_sensor_frame_quality: ok");
	return 0;
}
