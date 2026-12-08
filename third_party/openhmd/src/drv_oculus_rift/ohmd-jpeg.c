/*
 * OpenHMD JPEG video frame decoding
 * Copyright 2021 Jan Schmidt
 * SPDX-License-Identifier: BSL-1.0
 */
#include "../log-output.h"
#include "../ohmd-assert.h"
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <setjmp.h>
#include <errno.h>

#include "ohmd-jpeg.h"

#include "jpeglib.h"
#include "jerror.h"

#define MAX_QUEUE_FRAMES 4

typedef struct ohmd_jpeg_decoder_err ohmd_jpeg_decoder_err;

struct ohmd_jpeg_decoder_err {
	struct jpeg_error_mgr base;

	/* The latest warning or failure, kept for the sensor's log summary */
	char error_msg[JMSG_LENGTH_MAX];
	/* Warnings accepted while decoding the current image */
	int warnings;
	jmp_buf setjmp_buffer;
};

struct ohmd_jpeg_decoder {
	ohmd_context *ohmd_ctx;

	struct jpeg_decompress_struct cinfo;
	ohmd_jpeg_decoder_err err_mgr;

	ohmd_mutex *frames_lock;

	ohmd_video_frame **free_frames;
	int n_free_frames;

	ohmd_video_frame **alloced_frames;
	int n_alloced_frames;

	/* Scratch scanline strip reused by ohmd_jpeg_decoder_validate (1/8-scale DC decode) */
	unsigned char *validate_buf;
	size_t validate_buf_size;
};

/* Error handling */
METHODDEF (void) handle_jpeg_error(j_common_ptr cinfo)
{
	ohmd_jpeg_decoder_err *err_mgr = (ohmd_jpeg_decoder_err *) cinfo->err;

	( *(cinfo->err->format_message) ) (cinfo, err_mgr->error_msg);

	/* Jump to the setjmp point */
	longjmp(err_mgr->setjmp_buffer, 1);
}

METHODDEF (void) handle_output_message(j_common_ptr cinfo)
{
	return;
}

/* libjpeg reports damaged input as a warning and keeps decoding, filling in what is missing.
 * Invented pixels are not camera observations. Other warnings leave the pixels intact. */
static bool jpeg_warning_conceals_damage(const struct jpeg_error_mgr *err)
{
	switch (err->msg_code) {
	case JWRN_JPEG_EOF: /* the data ran out: the memory source substitutes an EOI */
	case JWRN_HIT_MARKER:
	case JWRN_HUFF_BAD_CODE:
	case JWRN_MUST_RESYNC:
	case JWRN_BOGUS_PROGRESSION:
#if JPEG_LIB_VERSION >= 70 || defined(C_ARITH_CODING_SUPPORTED) || defined(D_ARITH_CODING_SUPPORTED)
	case JWRN_ARITH_BAD_CODE:
#endif
		return true;
	case JWRN_EXTRANEOUS_DATA:
		/* Padding before EOI is skipped after the whole image was decoded. */
		return err->msg_parm.i[1] != JPEG_EOI;
	default:
		return false;
	}
}

METHODDEF (void) handle_emit_message (j_common_ptr cinfo, int msg_level)
{
	ohmd_jpeg_decoder_err *err_mgr = (ohmd_jpeg_decoder_err *) cinfo->err;

	/* Non-negative levels are trace messages */
	if (msg_level >= 0)
		return;
	if (jpeg_warning_conceals_damage(cinfo->err))
		handle_jpeg_error(cinfo);
	err_mgr->warnings++;
	( *(cinfo->err->format_message) ) (cinfo, err_mgr->error_msg);
}

static void
ohmd_jpeg_release_frame(ohmd_video_frame *frame, ohmd_jpeg_decoder *jd);

ohmd_jpeg_decoder *ohmd_jpeg_decoder_new(ohmd_context *ohmd_ctx)
{
	ohmd_jpeg_decoder *jd = ohmd_alloc(ohmd_ctx, sizeof(ohmd_jpeg_decoder));
	if (jd == NULL)
		return NULL;

	jd->ohmd_ctx = ohmd_ctx;
	jd->cinfo.err = jpeg_std_error(&jd->err_mgr.base);
	jd->err_mgr.base.output_message = handle_output_message;
	jd->err_mgr.base.emit_message = handle_emit_message;
	jd->err_mgr.base.error_exit = handle_jpeg_error;
	/* libjpeg reports a failed setup through error_exit, which needs a jump target. */
	if (setjmp(jd->err_mgr.setjmp_buffer))
		goto fail;
	jpeg_create_decompress(&jd->cinfo);

	jd->frames_lock = ohmd_create_mutex(ohmd_ctx);

	/* Allocate frame store. They will be allocated as needed */
	jd->alloced_frames = ohmd_alloc(ohmd_ctx, MAX_QUEUE_FRAMES * sizeof (ohmd_video_frame *));
	jd->free_frames = ohmd_alloc(ohmd_ctx, MAX_QUEUE_FRAMES * sizeof (ohmd_video_frame *));
	if (jd->frames_lock == NULL || jd->alloced_frames == NULL || jd->free_frames == NULL)
		goto fail;

	return jd;

fail:
	ohmd_jpeg_decoder_free(jd);
	return NULL;
}

void ohmd_jpeg_decoder_free(ohmd_jpeg_decoder *jd)
{
	int i;

	jpeg_destroy_decompress(&jd->cinfo);

	/* Free frames */
	for (i = 0; i < jd->n_alloced_frames; i++) {
		ohmd_video_frame *frame = jd->alloced_frames[i];
		free(frame->data);
		free(frame);
	}
	free(jd->alloced_frames);
	free(jd->free_frames);
	free(jd->validate_buf);

	if (jd->frames_lock)
		ohmd_destroy_mutex(jd->frames_lock);
	free(jd);
}

static bool get_output_frame(ohmd_jpeg_decoder *jd, ohmd_video_frame *in, ohmd_video_frame **out)
{
	ohmd_lock_mutex(jd->frames_lock);
	while (jd->n_free_frames > 0) {
		jd->n_free_frames--;
		ohmd_video_frame *cur_frame = jd->free_frames[jd->n_free_frames];

		/* Frame format must match or something is very wrong */
		OHMD_ASSERT(in->width == cur_frame->width && in->height == cur_frame->height);
		*out = cur_frame;
		goto done;
	}

	/* No free frame available, allocate one. assert if there's no room
	 * because the limit is too small */
	OHMD_ASSERT(jd->n_alloced_frames < MAX_QUEUE_FRAMES);

	ohmd_video_frame *frame = ohmd_alloc(jd->ohmd_ctx, sizeof (ohmd_video_frame));
	size_t data_size = (size_t)in->width * in->height;
	if (frame == NULL || (frame->data = ohmd_alloc(jd->ohmd_ctx, data_size)) == NULL) {
		free(frame);
		ohmd_unlock_mutex(jd->frames_lock);
		return false;
	}

	frame->format = OHMD_VIDEO_FRAME_FORMAT_GRAY8;
	frame->data_block_size = frame->data_size = data_size;

	frame->releasefn = (ohmd_video_frame_release_func) ohmd_jpeg_release_frame;
	frame->owner = jd;
	jd->alloced_frames[jd->n_alloced_frames++] = frame;

	*out = frame;

done:
	ohmd_unlock_mutex(jd->frames_lock);
	return true;
}

const char *ohmd_jpeg_decoder_message(const ohmd_jpeg_decoder *jd)
{
	return jd->err_mgr.error_msg;
}

int ohmd_jpeg_decoder_warnings(const ohmd_jpeg_decoder *jd)
{
	return jd->err_mgr.warnings;
}

#define DECODE_FAIL(...) do { \
		snprintf(jd->err_mgr.error_msg, sizeof jd->err_mgr.error_msg, __VA_ARGS__); \
		goto fail; \
	} while (0)

bool ohmd_jpeg_decoder_decode(ohmd_jpeg_decoder *jd, ohmd_video_frame *in, ohmd_video_frame **out)
{
	*out = NULL;
	jd->err_mgr.warnings = 0;

	if (setjmp(jd->err_mgr.setjmp_buffer)) {
		/* If an error occurs, it will longjmp back here, indicating failure */
		goto fail;
	}

	if (in->data == NULL || in->data_size > in->data_block_size ||
			in->width <= 0 || in->height <= 0 || in->stride != in->width ||
			(size_t)in->height > SIZE_MAX / in->width)
		DECODE_FAIL("Invalid JPEG input frame");
	/* Bytes after EOI are ignored, and the decoder reports data that ends early. */
	if (in->data_size < 2 || in->data[0] != 0xff || in->data[1] != 0xd8)
		DECODE_FAIL("Image data does not start like a JPEG");

	jpeg_mem_src(&jd->cinfo, in->data, in->data_size);

	int ret = jpeg_read_header(&jd->cinfo, TRUE);
	if (ret != JPEG_HEADER_OK)
		DECODE_FAIL("Corrupted JPEG frame");

	if (jd->cinfo.jpeg_color_space != JCS_YCbCr &&
	    jd->cinfo.jpeg_color_space != JCS_GRAYSCALE &&
	    jd->cinfo.jpeg_color_space != JCS_RGB)
		DECODE_FAIL("Unsupported JPEG frame colorspace %u", (unsigned)jd->cinfo.jpeg_color_space);

	jd->cinfo.out_color_space = JCS_GRAYSCALE;
	jd->cinfo.scale_num = 1;
	jd->cinfo.scale_denom = 1;
	jd->cinfo.dct_method = JDCT_DEFAULT;
	jd->cinfo.do_fancy_upsampling = TRUE;

	if (!jpeg_start_decompress(&jd->cinfo))
		DECODE_FAIL("Failed to initialise JPEG decompression");

	/* Check the frame is of the expected dimension */
	if (in->width != jd->cinfo.output_width || in->height != jd->cinfo.output_height ||
			jd->cinfo.output_components != 1)
		DECODE_FAIL("Unexpected size / format JPEG frame (width %d vs %u, height %d vs %u, %d components)",
				in->width, jd->cinfo.output_width, in->height, jd->cinfo.output_height, jd->cinfo.output_components);

	if (!get_output_frame(jd, in, out))
		DECODE_FAIL("No JPEG output frame");

	/* Copy the details. Only the format is changing */
	(*out)->start_ts = in->start_ts;
	(*out)->pts = in->pts;
	(*out)->stride = in->stride;
	(*out)->width = in->width;
	(*out)->height = in->height;
	(*out)->cv1touch_after_idle = in->cv1touch_after_idle;
	(*out)->cv1touch_idle = false;

	while (jd->cinfo.output_scanline < jd->cinfo.output_height) {
		unsigned char *rows[16];
		unsigned int remaining = jd->cinfo.output_height - jd->cinfo.output_scanline;
		unsigned int batch = remaining < 16 ? remaining : 16;
		for (unsigned int i = 0; i < batch; i++)
			rows[i] = (*out)->data + ((size_t)(jd->cinfo.output_scanline + i) * (size_t)(*out)->stride);
		if (jpeg_read_scanlines(&jd->cinfo, rows, batch) == 0)
			DECODE_FAIL("JPEG decoding stopped at row %u", jd->cinfo.output_scanline);
	}

	if (!jpeg_finish_decompress(&jd->cinfo))
		DECODE_FAIL("JPEG decoding did not finish");

#if 0
	/* Debug code to dump frames to files */
	char fname[128];
	static int file_index = 0;
	sprintf(fname, "/tmp/openhmd-jpeg/frame-%05d.jpg", file_index++);
	FILE *f = fopen(fname, "wb");
	if (f == NULL) {
		ohmd_log_fprintf(stderr, "Decode fail: err %d %m", errno);
		return false;
	}
	fwrite(in->data, in->data_size, 1, f);
	fclose(f);
#endif

	LOGD("Success JPEG decode of %zu bytes", in->data_size);
	return true;

fail:
	LOGD("Failed JPEG decode of %zu bytes", in->data_size);
	if (*out != NULL) {
		ohmd_video_frame_release(*out);
		*out = NULL;
	}
	jpeg_abort_decompress (&jd->cinfo);
	return false;
}

bool ohmd_jpeg_decoder_validate_structure(const ohmd_video_frame *in)
{
	if (in == NULL || in->data == NULL || in->data_size > in->data_block_size ||
			in->width <= 0 || in->height <= 0 || in->width > 65535 || in->height > 65535 ||
			in->stride != in->width || (size_t)in->height > SIZE_MAX / (size_t)in->width)
		return false;

	const unsigned char *data = in->data;
	size_t size = in->data_size;
	if (size < 4 || data[0] != 0xff || data[1] != 0xd8)
		return false;

	bool have_sof = false;
	bool have_dqt = false;
	bool have_sos = false;
	unsigned int sof_components = 0;
	unsigned char comp_ids[3] = {0, 0, 0};
	unsigned int max_h = 0, max_v = 0;
	unsigned int dri = 0;
	size_t pos = 2;

	/* Parse header marker segments sequentially by declared length up to SOS.
	 * Skipping APPn/COM payloads by length prevents embedded thumbnail EOIs
	 * from terminating the outer image early. */
	while (pos < size) {
		if (data[pos] != 0xff)
			return false;
		/* ITU-T T.81 B.1.1.2: optional 0xFF fill bytes precede any marker. */
		while (pos < size && data[pos] == 0xff)
			pos++;
		if (pos >= size)
			return false;

		unsigned char marker = data[pos++];
		/* Stuffed zero, premature SOI, premature EOI, or stray RST before SOS. */
		if (marker == 0x00 || marker == 0xd8 || marker == 0xd9 ||
				(marker >= 0xd0 && marker <= 0xd7))
			return false;
		/* Standalone TEM marker has no length field. */
		if (marker == 0x01)
			continue;

		if (size - pos < 2)
			return false;
		size_t seg_len = ((size_t)data[pos] << 8) | (size_t)data[pos + 1];
		if (seg_len < 2 || seg_len > size - pos)
			return false;
		const unsigned char *seg = data + pos + 2;
		size_t payload_len = seg_len - 2;
		pos += seg_len;

		if (marker == 0xc0 || marker == 0xc1) {
			/* Baseline (SOF0) or extended sequential Huffman (SOF1). */
			if (have_sof || payload_len < 6)
				return false;
			unsigned int precision = seg[0];
			unsigned int height = ((unsigned int)seg[1] << 8) | seg[2];
			unsigned int width = ((unsigned int)seg[3] << 8) | seg[4];
			unsigned int ncomp = seg[5];
			if (precision != 8 || (ncomp != 1 && ncomp != 3))
				return false;
			if (width != (unsigned int)in->width || height != (unsigned int)in->height)
				return false;
			if (payload_len != 6 + 3 * (size_t)ncomp)
				return false;

			unsigned int mh = 0, mv = 0, mcu_blocks = 0;
			for (unsigned int c = 0; c < ncomp; c++) {
				unsigned char cid = seg[6 + 3 * c];
				unsigned int hv = seg[6 + 3 * c + 1];
				unsigned int h = hv >> 4;
				unsigned int v = hv & 0x0f;
				unsigned int tq = seg[6 + 3 * c + 2];
				if (h == 0 || h > 4 || v == 0 || v > 4 || tq > 3)
					return false;
				for (unsigned int prev = 0; prev < c; prev++) {
					if (comp_ids[prev] == cid)
						return false;
				}
				comp_ids[c] = cid;
				if (h > mh) mh = h;
				if (v > mv) mv = v;
				mcu_blocks += h * v;
			}
			if (ncomp > 1 && mcu_blocks > 10)
				return false;
			have_sof = true;
			sof_components = ncomp;
			max_h = mh;
			max_v = mv;
		} else if (marker >= 0xc2 && marker <= 0xcf && marker != 0xc4) {
			/* Progressive, lossless, arithmetic, or differential SOF / DAC: defer to Tier 2. */
			return false;
		} else if (marker == 0xdb) {
			if (payload_len == 0)
				return false;
			have_dqt = true;
		} else if (marker == 0xdd) {
			if (payload_len != 2)
				return false;
			dri = ((unsigned int)seg[0] << 8) | seg[1];
		} else if (marker == 0xda) {
			if (!have_sof || !have_dqt || payload_len < 4)
				return false;
			unsigned int ns = seg[0];
			if (ns != sof_components || payload_len != 1 + 2 * (size_t)ns + 3)
				return false;
			unsigned int seen_mask = 0;
			for (unsigned int c = 0; c < ns; c++) {
				unsigned char cs = seg[1 + 2 * c];
				unsigned int tdta = seg[1 + 2 * c + 1];
				if ((tdta >> 4) > 3 || (tdta & 0x0f) > 3)
					return false;
				unsigned int match = ns;
				for (unsigned int s = 0; s < sof_components; s++) {
					if (comp_ids[s] == cs) {
						match = s;
						break;
					}
				}
				if (match == ns || (seen_mask & (1u << match)))
					return false;
				seen_mask |= 1u << match;
			}
			unsigned int ss = seg[1 + 2 * ns];
			unsigned int se = seg[1 + 2 * ns + 1];
			unsigned int ahal = seg[1 + 2 * ns + 2];
			if (ss != 0 || se != 63 || ahal != 0)
				return false;
			have_sos = true;
			break;
		}
		/* APPn, COM, DHT, etc.: skipped by seg_len. */
	}

	if (!have_sof || !have_dqt || !have_sos || pos >= size)
		return false;

	/* Scan the entropy-coded segment via memchr(0xFF), verifying byte stuffing,
	 * fill runs, exact RST0..RST7 modulo-8 sequence and count, and outer EOI. */
	uint64_t rst_count = 0;
	bool found_eoi = false;
	const unsigned char *p = data + pos;
	const unsigned char *end = data + size;

	while (p < end) {
		const unsigned char *ff = memchr(p, 0xff, (size_t)(end - p));
		if (ff == NULL)
			return false;

		const unsigned char *m = ff + 1;
		while (m < end && *m == 0xff)
			m++;
		if (m >= end)
			return false;

		unsigned char marker = *m;
		p = m + 1;

		if (marker == 0x00) {
			if (m != ff + 1)
				return false;
			continue;
		}
		if (marker >= 0xd0 && marker <= 0xd7) {
			if (dri == 0)
				return false;
			if (marker != (unsigned char)(0xd0u + (rst_count & 7u)))
				return false;
			rst_count++;
			continue;
		}
		if (marker == 0xd9) {
			found_eoi = true;
			break;
		}
		/* Unexpected marker inside scan (e.g. unstuffed 0xFF 0x55 or extra SOS). */
		return false;
	}

	if (!found_eoi)
		return false;

	if (dri > 0) {
		unsigned int mcu_px_w = (sof_components == 1) ? 8u : (8u * max_h);
		unsigned int mcu_px_h = (sof_components == 1) ? 8u : (8u * max_v);
		uint64_t mcu_w = ((uint64_t)in->width + mcu_px_w - 1u) / mcu_px_w;
		uint64_t mcu_h = ((uint64_t)in->height + mcu_px_h - 1u) / mcu_px_h;
		uint64_t total_mcus = mcu_w * mcu_h;
		uint64_t expected_rst = (total_mcus > dri) ? (total_mcus - 1u) / dri : 0u;
		if (rst_count != expected_rst)
			return false;
	}

	return true;
}

bool ohmd_jpeg_decoder_validate(ohmd_jpeg_decoder *jd, ohmd_video_frame *in)
{
	jd->err_mgr.warnings = 0;

	if (setjmp(jd->err_mgr.setjmp_buffer)) {
		goto fail;
	}

	if (in->data == NULL || in->data_size > in->data_block_size ||
			in->width <= 0 || in->height <= 0 || in->stride != in->width ||
			(size_t)in->height > SIZE_MAX / (size_t)in->width)
		DECODE_FAIL("Invalid JPEG input frame");
	if (in->data_size < 2 || in->data[0] != 0xff || in->data[1] != 0xd8)
		DECODE_FAIL("Image data does not start like a JPEG");

	jpeg_mem_src(&jd->cinfo, in->data, in->data_size);

	int ret = jpeg_read_header(&jd->cinfo, TRUE);
	if (ret != JPEG_HEADER_OK)
		DECODE_FAIL("Corrupted JPEG frame");

	if (jd->cinfo.jpeg_color_space != JCS_YCbCr &&
	    jd->cinfo.jpeg_color_space != JCS_GRAYSCALE &&
	    jd->cinfo.jpeg_color_space != JCS_RGB)
		DECODE_FAIL("Unsupported JPEG frame colorspace %u", (unsigned)jd->cinfo.jpeg_color_space);

	if ((unsigned int)in->width != jd->cinfo.image_width ||
			(unsigned int)in->height != jd->cinfo.image_height)
		DECODE_FAIL("Unexpected size / format JPEG frame (width %d vs %u, height %d vs %u)",
				in->width, jd->cinfo.image_width, in->height, jd->cinfo.image_height);

	/* 1/8-scale DC-only decompression still runs full Huffman entropy decoding and triggers all
	 * damage warnings through EOI, while skipping the 8x8 IDCT and full-frame pixel writes. */
	jd->cinfo.out_color_space = JCS_GRAYSCALE;
	jd->cinfo.scale_num = 1;
	jd->cinfo.scale_denom = 8;
	jd->cinfo.dct_method = JDCT_FASTEST;
	jd->cinfo.do_fancy_upsampling = FALSE;

	if (!jpeg_start_decompress(&jd->cinfo))
		DECODE_FAIL("Failed to initialise JPEG decompression");

	if (jd->cinfo.output_components != 1 || jd->cinfo.output_width == 0 || jd->cinfo.output_height == 0)
		DECODE_FAIL("Unexpected scaled JPEG output (%ux%u, %d components)",
				jd->cinfo.output_width, jd->cinfo.output_height, jd->cinfo.output_components);

	if (jd->cinfo.output_width > 65535u)
		DECODE_FAIL("Scaled JPEG width overflow");
	size_t need = 16 * (size_t)jd->cinfo.output_width;
	if (need > jd->validate_buf_size) {
		unsigned char *buf = realloc(jd->validate_buf, need);
		if (buf == NULL)
			DECODE_FAIL("Out of memory allocating JPEG validation strip");
		jd->validate_buf = buf;
		jd->validate_buf_size = need;
	}

	while (jd->cinfo.output_scanline < jd->cinfo.output_height) {
		unsigned char *rows[16];
		unsigned int remaining = jd->cinfo.output_height - jd->cinfo.output_scanline;
		unsigned int batch = remaining < 16 ? remaining : 16;
		for (unsigned int i = 0; i < batch; i++)
			rows[i] = jd->validate_buf + ((size_t)i * (size_t)jd->cinfo.output_width);
		if (jpeg_read_scanlines(&jd->cinfo, rows, batch) == 0)
			DECODE_FAIL("JPEG decoding stopped at row %u", jd->cinfo.output_scanline);
	}

	if (!jpeg_finish_decompress(&jd->cinfo))
		DECODE_FAIL("JPEG decoding did not finish");

	LOGD("Success JPEG validate of %zu bytes", in->data_size);
	return true;

fail:
	LOGD("Failed JPEG validate of %zu bytes", in->data_size);
	jpeg_abort_decompress(&jd->cinfo);
	return false;
}
#undef DECODE_FAIL

static void
ohmd_jpeg_release_frame(ohmd_video_frame *frame, ohmd_jpeg_decoder *jd)
{
	OHMD_ASSERT(frame->owner == jd);

	/* Put the frame back on the free queue */
	ohmd_lock_mutex(jd->frames_lock);
	OHMD_ASSERT(jd->n_free_frames < jd->n_alloced_frames);
	jd->free_frames[jd->n_free_frames++] = frame;
	ohmd_unlock_mutex(jd->frames_lock);
}
