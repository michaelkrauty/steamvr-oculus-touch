// Copyright 2021, Jan Schmidt <thaytan@noraisin.net>
// SPDX-License-Identifier: BSL-1.0
/*
 * OpenHMD - Free and Open Source API and drivers for immersive technology.
 */

/* OpenHMD JPEG decoder */
#ifndef __OHMD_JPEG_H__
#define __OHMD_JPEG_H__

#include <stdbool.h>
#include "../openhmdi.h"
#include "ohmd-video.h"

typedef struct ohmd_jpeg_decoder ohmd_jpeg_decoder;

ohmd_jpeg_decoder *ohmd_jpeg_decoder_new(ohmd_context *ohmd_ctx);
void ohmd_jpeg_decoder_free(ohmd_jpeg_decoder *jd);
bool ohmd_jpeg_decoder_decode(ohmd_jpeg_decoder *jd, ohmd_video_frame *in, ohmd_video_frame **out);
/* Validate a JPEG frame's headers, dimensions, and entropy stream without producing full-res pixels. */
bool ohmd_jpeg_decoder_validate(ohmd_jpeg_decoder *jd, ohmd_video_frame *in);
/* Fast structural validation (headers, dimensions, RSTm sequence/count, EOI) without Huffman decode.
 * Non-baseline streams return false so the caller defers to ohmd_jpeg_decoder_validate. */
bool ohmd_jpeg_decoder_validate_structure(const ohmd_video_frame *in);
/* The text of the latest libjpeg warning or decode failure; empty until one occurs */
const char *ohmd_jpeg_decoder_message(const ohmd_jpeg_decoder *jd);
/* Warnings that left the pixels of the last decoded image intact */
int ohmd_jpeg_decoder_warnings(const ohmd_jpeg_decoder *jd);

#endif
