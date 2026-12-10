// Copyright 2013, Fredrik Hultin.
// Copyright 2013, Jakob Bornecrantz.
// SPDX-License-Identifier: BSL-1.0
/*
 * OpenHMD - Free and Open Source API and drivers for immersive technology.
 */

/* Main Lib Implementation */


#include "openhmdi.h"
#include <errno.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

// Running automatic updates at 1000 Hz
#define AUTOMATIC_UPDATE_SLEEP (1.0 / 1000.0)

OHMD_APIENTRYDLL ohmd_context* OHMD_APIENTRY ohmd_ctx_create(void)
{
	ohmd_context* ctx = calloc(1, sizeof(ohmd_context));
	if(!ctx){
		LOGE("could not allocate RAM for context");
		return NULL;
	}

	ohmd_monotonic_init(ctx);
	ctx->cv1touch_config.controller_idle_timeout_s = 60;

#if DRIVER_OCULUS_RIFT
	ctx->drivers[ctx->num_drivers++] = ohmd_create_oculus_rift_drv(ctx);
#endif


	ctx->update_request_quit = false;

	return ctx;
}

OHMD_APIENTRYDLL void OHMD_APIENTRY ohmd_ctx_destroy(ohmd_context* ctx)
{
	ctx->update_request_quit = true;

	for(int i = 0; i < ctx->num_active_devices; i++){
		ctx->active_devices[i]->close(ctx->active_devices[i]);
	}

	for(int i = 0; i < ctx->num_drivers; i++){
		ctx->drivers[i]->destroy(ctx->drivers[i]);
	}

	if(ctx->update_thread){
		ohmd_destroy_thread(ctx->update_thread);
		ohmd_destroy_mutex(ctx->update_mutex);
	}

	cv1touch_sensor_config_clear(&ctx->cv1touch_sensors);
	free(ctx);
}

OHMD_APIENTRYDLL void OHMD_APIENTRY ohmd_ctx_update(ohmd_context* ctx)
{
	for(int i = 0; i < ctx->num_active_devices; i++){
		ohmd_device* dev = ctx->active_devices[i];
		if(!dev->settings.automatic_update && dev->update)
			dev->update(dev);

		ohmd_lock_mutex(ctx->update_mutex);
		dev->getf(dev, OHMD_POSITION_VECTOR, (float*)&dev->position);
		dev->getf(dev, OHMD_ROTATION_QUAT, (float*)&dev->rotation);
		ohmd_unlock_mutex(ctx->update_mutex);
	}
}

OHMD_APIENTRYDLL const char* OHMD_APIENTRY ohmd_ctx_get_error(ohmd_context* ctx)
{
	return ctx->error_msg;
}

OHMD_APIENTRYDLL int OHMD_APIENTRY ohmd_ctx_probe(ohmd_context* ctx)
{
	memset(&ctx->list, 0, sizeof(ohmd_device_list));
	for(int i = 0; i < ctx->num_drivers; i++){
		ctx->drivers[i]->get_device_list(ctx->drivers[i], &ctx->list);
	}

	return ctx->list.num_devices;
}



OHMD_APIENTRYDLL int OHMD_APIENTRY ohmd_list_geti(ohmd_context* ctx, int index, ohmd_int_value type, int* out)
{
	if(index >= ctx->list.num_devices)
		return OHMD_S_INVALID_PARAMETER;

	switch(type){
	case OHMD_DEVICE_CLASS:
		*out = ctx->list.devices[index].device_class;
		return OHMD_S_OK;

	case OHMD_DEVICE_FLAGS:
		*out = ctx->list.devices[index].device_flags;
		return OHMD_S_OK;

	default:
		return OHMD_S_INVALID_PARAMETER;
	}
}

static unsigned int ohmd_update_thread(void* arg)
{
	ohmd_context* ctx = (ohmd_context*)arg;

	while(!ctx->update_request_quit)
	{
		ohmd_lock_mutex(ctx->update_mutex);

		for(int i = 0; i < ctx->num_active_devices; i++){
			if(ctx->active_devices[i]->settings.automatic_update && ctx->active_devices[i]->update)
				ctx->active_devices[i]->update(ctx->active_devices[i]);
		}

		ohmd_unlock_mutex(ctx->update_mutex);

		ohmd_sleep(AUTOMATIC_UPDATE_SLEEP);
	}

	return 0;
}

static void ohmd_set_up_update_thread(ohmd_context* ctx)
{
	if(!ctx->update_thread){
		ctx->update_mutex = ohmd_create_mutex(ctx);
		if(!ctx->update_mutex)
			return;
		ctx->update_thread = ohmd_create_thread(ctx, ohmd_update_thread, ctx);
		if(!ctx->update_thread){
			ohmd_destroy_mutex(ctx->update_mutex);
			ctx->update_mutex = NULL;
		}
	}
}

OHMD_APIENTRYDLL ohmd_device* OHMD_APIENTRY ohmd_list_open_device_s(ohmd_context* ctx, int index, ohmd_device_settings* settings)
{
	ohmd_lock_mutex(ctx->update_mutex);

	if(index >= 0 && index < ctx->list.num_devices){

		ohmd_device_desc* desc = &ctx->list.devices[index];
		ohmd_driver* driver = (ohmd_driver*)desc->driver_ptr;
		ohmd_device* device = driver->open_device(driver, desc);

		if (device == NULL) {
			ohmd_set_error(ctx, "Could not open device with index: %d, check device permissions?", index);
			ohmd_unlock_mutex(ctx->update_mutex);
			return NULL;
		}

		device->rotation_correction.w = 1;

		device->settings = *settings;

		device->ctx = ctx;
		device->active_device_idx = ctx->num_active_devices;
		ctx->active_devices[ctx->num_active_devices++] = device;

		ohmd_unlock_mutex(ctx->update_mutex);

		if(device->settings.automatic_update)
			ohmd_set_up_update_thread(ctx);

		return device;
	}

	ohmd_unlock_mutex(ctx->update_mutex);

	ohmd_set_error(ctx, "no device with index: %d", index);
	return NULL;
}

OHMD_APIENTRYDLL ohmd_device* OHMD_APIENTRY ohmd_list_open_device(ohmd_context* ctx, int index)
{
	ohmd_device_settings settings;

	settings.automatic_update = true;

	return ohmd_list_open_device_s(ctx, index, &settings);
}

OHMD_APIENTRYDLL int OHMD_APIENTRY ohmd_close_device(ohmd_device* device)
{
	ohmd_lock_mutex(device->ctx->update_mutex);

	ohmd_context* ctx = device->ctx;
	int idx = device->active_device_idx;

	memmove(ctx->active_devices + idx, ctx->active_devices + idx + 1,
		sizeof(ohmd_device*) * (ctx->num_active_devices - idx - 1));

	device->close(device);

	ctx->num_active_devices--;

	for(int i = idx; i < ctx->num_active_devices; i++)
		ctx->active_devices[i]->active_device_idx--;

	ohmd_unlock_mutex(ctx->update_mutex);

	return OHMD_S_OK;
}






OHMD_APIENTRYDLL int OHMD_APIENTRY ohmd_device_set_haptics_on(ohmd_device* device, float duration, float frequency, float amplitude)
{
  int ret = -1;

	ohmd_lock_mutex(device->ctx->update_mutex);
  if (device->set_haptics)
    ret = device->set_haptics(device, true, duration, frequency, amplitude);
	ohmd_unlock_mutex(device->ctx->update_mutex);

  return ret;
}

OHMD_APIENTRYDLL int OHMD_APIENTRY ohmd_device_set_haptics_off(ohmd_device* device)
{
  int ret = -1;

	ohmd_lock_mutex(device->ctx->update_mutex);
  if (device->set_haptics)
    ret = device->set_haptics(device, false, 0.0, 0.0, 0.0);
	ohmd_unlock_mutex(device->ctx->update_mutex);

  return ret;
}

OHMD_APIENTRYDLL ohmd_status OHMD_APIENTRY ohmd_device_settings_seti(ohmd_device_settings* settings, ohmd_int_settings key, const int* val)
{
	switch(key){
	case OHMD_IDS_AUTOMATIC_UPDATE:
		settings->automatic_update = val[0] == 0 ? false : true;
		return OHMD_S_OK;

	default:
		return OHMD_S_INVALID_PARAMETER;
	}
}

OHMD_APIENTRYDLL ohmd_device_settings* OHMD_APIENTRY ohmd_device_settings_create(ohmd_context* ctx)
{
	return ohmd_alloc(ctx, sizeof(ohmd_device_settings));
}

OHMD_APIENTRYDLL void OHMD_APIENTRY ohmd_device_settings_destroy(ohmd_device_settings* settings)
{
	free(settings);
}

void* ohmd_allocfn(ohmd_context* ctx, const char* e_msg, size_t size)
{
	void* ret = calloc(1, size);
	if(!ret)
		ohmd_set_error(ctx, "%s", e_msg);
	return ret;
}

void ohmd_set_default_device_properties(ohmd_device_properties* props)
{
	props->ipd = 0.061f;
	props->znear = 0.1f;
	props->zfar = 1000.0f;
	ohmd_set_universal_distortion_k(props, 0, 0, 0, 1);
	ohmd_set_universal_aberration_k(props, 1.0, 1.0, 1.0);
}

void ohmd_calc_default_proj_matrices(ohmd_device_properties* props)
{
	mat4x4f proj_base; // base projection matrix

	// Calculate where the lens is on each screen,
	// and with the given value offset the projection matrix.
	float screen_center = props->hsize / 4.0f;
	float lens_shift = screen_center - props->lens_sep / 2.0f;
	// XXX: on CV1, props->hsize > props->lens_sep / 2.0,
	// I am not sure about the implications, but just taking the absolute
	// value of the offset seems to work.
	float proj_offset = fabs(4.0f * lens_shift / props->hsize);

	// Setup the base projection matrix. Each eye mostly have the
	// same projection matrix with the exception of the offset.
	omat4x4f_init_perspective(&proj_base, props->fov, props->ratio, props->znear, props->zfar);

	// Setup the two adjusted projection matrices. Each is setup to deal
	// with the fact that the lens is not in the center of the screen.
	// These matrices only change of the hardware changes, so static.
	mat4x4f translate;

	omat4x4f_init_translate(&translate, proj_offset, 0, 0);
	omat4x4f_mult(&translate, &proj_base, &props->proj_left);

	omat4x4f_init_translate(&translate, -proj_offset, 0, 0);
	omat4x4f_mult(&translate, &proj_base, &props->proj_right);
}

void ohmd_set_universal_distortion_k(ohmd_device_properties* props, float a, float b, float c, float d)
{
	props->universal_distortion_k[0] = a;
	props->universal_distortion_k[1] = b;
	props->universal_distortion_k[2] = c;
	props->universal_distortion_k[3] = d;
}

void ohmd_set_universal_aberration_k(ohmd_device_properties* props, float r, float g, float b)
{
	props->universal_aberration_k[0] = r;
	props->universal_aberration_k[1] = g;
	props->universal_aberration_k[2] = b;
}

int ohmd_get_config(ohmd_context *ctx, const char *key, char **out_buf, unsigned long *out_len)
{
	char filename[OHMD_STR_SIZE];

  /* TODO: Check that the key is a valid filename */
	if (snprintf (filename, OHMD_STR_SIZE, "%s/%s", ohmd_get_config_dir(ctx), key) >= OHMD_STR_SIZE) {
		ohmd_set_error (ctx, "Could not read config file");
		return -1;
	}

  return ohmd_read_file (filename, out_buf, out_len);
}

/* The only thing saved here is the controllers' factory calibration. A failed save costs nothing
 * now: the calibration is in use, and is read from the controller again the next time. */
static void ohmd_warn_config_not_saved(ohmd_context *ctx, const char *what, const char *path, int error)
{
	const char *reason = strerror(error);
	snprintf(ctx->error_msg, OHMD_STR_SIZE, "Could not %s %s: %s", what, path, reason);
	LOGW("Could not %s %s: %s. The calibration is still in use and will be read from the controller again next time.",
		what, path, reason);
}

int ohmd_set_config(ohmd_context *ctx, const char *key, char *buf, unsigned long buf_len)
{
	char filename[OHMD_STR_SIZE];
	const char *config_path = ohmd_get_config_dir(ctx);
	int ret;

	/* Make sure the config path exists first */
	if ((ret = ohmd_ensure_path(config_path)) < 0) {
		ohmd_warn_config_not_saved(ctx, "create the folder", config_path, -ret);
		return ret;
	}

	/* TODO: Check that the key is a valid filename */
	ret = snprintf (filename, OHMD_STR_SIZE, "%s/%s", config_path, key);
	if (ret < 0 || ret >= OHMD_STR_SIZE) {
		ohmd_warn_config_not_saved(ctx, "save the calibration to", key, ENAMETOOLONG);
		return -ENAMETOOLONG;
	}

	if ((ret = ohmd_write_file (filename, buf, buf_len)) < 0) {
		ohmd_warn_config_not_saved(ctx, "save the calibration to", filename, -ret);
		return ret;
	}

	return ret;
}

uint64_t ohmd_monotonic_per_sec(ohmd_context* ctx)
{
	return ctx->monotonic_ticks_per_sec;
}

/*
 * Grabbed from druntime, good thing it's BOOST v1.0 as well.
 */
uint64_t ohmd_monotonic_conv(uint64_t ticks, uint64_t srcTicksPerSecond, uint64_t dstTicksPerSecond)
{
	// This would be more straightforward with floating point arithmetic,
	// but we avoid it here in order to avoid the rounding errors that that
	// introduces. Also, by splitting out the units in this way, we're able
	// to deal with much larger values before running into problems with
	// integer overflow.
	return ticks / srcTicksPerSecond * dstTicksPerSecond +
		ticks % srcTicksPerSecond * dstTicksPerSecond / srcTicksPerSecond;
}

void ohmd_get_version(int* out_major, int* out_minor, int* out_patch)
{
	*out_major = OHMD_VERSION_MAJOR;
	*out_minor = OHMD_VERSION_MINOR;
	*out_patch = OHMD_VERSION_PATCH;
}


OHMD_APIENTRYDLL void OHMD_APIENTRY ohmd_cv1touch_configure(ohmd_context *ctx, const ohmd_cv1touch_config *config)
{
	ctx->cv1touch_config = *config;
}

OHMD_APIENTRYDLL int OHMD_APIENTRY ohmd_cv1touch_set_controller_idle_timeout(ohmd_context *ctx, uint32_t seconds)
{
	if (!ctx || (seconds > 0 && seconds < 5) || seconds > 86400)
		return -1;
	__atomic_store_n(&ctx->cv1touch_config.controller_idle_timeout_s, seconds, __ATOMIC_RELAXED);
	return 0;
}

OHMD_APIENTRYDLL int OHMD_APIENTRY ohmd_cv1touch_configure_sensors(ohmd_context *ctx,
        const char (*ignored)[32], size_t ignored_count,
        const ohmd_cv1touch_sensor_pose *poses, size_t pose_count)
{
    if (!ctx || ctx->num_active_devices != 0) return -1;
    return cv1touch_sensor_config_set(&ctx->cv1touch_sensors, ignored, ignored_count, poses, pose_count);
}


OHMD_APIENTRYDLL void OHMD_APIENTRY ohmd_cv1touch_set_identity_callback(ohmd_context *ctx,
        ohmd_cv1touch_identity_cb cb, void *user)
{
	ctx->cv1touch_identity_cb = cb;
	ctx->cv1touch_identity_user = user;
}

OHMD_APIENTRYDLL void OHMD_APIENTRY ohmd_cv1touch_set_search_callback(ohmd_context *ctx, ohmd_cv1touch_search_cb cb, void *user)
{
	ctx->cv1touch_search_cb = cb;
	ctx->cv1touch_search_user = user;
}

OHMD_APIENTRYDLL void OHMD_APIENTRY ohmd_cv1touch_set_frame_callback(ohmd_context *ctx, ohmd_cv1touch_frame_cb cb, void *user)
{
	ctx->cv1touch_frame_cb = cb;
	ctx->cv1touch_frame_user = user;
}

OHMD_APIENTRYDLL void OHMD_APIENTRY ohmd_cv1touch_set_image_callback(ohmd_context *ctx, ohmd_cv1touch_image_cb cb, void *user)
{
	ctx->cv1touch_image_cb = cb;
	ctx->cv1touch_image_user = user;
}

OHMD_APIENTRYDLL void OHMD_APIENTRY ohmd_cv1touch_set_report_callback(ohmd_context *ctx, ohmd_cv1touch_report_cb cb, void *user)
{
	ctx->cv1touch_report_cb = cb;
	ctx->cv1touch_report_user = user;
}

OHMD_APIENTRYDLL void OHMD_APIENTRY ohmd_cv1touch_set_radio(ohmd_context *ctx, const ohmd_cv1touch_radio *radio)
{
	ctx->cv1touch_radio = *radio;
}

OHMD_APIENTRYDLL void OHMD_APIENTRY ohmd_cv1touch_set_activity_callback(ohmd_context *ctx, ohmd_cv1touch_activity_cb cb, void *user)
{
	ctx->cv1touch_activity_cb = cb;
	ctx->cv1touch_activity_user = user;
}

OHMD_APIENTRYDLL void OHMD_APIENTRY ohmd_cv1touch_set_sensor_attachment_callback(ohmd_context *ctx, ohmd_cv1touch_sensor_attachment_cb cb, void *user)
{
	ctx->cv1touch_sensor_attachment_cb = cb;
	ctx->cv1touch_sensor_attachment_user = user;
}
