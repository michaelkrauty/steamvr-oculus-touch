// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 michaelkrauty

/* Run the real USB start and exported sensor diagnostic getter with USB and
 * camera setup stubbed. No handles, transfers or worker threads are created. */
#include <errno.h>

#define rift_sensor_uvc_stream_start fake_uvc_start
#define rift_sensor_uvc_stream_stop fake_uvc_stop
#define rift_sensor_uvc_stream_pause fake_uvc_pause
#define rift_sensor_uvc_stream_resume fake_uvc_resume
#define rift_sensor_uvc_stream_clear fake_uvc_clear
#define frame_captured_cb usb_frame_captured_cb
#include "rift-sensor-usb.c"
#undef frame_captured_cb
#undef rift_sensor_uvc_stream_clear
#undef rift_sensor_uvc_stream_resume
#undef rift_sensor_uvc_stream_pause
#undef rift_sensor_uvc_stream_stop
#undef rift_sensor_uvc_stream_start
#include "rift-sensor.c"
#include "test_util.h"

static int video_result, setup_result, radio_result, video_starts, video_stops, radio_setups;
static int sensor_locks, sensor_unlocks;
static ohmd_cv1touch_sensor_stream start_failure;

int fake_uvc_start(rift_sensor_uvc_stream *stream, uint8_t min_frames,
        rift_sensor_uvc_stream_frame_cb cb, void *data)
{
    CHECK(min_frames == 3 && cb != NULL && data != NULL);
    video_starts++;
    if (video_result < 0)
        stream->start_status = start_failure;
    /* Leave an old UVC failure in place on success: the USB wrapper must clear
     * its own published record and use the setting this attempt selected. */
    return video_result;
}

/* The standby steps in order: s/a for the image sensor's standby/active write, p/r for
 * pausing/resuming the transfers, x for a full stop. */
static char steps[32];
static int standby_result, resume_result;
static void step(char c)
{
    size_t n = strlen(steps);
    CHECK(n + 1 < sizeof steps);
    steps[n] = c;
    steps[n + 1] = 0;
}

int fake_uvc_stop(rift_sensor_uvc_stream *stream)
{
    CHECK(stream != NULL);
    video_stops++;
    step('x');
    return 0;
}

void fake_uvc_pause(rift_sensor_uvc_stream *stream) { CHECK(stream != NULL); step('p'); }
int fake_uvc_resume(rift_sensor_uvc_stream *stream) { CHECK(stream != NULL); step('r'); return resume_result; }
int fake_uvc_clear(rift_sensor_uvc_stream *stream) { CHECK(stream != NULL); return 0; }

int rift_sensor_ar0134_set_standby(libusb_device_handle *handle, bool standby)
{
    CHECK(handle == NULL);
    step(standby ? 's' : 'a');
    return standby_result;
}

int rift_sensor_ar0134_free_run(libusb_device_handle *handle)
{
    CHECK(handle == NULL);
    step('f');
    return 0;
}

/* One standby transition of a started CV1 sensor: its result, state and steps. */
static bool transition(rift_sensor_ctx *sensor, bool standby, int expect_state, const char *expect_steps)
{
    steps[0] = 0;
    bool ok = standby ? rift_sensor_standby(sensor) : rift_sensor_wake(sensor);
    CHECK(rift_sensor_video_state(sensor) == expect_state && strcmp(steps, expect_steps) == 0);
    return ok;
}

int rift_sensor_ar0134_init(libusb_device_handle *handle, bool usb2_mode)
{
    CHECK(handle == NULL && !usb2_mode);
    return setup_result;
}

int rift_sensor_esp770u_setup_radio(libusb_device_handle *handle, const uint8_t radio_id[5])
{
    CHECK(handle == NULL && radio_id != NULL);
    radio_setups++;
    return radio_result;
}

int mt9v034_setup(libusb_device_handle *handle) { (void)handle; return 0; }
int mt9v034_set_sync(libusb_device_handle *handle, bool enabled)
{ (void)handle; (void)enabled; return 0; }

void ohmd_lock_mutex(ohmd_mutex *mutex)
{
    CHECK(mutex != NULL);
    sensor_locks++;
}

void ohmd_unlock_mutex(ohmd_mutex *mutex)
{
    CHECK(mutex != NULL);
    sensor_unlocks++;
}

static ohmd_cv1touch_sensor_stream exported_record(rift_sensor_usb_device *device)
{
    rift_sensor_ctx sensor = {.dev = &device->base};
    snprintf(sensor.serial_no, sizeof sensor.serial_no, "%s", "CAMERA1");
    ohmd_cv1touch_sensor_stream out;
    rift_sensor_get_stream_info(&sensor, &out);
    CHECK(strcmp(out.serial, "CAMERA1") == 0);
    return out;
}

int main(void)
{
    rift_sensor_usb_device device = {.usb_pid = CV1_PID};
    start_failure = (ohmd_cv1touch_sensor_stream){
        .error_kind = OHMD_CV1TOUCH_STREAM_ERROR_LIKELY_USB_BANDWIDTH,
        .error_code = LIBUSB_ERROR_OTHER, .os_error = ENOSPC,
    };
    video_result = LIBUSB_ERROR_OTHER;
    CHECK(!rift_sensor_usb_start(&device.base, 3, NULL, NULL));
    ohmd_cv1touch_sensor_stream out = exported_record(&device);
    CHECK(out.error_kind == start_failure.error_kind);
    CHECK(out.error_code == LIBUSB_ERROR_OTHER && out.os_error == ENOSPC);
    CHECK(out.alt_setting == 0 && radio_setups == 0);

    video_result = 0;
    device.uvc_stream.alt_setting = 1;
    CHECK(rift_sensor_usb_start(&device.base, 3, NULL, NULL));
    out = exported_record(&device);
    CHECK(out.error_kind == OHMD_CV1TOUCH_STREAM_ERROR_NONE);
    CHECK(out.error_code == 0 && out.os_error == 0 && out.alt_setting == 1);
    CHECK(video_starts == 2 && radio_setups == 1);

    setup_result = LIBUSB_ERROR_ACCESS;
    CHECK(!rift_sensor_usb_start(&device.base, 3, NULL, NULL));
    out = exported_record(&device);
    CHECK(out.error_kind == OHMD_CV1TOUCH_STREAM_ERROR_OTHER);
    CHECK(out.error_code == LIBUSB_ERROR_ACCESS && out.os_error == 0);
    CHECK(out.alt_setting == 0 && radio_setups == 1 && video_stops == 1 && !device.stream_started);

    setup_result = -ETIMEDOUT;
    CHECK(!rift_sensor_usb_start(&device.base, 3, NULL, NULL));
    out = exported_record(&device);
    CHECK(out.error_kind == OHMD_CV1TOUCH_STREAM_ERROR_SENSOR_INIT);
    CHECK(out.error_code == -ETIMEDOUT && out.os_error == 0);
    CHECK(out.alt_setting == 0 && video_stops == 2 && !device.stream_started);

    setup_result = 0;
    radio_result = -EIO;
    CHECK(!rift_sensor_usb_start(&device.base, 3, NULL, NULL));
    out = exported_record(&device);
    CHECK(out.error_kind == OHMD_CV1TOUCH_STREAM_ERROR_SENSOR_INIT);
    CHECK(out.error_code == -EIO && out.os_error == 0);
    CHECK(out.alt_setting == 0 && radio_setups == 2 && video_stops == 3 && !device.stream_started);

    radio_result = LIBUSB_ERROR_NO_DEVICE;
    CHECK(!rift_sensor_usb_start(&device.base, 3, NULL, NULL));
    out = exported_record(&device);
    CHECK(out.error_kind == OHMD_CV1TOUCH_STREAM_ERROR_OTHER);
    CHECK(out.error_code == LIBUSB_ERROR_NO_DEVICE && out.os_error == 0);
    CHECK(out.alt_setting == 0 && radio_setups == 3 && video_stops == 4 && !device.stream_started);
    /* Stopping a sensor for idle suspend must mark an idle gap so the first resumed frame
     * resets blobwatch history instead of linking pre-suspend and post-suspend observations. */
    static rift_sensor_device_funcs stop_funcs = {.stop = rift_sensor_usb_stop};
    rift_sensor_ctx sensor = {
        .dev = &device.base,
        .sensor_lock = (ohmd_mutex *)&sensor_locks,
        .idle_gap = false,
    };
    device.base.funcs = &stop_funcs;
    device.stream_started = 1;
    rift_sensor_stop(&sensor);
    CHECK(sensor.idle_gap && !device.stream_started && video_stops == 5);
    CHECK(sensor_locks == 1 && sensor_unlocks == 1);
    CHECK(rift_sensor_video_state(&sensor) == OHMD_CV1TOUCH_VIDEO_SUSPENDED);

    /* Standby writes the image sensor first, then reaps the transfers; waking resubmits them,
     * then writes it. Either failing suspends the sensor with a full stop. */
    static rift_sensor_device_funcs standby_funcs = {.stop = rift_sensor_usb_stop, .standby = rift_sensor_usb_standby};
    device.base.funcs = &standby_funcs;
    device.stream_started = 1;
    const int active = OHMD_CV1TOUCH_VIDEO_ACTIVE, standby = OHMD_CV1TOUCH_VIDEO_STANDBY,
        suspended = OHMD_CV1TOUCH_VIDEO_SUSPENDED;
    sensor.video_state = active;
    sensor.idle_gap = false;
    CHECK(transition(&sensor, true, standby, "sp") && sensor.idle_gap && device.stream_started);
    CHECK(transition(&sensor, false, active, "ra") && device.stream_started);
    standby_result = LIBUSB_ERROR_IO;
    CHECK(!transition(&sensor, true, suspended, "sx") && !device.stream_started);
    standby_result = 0;
    device.stream_started = 1;
    sensor.video_state = active;
    CHECK(transition(&sensor, true, standby, "sp"));
    resume_result = LIBUSB_ERROR_IO;
    CHECK(!transition(&sensor, false, suspended, "rpfx") && !device.stream_started);
    resume_result = 0;
    device.stream_started = 1;
    sensor.video_state = active;
    CHECK(transition(&sensor, true, standby, "sp"));
    standby_result = -EIO;
    CHECK(!transition(&sensor, false, suspended, "rapfx") && !device.stream_started);
    standby_result = 0;
    /* stopping a standby stream lets the sensor free-run before clearing alt 0, unless gone */
    device.stream_started = 1;
    sensor.video_state = active;
    CHECK(transition(&sensor, true, standby, "sp"));
    steps[0] = 0;
    rift_sensor_stop(&sensor);
    CHECK(strcmp(steps, "pfx") == 0 && rift_sensor_video_state(&sensor) == suspended);
    device.stream_started = 1;
    sensor.video_state = active;
    CHECK(transition(&sensor, true, standby, "sp"));
    device.base.usb_gone = true;
    steps[0] = 0;
    rift_sensor_stop(&sensor);
    CHECK(strcmp(steps, "px") == 0 && rift_sensor_video_state(&sensor) == suspended);
    device.base.usb_gone = false;
    /* a stream that is not started, or a DK2 camera, has no standby: it is suspended */
    sensor.video_state = active;
    CHECK(!transition(&sensor, true, suspended, ""));
    device.stream_started = 1;
    device.usb_pid = DK2_PID;
    sensor.video_state = active;
    CHECK(!transition(&sensor, true, suspended, "x"));
    device.usb_pid = CV1_PID;

    /* freeing a sensor in standby leaves the streaming alternate setting too */
    rift_sensor_usb_device *freed = calloc(1, sizeof *freed);
    CHECK(freed);
    freed->usb_pid = CV1_PID;
    freed->stream_started = 1;
    rift_sensor_ctx owner = {.dev = &freed->base, .video_state = active};
    freed->base.funcs = &standby_funcs;
    CHECK(transition(&owner, true, standby, "sp"));
    steps[0] = 0;
    rift_sensor_usb_free(&freed->base);
    CHECK(strcmp(steps, "pfx") == 0);
    puts("test_sensor_usb_start ok");
    return 0;
}
