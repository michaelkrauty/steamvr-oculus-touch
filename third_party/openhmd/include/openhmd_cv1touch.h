/* cv1touch extensions to OpenHMD's Rift CV1 driver. Not part of upstream OpenHMD.
 * All host timestamps are CLOCK_MONOTONIC nanoseconds. */
#ifndef OPENHMD_CV1TOUCH_H
#define OPENHMD_CV1TOUCH_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "openhmd.h"

#ifdef __cplusplus
extern "C" {
#endif

/* A calibrated sensor pose: camera -> world, OpenCV camera axes (x right, y down, z forward). */
typedef struct ohmd_cv1touch_sensor_pose {
	char serial[32];                   /* NUL-terminated; empty = unused slot */
	float orient[4];                   /* x y z w */
	float pos[3];                      /* metres */
} ohmd_cv1touch_sensor_pose;

/* Set by ohmd_ctx_create() to the cv1touch defaults: every field zero except
 * controller_idle_timeout_s. */
typedef struct ohmd_cv1touch_config {
	/* > 0: each update blocks up to this many ms for the next controller radio report, so a
	 * dedicated update thread wakes as soon as controller data lands. 0: upstream polling. */
	int radio_wait_ms;
	/* Register the headset with the optical tracker. false: headset is radio + exposure sync only. */
	bool hmd_tracking;
	/* Do not light the headset's tracking LEDs. */
	bool hmd_leds_off;
	/* Rift sensor serials to leave closed (NUL-terminated; empty entries unused). */
	char ignore_sensor_serials[8][32];
	/* true: never place sensors at runtime (no provisional placement). Sensors listed in
	 * fixed_poses track with that pose; any other sensor only observes (calibration capture). */
	bool fixed_poses_only;
	ohmd_cv1touch_sensor_pose fixed_poses[8];
	/* Shorten the controllers' idle timeout while two controllers of one hand are awake, and restore it. */
	bool manage_idle_timeout;
	/* With manage_idle_timeout: seconds a motionless controller stays awake (5..86400), or 0 to
	 * keep it awake while the context runs. ohmd_ctx_create() sets the firmware default, 60. */
	uint32_t controller_idle_timeout_s;
} ohmd_cv1touch_config;

typedef struct ohmd_cv1touch_controller {
	bool calibrated;                   /* factory calibration read and tracked device created */
	uint64_t device_time_ns;           /* controller clock (unwrapped) of the newest IMU sample */
	uint64_t received_host_ns;         /* host time the radio report carrying that sample was read */
	uint64_t filter_ns;                /* time that sample spent in the engine's IMU update, lock wait included */
	uint64_t last_pose_fix_device_ns;  /* newest accepted optical position fix, device clock; 0 = never */
	uint64_t last_orient_fix_device_ns;
	float view_orient[4];              /* x y z w: engine output pose (position hold + output filter) */
	float view_pos[3];
	float view_lin_vel[3];
	float view_ang_vel[3];
	float view_lin_acc[3];
	float raw_orient[4];               /* unfiltered UKF state mapped to the device frame */
	float raw_pos[3];
	float pos_stddev[3];               /* sqrt(diag(P)), fusion frame */
	float rot_stddev[3];
	float gyro_raw[3];                 /* rad/s, IMU frame, bias not removed */
	float gyro_bias[3];                /* UKF gyro bias estimate, IMU frame */
	uint8_t buttons;                   /* 0x1 A/X, 0x2 B/Y, 0x4 Oculus (right) / Menu (left), 0x8 stick */
	float trigger;
	float grip;
	float stick[2];
	float cap[5];                      /* stick, b_y, trigger, a_x, thumbrest; 1.0 = calibrated touch level, unclamped */
	int32_t device_id;                 /* OpenHMD device id: 1 right, 2 left */
	float imu_accel[3];                /* newest IMU sample, factory-calibrated, IMU frame: m/s^2 */
	float imu_gyro[3];                 /* same sample: rad/s */
	int32_t battery;                   /* percent, the selected controller's newest report; -1 unknown */
	bool stream_overlap;               /* another controller of this hand is sending too (rift-cv1touch-touch.h) */
} ohmd_cv1touch_controller;

#define OHMD_CV1TOUCH_STREAM_ERROR_NONE 0u
#define OHMD_CV1TOUCH_STREAM_ERROR_LIKELY_USB_BANDWIDTH 1u
#define OHMD_CV1TOUCH_STREAM_ERROR_OTHER 2u
#define OHMD_CV1TOUCH_STREAM_ERROR_SENSOR_INIT 3u /* sensor or radio setup failed after stream start */
#define OHMD_CV1TOUCH_STREAM_ERROR_LIKELY_USB_MEMORY 4u

#define OHMD_CV1TOUCH_ATTACHMENT_UNKNOWN 0u
#define OHMD_CV1TOUCH_ATTACHMENT_USB 1u /* legacy location only; not an incarnation */
#define OHMD_CV1TOUCH_ATTACHMENT_WINDOWS 2u
#define OHMD_CV1TOUCH_ATTACHMENT_SYSFS 3u

/* Discovery identity, retained even when the stream fails and its object is freed.
 * SYSFS: data[0] packs bus/address in its low two bytes; data[1..2] are the
 * low/high halves of the pinned directory's inode. The pin lives with the start
 * record, so kernfs cannot reuse that identity; equal inode means the same port
 * directory, with exact (zero-tolerance) incarnation matching.
 * Windows: data[0..1] are LastArrivalDate for USB\VID_2833&PID_0211\<serial>.
 * Unknown and legacy location-only identities cannot consume a new attachment. */
typedef struct ohmd_cv1touch_sensor_attachment {
	uint32_t kind;
	uint32_t data[3];
} ohmd_cv1touch_sensor_attachment;

/* Last USB video start attempt for each serial, separate from the sensor sample
 * ABI. A successful attempt clears the failure and records the setting it used.
 * Records can outlive unplugging: callers must forget on detach; engine close
 * frees all records. Current presence/video requires OS enumeration and counters.
 * Engine thread only. */
typedef struct ohmd_cv1touch_sensor_stream {
	char serial[32];
	uint32_t error_kind;
	int32_t error_code;                /* raw libusb/start return code, zero on success */
	int32_t os_error;                  /* Linux caller errno, possibly clobbered; zero if unavailable */
	int32_t alt_setting;               /* setting used by that attempt; zero if it failed */
	ohmd_cv1touch_sensor_attachment attachment; /* replaces reserved bytes; still 64 bytes */
} ohmd_cv1touch_sensor_stream;

/* Separate acquisition diagnostics: frames delivered before any analysis lock or
 * queue. Serial-keyed and 64-bit; the existing released-buffer sample is unchanged. */
typedef struct ohmd_cv1touch_sensor_video {
	char serial[32];
	uint64_t frames_received;
} ohmd_cv1touch_sensor_video;

#define OHMD_CV1TOUCH_VIDEO_UNKNOWN 0
#define OHMD_CV1TOUCH_VIDEO_RAW 1
#define OHMD_CV1TOUCH_VIDEO_JPEG 2

/* Independent quality diagnostics; does not extend the 40-byte acquisition record.
 * USB3 uses raw video; USB2 uses JPEG in normal tracking and calibration too.
 * Decoded counts JPEG images accepted as packed GRAY8, not raw images. Dropped
 * counts rejected image candidates, excluding queue eviction/buffer starvation.
 * Counters are cumulative for this native device's lifetime, not logging windows. */
typedef struct ohmd_cv1touch_sensor_video_quality {
	char serial[32];
	uint64_t frames_decoded;
	uint64_t frames_dropped;
	uint32_t video_format;             /* OHMD_CV1TOUCH_VIDEO_* */
	uint32_t reserved;                 /* zero */
} ohmd_cv1touch_sensor_video_quality;

typedef struct ohmd_cv1touch_sensor {
	char serial[32];
	bool have_camera_pose;
	uint8_t usb_gone; /* Live: 0/1, retained NO_DEVICE. Older recordings stored padding here. */
	float camera_orient[4];            /* camera -> world */
	float camera_pos[3];
	uint32_t frames;                   /* cumulative frames released */
	uint32_t pose_fixes[3];            /* cumulative accepted optical fixes per OpenHMD device id: 0 headset, 1 right, 2 left */
	/* factory intrinsics, OpenCV fisheye model */
	int32_t width, height;
	float fx, fy, cx, cy;
	float k[4];
} ohmd_cv1touch_sensor;

typedef struct ohmd_cv1touch_blob {
	float x, y;
	uint16_t width, height;
	uint32_t area;
	int32_t led_id;                    /* (OpenHMD device id << 8) | LED index, or negative if unlabelled */
} ohmd_cv1touch_blob;

typedef struct ohmd_cv1touch_led {
	float pos[3];                      /* metres, controller model frame */
	float dir[3];                      /* unit LED normal */
} ohmd_cv1touch_led;                   /* 24 bytes */

/* Identity confirmed from camera/IMU relative motion, independently of the calibrated pose.
 * This permits agreement checks only; it never bypasses the consumer's fusion attitude gate. */
#define OHMD_CV1TOUCH_MATCH_INSPECTION_IDENTITY (1u << 16)
/* The inspected hand's own turn on this exposure could establish identity: at least thirty
 * degrees, clearly different from the other hand's, or an identity already established.
 * Without it, an inspection that found the hand only shows that the hands were too still. */
#define OHMD_CV1TOUCH_MATCH_INSPECTION_MOTION (1u << 17)

typedef struct ohmd_cv1touch_frame_device {
	int32_t device_id;                 /* OpenHMD device id: 0 headset, 1 right, 2 left */
	uint32_t match_flags;              /* RIFT_POSE_MATCH_* of the final evaluation: 0x1 good, 0x2 strong */
	uint64_t device_time_ns;           /* device clock at this exposure */
	int32_t matched_blobs;
	int32_t visible_leds;
	uint32_t pose_valid;               /* 1: cam_orient/cam_pos hold this frame's pose */
	uint32_t identity_epoch_lo;         /* low word of the inspection identity epoch; zero for ordinary matching */
	float cam_orient[4];               /* object -> camera (OpenCV camera axes), x y z w */
	float cam_pos[3];
	uint32_t identity_epoch_hi;         /* high word; the frame layout is unchanged */
} ohmd_cv1touch_frame_device;          /* 64 bytes */

typedef struct ohmd_cv1touch_frame_info {
	char serial[32];
	uint64_t frame_start_host_ns;
	uint32_t exposure_valid;
	uint32_t exposure_count;           /* HMD exposure counter (16-bit, wraps), shared by synced sensors */
	uint32_t exposure_hmd_ts;
	uint32_t n_devices;
	ohmd_cv1touch_frame_device devices[3];
} ohmd_cv1touch_frame_info;            /* 248 bytes */

#define OHMD_CV1TOUCH_REPORT_HMD 0
#define OHMD_CV1TOUCH_REPORT_RADIO 1

/* Called from sensor analysis threads with the sensor lock held: copy and return quickly.
 * lifetime: the sensor object's, never 0 and never reused in the process, so that a consumer can
 * tell a replugged sensor's frames from those of the object it replaced (see sensor_added). */
typedef void (*ohmd_cv1touch_frame_cb)(void *user, uint64_t lifetime, const ohmd_cv1touch_frame_info *info,
                                       int n_blobs, const ohmd_cv1touch_blob *blobs);
/* Called from sensor analysis threads, just before the frame callback for the same frame, with its
 * GRAY8 pixels (valid only during the call): copy what is needed and return quickly. */
typedef void (*ohmd_cv1touch_image_cb)(void *user, uint64_t lifetime, const ohmd_cv1touch_frame_info *info,
                                       int width, int height, int stride, const uint8_t *pixels);
/* Called from the update thread for every HID report read from the headset or its radio. */
typedef void (*ohmd_cv1touch_report_cb)(void *user, int source, uint64_t host_ns, const uint8_t *data, int len);
/* Ordered Touch activity from the decoder that owns the clock: reader 0 is the engine, 1 the
 * dedicated radio decoder. Empty beacons never advance device time. Set before opening devices;
 * the callback must not allocate, lock or wait. */
typedef void (*ohmd_cv1touch_activity_cb)(void *user, int reader, int device_id,
        uint64_t device_ns, uint64_t received_ns, bool asleep, float gyro_squared);
/* Cold discovery only. The caller's immutable snapshot must precede native USB
 * enumeration; a missing serial is unknown, never looked up after a failed start. */
typedef void (*ohmd_cv1touch_sensor_attachment_cb)(void *user, const char *serial,
	ohmd_cv1touch_sensor_attachment *out);

OHMD_APIENTRYDLL void OHMD_APIENTRY ohmd_cv1touch_configure(ohmd_context *ctx, const ohmd_cv1touch_config *config);
/* Replaces controller_idle_timeout_s while devices run (0, or 5..86400 seconds); the radio delivers
 * it to each controller as it is next heard. Returns 0, or -1 on invalid arguments. Any thread. */
OHMD_APIENTRYDLL int OHMD_APIENTRY ohmd_cv1touch_set_controller_idle_timeout(ohmd_context *ctx, uint32_t seconds);
/* Complete lists, copied transactionally into the context. Call before opening devices.
 * Overrides the legacy inline eight-entry lists. Serials must be unique within each list,
 * 1..31 ASCII alphanumeric characters; poses must be finite with unit quaternions.
 * Returns -1 on invalid input/allocation or if a device is already open. */
OHMD_APIENTRYDLL int OHMD_APIENTRY ohmd_cv1touch_configure_sensors(ohmd_context *ctx,
        const char (*ignored)[32], size_t ignored_count,
        const ohmd_cv1touch_sensor_pose *poses, size_t pose_count);
/* Normal continuity loss ends an epoch without discrediting its earlier identity. A
 * retrospective invalidation retracts its earlier evidence. Delivered under the sensor lock,
 * separately from camera frames so a consumer can retain notices even when it drops frames. */
#define OHMD_CV1TOUCH_IDENTITY_STARTED 1u
#define OHMD_CV1TOUCH_IDENTITY_ENDED 2u
#define OHMD_CV1TOUCH_IDENTITY_INVALIDATED 3u
typedef struct ohmd_cv1touch_inspection_identity {
	char serial[32];
	uint64_t epoch;
	int32_t device_id;
	uint32_t state;
} ohmd_cv1touch_inspection_identity;   /* 48 bytes */
/* Notices continue after the sensor object is retired, with retired set, so that a consumer can
 * still retract judgments it made from that object. */
typedef void (*ohmd_cv1touch_identity_cb)(void *user, uint64_t lifetime, bool retired,
        const ohmd_cv1touch_inspection_identity *identity, uint64_t host_ns);
OHMD_APIENTRYDLL void OHMD_APIENTRY ohmd_cv1touch_set_identity_callback(ohmd_context *ctx,
        ohmd_cv1touch_identity_cb cb, void *user);

/* Called before an inspection frame enters long search, so the consumer can retain its
 * exposure-time prior. remaining_ns is the search deadline's remaining duration. It may still come
 * after the sensor object is retired. */
typedef void (*ohmd_cv1touch_search_cb)(void *user, uint64_t lifetime, const ohmd_cv1touch_frame_info *info,
        uint64_t remaining_ns);
OHMD_APIENTRYDLL void OHMD_APIENTRY ohmd_cv1touch_set_search_callback(ohmd_context *ctx, ohmd_cv1touch_search_cb cb, void *user);
OHMD_APIENTRYDLL void OHMD_APIENTRY ohmd_cv1touch_set_frame_callback(ohmd_context *ctx, ohmd_cv1touch_frame_cb cb, void *user);
OHMD_APIENTRYDLL void OHMD_APIENTRY ohmd_cv1touch_set_image_callback(ohmd_context *ctx, ohmd_cv1touch_image_cb cb, void *user);
OHMD_APIENTRYDLL void OHMD_APIENTRY ohmd_cv1touch_set_report_callback(ohmd_context *ctx, ohmd_cv1touch_report_cb cb, void *user);
OHMD_APIENTRYDLL void OHMD_APIENTRY ohmd_cv1touch_set_activity_callback(ohmd_context *ctx, ohmd_cv1touch_activity_cb cb, void *user);
OHMD_APIENTRYDLL void OHMD_APIENTRY ohmd_cv1touch_set_sensor_attachment_callback(ohmd_context *ctx, ohmd_cv1touch_sensor_attachment_cb cb, void *user);
OHMD_APIENTRYDLL uint32_t OHMD_APIENTRY ohmd_cv1touch_get_io_errors(ohmd_device *device);

/* A radio in place of the headset's, served by the caller (cv1touch's FreeTouch dongle). Set
 * before ohmd_ctx_probe, the Rift driver lists its two controllers and no headset, and opens no
 * headset: no keepalive, no feature reports, and the sensors' exposures come from exposure. The
 * callbacks run on the thread that updates the devices.
 * read_report: the next controller report into buf, as hid_read_timeout: its length, 0 when none
 *   came within wait_ms, < 0 once the radio is gone.
 * read_flash: length bytes of a controller's flash at offset, polled with the same arguments:
 *   1 while the read is under way, 0 once data holds them, < 0 when it failed.
 * send_haptics: 0 once the radio has the vibration, < 0 when it could not be sent.
 * cancel: give up the read under way.
 * exposure: 1 when the sensors made an exposure since the last call that returned 1, with its
 *   time (exposure_ts) and that of the poll it was learnt from (poll_ts), both on the radio's
 *   clock (µs), its count, and its time on the host's monotonic clock (host_ns, ns, the clock
 *   ohmd_monotonic_get reads), or 0 when unknown; 0 when none. Each pass of the update thread
 *   asks once.
 * address: the radio address the sensors synchronise to. */
typedef struct ohmd_cv1touch_radio {
	void *user;
	int (*read_report)(void *user, unsigned char *buf, int size, int wait_ms);
	int (*read_flash)(void *user, uint8_t device_type, uint16_t offset, uint16_t length, uint8_t *data);
	int (*send_haptics)(void *user, uint8_t device_type, bool low_freq, uint8_t amplitude);
	void (*cancel)(void *user);
	int (*exposure)(void *user, uint32_t *poll_ts, uint32_t *exposure_ts, uint16_t *count, uint64_t *host_ns);
	uint8_t address[5];
} ohmd_cv1touch_radio;
OHMD_APIENTRYDLL void OHMD_APIENTRY ohmd_cv1touch_set_radio(ohmd_context *ctx, const ohmd_cv1touch_radio *radio);
/* Process-wide log receiver, installed before any engine worker starts and not changed while
 * workers run. Each callback borrows one complete line, at most 2048 bytes, with its original
 * prefix. Overlong lines are marked as truncated. The receiver must not block. With NULL,
 * ordinary diagnostics keep their original stdout/stderr streams; assertions still abort
 * without synchronous output. Does not change descriptor flags. */
typedef void (*ohmd_cv1touch_log_cb)(const char *bytes, size_t len);
OHMD_APIENTRYDLL void OHMD_APIENTRY ohmd_cv1touch_set_log_callback(ohmd_cv1touch_log_cb callback);
/* Same installation/lifetime rules. A native assertion enqueues its diagnostic, calls this
 * best-effort bounded drain (which must return even with a blocked writer), then aborts.
 * NULL skips the drain. It never calls ordinary stdio or joins native workers. */
typedef void (*ohmd_cv1touch_log_fatal_cb)(void);
OHMD_APIENTRYDLL void OHMD_APIENTRY ohmd_cv1touch_set_log_fatal_callback(ohmd_cv1touch_log_fatal_cb callback);
/* C-boundary panic: drain once and abort silently. Recursive receivers/fatal handlers skip
 * callbacks and the drain. Ordinary thread context only; not async-signal-safe. */
#ifdef _MSC_VER
__declspec(noreturn)
#else
__attribute__((noreturn))
#endif
OHMD_APIENTRYDLL void OHMD_APIENTRY ohmd_cv1touch_abort(void);



/* A decoder for radio reports read through a second handle on the radio's hidraw node (each reader
 * gets every report), for a thread of the daemon's own: it decodes on its own copy of each
 * controller's state and never waits on the engine. Only factory calibration comes from the
 * engine, once fetched; until then a controller's messages are skipped. Its device clocks are its
 * own (they start at its first sample), so its samples' device times only compare among
 * themselves. `device`: any device of the headset; the decoder must be freed before it closes. */
typedef struct ohmd_cv1touch_radio_decoder ohmd_cv1touch_radio_decoder;
OHMD_APIENTRYDLL ohmd_cv1touch_radio_decoder *OHMD_APIENTRY ohmd_cv1touch_radio_decoder_new(ohmd_device *device);
OHMD_APIENTRYDLL void OHMD_APIENTRY ohmd_cv1touch_radio_decoder_free(ohmd_cv1touch_radio_decoder *dec);
/* One radio report received at host time `received_ns`: fills `out[0..n)` (room for 2) with the
 * IMU samples and inputs of its calibrated, non-empty Touch messages and returns n. */
OHMD_APIENTRYDLL int OHMD_APIENTRY ohmd_cv1touch_radio_decode(ohmd_cv1touch_radio_decoder *dec, const unsigned char *buf, int size,
		uint64_t received_ns, ohmd_cv1touch_controller *out);
/* The controllers (bit 1 << OpenHMD device id: 1 right, 2 left) the engine's brute-force pose search
 * leaves out while the decoder lives, because its owner tracks them itself or they are asleep. The
 * engine still matches them against its own priors, and a sensor with no pose yet still searches
 * for them. Freeing the decoder searches for all again. */
OHMD_APIENTRYDLL void OHMD_APIENTRY ohmd_cv1touch_radio_decoder_set_search_skip(ohmd_cv1touch_radio_decoder *dec,
		uint32_t device_mask);
/* Synchronously set image demand by serial. The callback must not reenter the engine;
 * NULL restores demand for every sensor. New streams start wanted. */
OHMD_APIENTRYDLL void OHMD_APIENTRY ohmd_cv1touch_radio_decoder_set_images_wanted(ohmd_cv1touch_radio_decoder *dec,
		int (*wanted)(const char *serial, uint64_t lifetime, void *data), void *data);
/* Stable factory-calibration identity, 32 lowercase hex bytes + NUL. Returns -1 until
 * calibrated or on invalid arguments. Engine thread only. Does not change sample ABI. */
OHMD_APIENTRYDLL int OHMD_APIENTRY ohmd_cv1touch_get_controller_identity(ohmd_device *device, char *out, int size);
/* Atomic calibration generation for this controller (0 until calibrated; increments on every
 * live controller swap). */
OHMD_APIENTRYDLL uint32_t OHMD_APIENTRY ohmd_cv1touch_get_controller_calibration_gen(ohmd_device *device);
/* Calibration generation currently loaded in the radio decoder for device_id (1 right, 2 left),
 * or 0 until decoded with a calibration. */
OHMD_APIENTRYDLL uint32_t OHMD_APIENTRY ohmd_cv1touch_radio_decoder_calibration_gen(const ohmd_cv1touch_radio_decoder *dec, int device_id);
OHMD_APIENTRYDLL int OHMD_APIENTRY ohmd_cv1touch_get_controller(ohmd_device *device, ohmd_cv1touch_controller *out);
/* The controller's factory LED model: number of LEDs written (0 until read over the radio), -1 on error. */
OHMD_APIENTRYDLL int OHMD_APIENTRY ohmd_cv1touch_get_led_model(ohmd_device *device, ohmd_cv1touch_led *out, int max);
OHMD_APIENTRYDLL int OHMD_APIENTRY ohmd_cv1touch_get_sensor_count(ohmd_device *device);
OHMD_APIENTRYDLL int OHMD_APIENTRY ohmd_cv1touch_get_sensor(ohmd_device *device, int index, ohmd_cv1touch_sensor *out);
/* Current sensor acquisition counters; indices change as sensors are added or released.
 * Returns -1 past the last record. Engine thread only; counters are atomic. */
OHMD_APIENTRYDLL int OHMD_APIENTRY ohmd_cv1touch_get_sensor_video(ohmd_device *device, int index, ohmd_cv1touch_sensor_video *out);
/* Current quality counters and negotiated input format. Same enumeration and
 * engine-thread-only rules as acquisition; no locks or device I/O. */
OHMD_APIENTRYDLL int OHMD_APIENTRY ohmd_cv1touch_get_sensor_video_quality(ohmd_device *device, int index, ohmd_cv1touch_sensor_video_quality *out);
/* Last start-attempt results, keyed by serial, including failed starts. Indices
 * change as sensors are added or forgotten; returns -1 past the last record. Engine thread only. */
OHMD_APIENTRYDLL int OHMD_APIENTRY ohmd_cv1touch_get_sensor_stream(ohmd_device *device, int index, ohmd_cv1touch_sensor_stream *out);
/* The callback lifetime of this serial's open sensor object that is not retired. Returns 0, or -1
 * when there is none or on invalid arguments. Engine thread only. */
OHMD_APIENTRYDLL int OHMD_APIENTRY ohmd_cv1touch_get_sensor_lifetime(ohmd_device *device, const char *serial, uint64_t *out);
/* Forget a detached serial's last-start record and its attachment pin. A sensor object of that
 * serial is freed by ohmd_cv1touch_release_sensor, not here. Idempotent; returns 0, or -1 on
 * invalid arguments/context. Engine thread only. */
OHMD_APIENTRYDLL int OHMD_APIENTRY ohmd_cv1touch_forget_sensor_stream(ohmd_device *device, const char *serial);
/* Retires this serial's open sensors, fencing in-flight native pose commits and frame callbacks,
 * until ohmd_cv1touch_release_sensor frees them (or the engine closes). Idempotent, including
 * when the serial is not open. Thread-safe while the device lives: the only call allowed away
 * from the engine thread. */
OHMD_APIENTRYDLL int OHMD_APIENTRY ohmd_cv1touch_retire_sensor(ohmd_device *device, const char *serial);

/* Live sensor lifecycle. A sensor plugged in while the engine runs is opened and started by the
 * engine's own worker thread (cv1t-sensors), never on the engine thread, and joins the roster
 * when the engine thread polls for it. Its frames neither move a controller nor reach the frame
 * callback before it joins, and from then on only frames that started after its start returned
 * do: earlier ones were exposed before the sensor's radio followed the headset. */
#define OHMD_CV1TOUCH_SENSOR_ADD_STARTED 1u      /* in the roster now, with its last-start record */
#define OHMD_CV1TOUCH_SENSOR_ADD_START_FAILED 2u /* opened, but its video did not start; recorded */
#define OHMD_CV1TOUCH_SENSOR_ADD_NOT_FOUND 3u    /* no such USB device (yet, or any more) */
#define OHMD_CV1TOUCH_SENSOR_ADD_STALE 4u        /* another connection is at that place now */
#define OHMD_CV1TOUCH_SENSOR_ADD_OPEN_FAILED 5u  /* opening or setting up the device failed */
#define OHMD_CV1TOUCH_SENSOR_ADD_REJECTED 6u     /* ignored, unreadable, another serial or already open */

/* One finished add. stream: serial and attachment as requested (as pinned, for SYSFS); for
 * STARTED and START_FAILED, the start attempt as recorded. error_code: libusb's (or a negative
 * errno) for OPEN_FAILED and START_FAILED, else 0. open_ms: finding, opening and setting up the
 * device, calibration read included; start_ms: starting its video, through the radio setup. */
typedef struct ohmd_cv1touch_sensor_added {
	ohmd_cv1touch_sensor_stream stream;
	uint32_t outcome;                  /* OHMD_CV1TOUCH_SENSOR_ADD_* */
	int32_t error_code;
	uint32_t open_ms;
	uint32_t start_ms;
	uint64_t lifetime;                 /* STARTED: the object's callback lifetime; else 0 */
} ohmd_cv1touch_sensor_added;          /* 88 bytes */

/* Flags for ohmd_cv1touch_add_sensor_with_flags. */
#define OHMD_CV1TOUCH_SENSOR_ADD_RESET_USB 1u
/* Adopted out of tracking from its first frame: as an inspection of the controllers whose
 * deadline has passed, it neither searches nor tracks with its pose, until a pose is set. */
#define OHMD_CV1TOUCH_SENSOR_ADD_PARKED 2u

/* Asks the worker to open and start the sensor serial at attachment `key`. SYSFS keys (Linux) must
 * match the device's pinned directory inode, or the add is STALE without opening it. WINDOWS keys
 * are matched by serial among Rift Sensors no open sensor holds, and recorded as given. pose: the
 * camera -> world pose it starts with (NULL: as at open); it must name serial. Never blocks on
 * USB. Returns 0 when queued, 1 when that serial is already open (and not retired), queued or
 * starting, -1 on invalid arguments or when the worker cannot start. Engine thread only. */
OHMD_APIENTRYDLL int OHMD_APIENTRY ohmd_cv1touch_add_sensor(ohmd_device *device, const char *serial,
	const ohmd_cv1touch_sensor_attachment *key, const ohmd_cv1touch_sensor_pose *pose);
/* As ohmd_cv1touch_add_sensor, with optional OHMD_CV1TOUCH_SENSOR_ADD_* flags.
 * OHMD_CV1TOUCH_SENSOR_ADD_PARKED keeps it out of tracking (see above).
 * OHMD_CV1TOUCH_SENSOR_ADD_RESET_USB requests a libusb_reset_device before claiming interfaces
 * and starting the stream (after verifying serial identity). Unknown flags return -1. */
OHMD_APIENTRYDLL int OHMD_APIENTRY ohmd_cv1touch_add_sensor_with_flags(ohmd_device *device,
	const char *serial, const ohmd_cv1touch_sensor_attachment *key,
	const ohmd_cv1touch_sensor_pose *pose, uint32_t flags);
/* Takes up to max finished adds, in the order they finished. A STARTED sensor joins the roster
 * here, given every controller the engine tracks; a duplicate of an open serial is freed instead
 * and returned REJECTED. Retired sensors of that serial still in the roster are released first.
 * Returns the count, or -1 on invalid arguments. Engine thread only. */
OHMD_APIENTRYDLL int OHMD_APIENTRY ohmd_cv1touch_poll_sensor_adds(ohmd_device *device,
	ohmd_cv1touch_sensor_added *out, int max);
/* Retires every roster sensor of this serial, takes it out of the roster and has the worker free
 * it (the engine thread does, if the worker cannot start). The stream record stays until
 * ohmd_cv1touch_forget_sensor_stream. Idempotent. Returns 0, or -1 on invalid arguments. Engine
 * thread only. */
OHMD_APIENTRYDLL int OHMD_APIENTRY ohmd_cv1touch_release_sensor(ohmd_device *device, const char *serial);
/* Idle sensor video states (ohmd_cv1touch_set_video_state). */
typedef enum ohmd_cv1touch_video_state {
	/* Streaming. */
	OHMD_CV1TOUCH_VIDEO_ACTIVE = 0,
	/* Fast sleep: the image sensor is in soft standby (PLL and trigger input off) and every
	 * transfer is cancelled and reaped, while the interface keeps its streaming alternate setting.
	 * Waking takes about 50 ms. A sensor whose standby fails is suspended instead. */
	OHMD_CV1TOUCH_VIDEO_STANDBY = 1,
	/* Deep sleep: every transfer is cancelled and reaped and the interface returns to alternate
	 * setting 0, which frees its USB bandwidth and powers the bridge down. Waking takes about a
	 * second of USB setup. */
	OHMD_CV1TOUCH_VIDEO_SUSPENDED = 2,
} ohmd_cv1touch_video_state;
/* Has the `cv1t-sensors` worker bring every roster sensor's video to `state`, while the devices
 * stay open, calibrated and in the roster and the headset radio keeps running. Waking restarts
 * every sensor that is not retired, concurrently, with one serial retry of each failed full
 * start; each sensor's frames count from its own restart on. Never blocks on USB: the engine
 * thread only queues the request. A request made while the worker is still applying another runs
 * once that one ends, so the last request always wins. A sensor added while asleep joins
 * suspended. Returns 0 when the sensors already are in that state, 1 while the worker may not
 * have reached it yet, or -1 on invalid arguments or when the worker cannot start (nothing
 * changes). Engine thread only. */
OHMD_APIENTRYDLL int OHMD_APIENTRY ohmd_cv1touch_set_video_state(ohmd_device *device, int state);
/* Settles ohmd_cv1touch_set_video_state: returns 1 while the worker may not have reached the
 * requested state, 0 once it has, or -1 on invalid arguments. The call that settles a wake
 * records each sensor's stream and releases every sensor that is still asleep, as
 * ohmd_cv1touch_release_sensor does, with its first attempt's error in its last-start record, for
 * the owner to add again; it stores how many in *out_failed (0 on every other call) when non-NULL.
 * Engine thread only, once per engine pass while a transition is pending. */
OHMD_APIENTRYDLL int OHMD_APIENTRY ohmd_cv1touch_poll_video_state(ohmd_device *device, int *out_failed);
/* The state last requested (an ohmd_cv1touch_video_state), or -1 on invalid arguments. Engine
 * thread only. */
OHMD_APIENTRYDLL int OHMD_APIENTRY ohmd_cv1touch_get_video_state(ohmd_device *device);
/* Copies the 5-byte address of the radio the controllers are served by (the headset's or the
 * external radio's) into out. Returns 0, or -1 on invalid arguments. */
OHMD_APIENTRYDLL int OHMD_APIENTRY ohmd_cv1touch_get_radio_address(ohmd_device *device, uint8_t out[5]);
/* Gives the sensor pose->serial names the camera -> world pose it tracks with from now on, as its
 * fixed pose at start did; applied by the sensor's own analysis thread before its next frame.
 * Returns 0, or -1 when no such sensor is open. */
OHMD_APIENTRYDLL int OHMD_APIENTRY ohmd_cv1touch_set_sensor_pose(ohmd_device *device, const ohmd_cv1touch_sensor_pose *pose);

/* Inspect only device_mask (1 << device id), keeping the calibrated pose and the other
 * devices' fast tracking. Inspected devices export validated labels without fusing poses.
 * timeout_ns bounds search cooperatively; restoring a pose cancels and drains its old work. */
OHMD_APIENTRYDLL int OHMD_APIENTRY ohmd_cv1touch_inspect_sensor(ohmd_device *device, const char *serial, uint32_t device_mask, uint64_t timeout_ns);
/* 1 once the queued pose is applied and its previous long search has stopped, 0 while pending,
 * -1 if the sensor is not open. Query after set_sensor_pose before inspecting another sensor. */
OHMD_APIENTRYDLL int OHMD_APIENTRY ohmd_cv1touch_sensor_pose_applied(ohmd_device *device, const char *serial);

#ifdef __cplusplus
}
#endif

#endif
