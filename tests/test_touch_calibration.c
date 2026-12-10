// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 michaelkrauty
/* Exercise malformed cached and radio calibration, with explicit ownership counts.
 * HID and cache operations are synthetic; no devices or user files are accessed. */
#include <errno.h>
#include <stdint.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "test_util.h"

static void *held[8];
static size_t owned;
static int fail_alloc, fail_radio_alloc;
static void *cal_realloc(void *p, size_t size)
{
	if (fail_radio_alloc) { fail_radio_alloc = 0; return NULL; }
	return realloc(p, size);
}
static void *cal_malloc(size_t size)
{
	if (fail_alloc) { fail_alloc = 0; return NULL; }
	void *p = malloc(size);
	CHECK(p != NULL && owned < sizeof held / sizeof held[0]);
	held[owned++] = p;
	return p;
}
static void cal_free(void *p)
{
	if (!p) return;
	size_t i;
	for (i = 0; i < owned && held[i] != p; i++) {}
	CHECK(i < owned);
	held[i] = held[--owned];
	free(p);
}

static int warning_logs, syntax_logs;
static char diagnostics[4096];
static int count_printf(const char *format, ...)
{
	va_list args;
	va_start(args, format);
	if (strcmp(format, "[%s] ") == 0) {
		const char *level = va_arg(args, const char *);
		if (strcmp(level, "WW") == 0 || strcmp(level, "EE") == 0) warning_logs++;
	}
	va_end(args);
	va_start(args, format);
	size_t used = strlen(diagnostics);
	vsnprintf(diagnostics + used, sizeof diagnostics - used, format, args);
	va_end(args);
	return 0;
}
static int count_fprintf(FILE *stream, const char *format, ...)
{
	(void)stream; (void)format;
	syntax_logs++;
	return 0;
}
#define printf count_printf
#define realloc cal_realloc
#define malloc cal_malloc
#define free cal_free
#include "rift-hmd-radio.c"
#undef realloc
#undef malloc
#undef free
#include "packet.c"
static size_t live_nodes;
static int fail_node_after = -1, node_allocations;
static void *node_calloc(void)
{
	if (fail_node_after == 0) { fail_node_after = -1; return NULL; }
	if (fail_node_after > 0) fail_node_after--;
	void *p = calloc(1, sizeof(nx_json));
	CHECK(p != NULL);
	live_nodes++;
	node_allocations++;
	return p;
}
static void node_free(void *p)
{
	CHECK(p != NULL && live_nodes > 0);
	live_nodes--;
	free(p);
}
#define NX_JSON_CALLOC() node_calloc()
#define NX_JSON_FREE(json) node_free((void *)(json))
#define fprintf count_fprintf
#include "ext_deps/nxjson.c"
#undef fprintf
#undef NX_JSON_CALLOC
#undef NX_JSON_FREE

static size_t live_leds;
static int fail_led_alloc;
static void *led_calloc(size_t count, size_t size)
{
	CHECK(size == sizeof(rift_led));
	if (fail_led_alloc) { fail_led_alloc = 0; return NULL; }
	void *p = calloc(count, size);
	if (p) live_leds++;
	return p;
}
static void led_free(void *p)
{
	if (p) {
		CHECK(live_leds > 0);
		live_leds--;
		free(p);
	}
}
/* Use the real LED constructor/clear functions, counting their real heap allocations. */
#define get_feature_report hmd_get_feature_report
#define send_feature_report hmd_send_feature_report
#define calloc led_calloc
#define free led_free
#include "rift.c"
#undef get_feature_report
#undef send_feature_report
#undef calloc
#undef free
#include "omath.c"
#undef printf

/* Complete synthetic factory data, including every decoder input. */
#define INPUT_CALIBRATION "\"JoyXRangeMin\":0,\"JoyXRangeMax\":100,\"JoyXDeadMin\":40,\"JoyXDeadMax\":60," \
	"\"JoyYRangeMin\":0,\"JoyYRangeMax\":100,\"JoyYDeadMin\":40,\"JoyYDeadMax\":60," \
	"\"TriggerMinRange\":0,\"TriggerMidRange\":50,\"TriggerMaxRange\":100," \
	"\"MiddleMinRange\":0,\"MiddleMidRange\":50,\"MiddleMaxRange\":100," \
	"\"GyroCalibration\":[1,0,0,0,1,0,0,0,1,0,0,0]," \
	"\"AccCalibration\":[1,0,0,0,1,0,0,0,1,0,0,0]," \
	"\"CapSenseMin\":[0,0,0,0,0,0,0,0],\"CapSenseTouch\":[100,100,100,100,0,0,0,100],"
static const char valid_json[] = "{\"TrackedObject\":{\"JsonVersion\":2,\"ImuPosition\":[0,0,0],"
	INPUT_CALIBRATION "\"ModelPoints\":{\"Point0\":[0,0,0,0,1,0]}}}";
static const char *cached_json;
static int cache_writes, cache_reads, fail_cached_copy;
static uint8_t flash_hash[16];
static uint64_t hid_delay_ns;
static int flash_error, short_data, get_error, cache_error, update_fixture, pending_header;
static int data_fetches, haptic_writes, last_haptic;
static int fail_status_reads, set_config_error, hash_timeouts, status_reads;
static int simulate_flash, flash_offset, flash_length, hash_reads, flash_headers, hid_sends, pending_polls, short_response;
static const char *radio_json;
static uint64_t fake_time;
static int tracker_creations, imu_updates;
uint64_t ohmd_monotonic_get(ohmd_context *ctx) { (void)ctx; return fake_time; }
uint64_t ohmd_monotonic_per_sec(ohmd_context *ctx) { (void)ctx; return 1000000000; }
void ohmd_sleep(double seconds) { fake_time += (uint64_t)(seconds * 1e9); }
ohmd_mutex *ohmd_create_mutex(ohmd_context *ctx) { (void)ctx; return (ohmd_mutex *)(uintptr_t)1; }
void ohmd_destroy_mutex(ohmd_mutex *mutex) { (void)mutex; }
void ohmd_lock_mutex(ohmd_mutex *mutex) { (void)mutex; }
void ohmd_unlock_mutex(ohmd_mutex *mutex) { (void)mutex; }
rift_tracked_device *rift_tracker_add_device(rift_tracker_ctx *ctx, int id,
    posef *imu, posef *model, rift_leds *leds, rift_tracked_device_imu_calibration *calibration)
{
	CHECK(ctx && id > 0 && imu && model && leds && calibration);
	tracker_creations++;
	return (rift_tracked_device *)(uintptr_t)1;
}
void rift_tracked_device_imu_update(rift_tracked_device *device, uint64_t host_ns,
    uint32_t device_ts, float dt, const vec3f *gyro, const vec3f *accel, const vec3f *mag)
{
	CHECK(device && host_ns > 0 && device_ts > 0 && dt >= 0 && gyro && accel && mag);
	imu_updates++;
}

struct radio_transaction {
	uint64_t ready;
	bool status_read, data_read;
	unsigned char data[FEATURE_BUFFER_SIZE];
};
static struct radio_transaction transactions[2048];
static int independent_radio, transaction_count, transaction_data;
static unsigned char staged_data[FEATURE_BUFFER_SIZE];
static void queue_transaction(const unsigned char *control)
{
	CHECK(transaction_count < 2048);
	struct radio_transaction *tx = &transactions[transaction_count++];
	memset(tx, 0, sizeof *tx);
	tx->data[0] = RIFT_CMD_RADIO_READ_DATA;
	int offset = staged_data[3] | staged_data[4] << 8;
	int count = staged_data[5] | staged_data[6] << 8;
	bool flash = control[3] == 0x03;
	if (independent_radio == 2) {
		tx->ready = fake_time + 30000000;
	} else if (transaction_count == 1) {
		CHECK(flash && offset == 0x1bf0);
		tx->ready = fake_time;
	} else if (transaction_count == 2) {
		CHECK(flash && offset == 0);
		tx->ready = independent_radio == 3 ? 6600000000 : 3100000000; /* completes after timeout and radio reuse */
	} else {
		tx->ready = independent_radio == 3 ? fake_time + 30000000 : 3300000000;
	}
	if (!flash) {
		memcpy(tx->data, staged_data, 31);
	} else if (offset == 0x1bf0) {
		memcpy(tx->data + 7, flash_hash, 16);
	} else if (offset == 0) {
		size_t size = strlen(radio_json);
		tx->data[7] = 1;
		tx->data[9] = size & 0xff;
		tx->data[10] = size >> 8;
		memcpy(tx->data + 11, radio_json, size < 16 ? size : 16);
	} else {
		CHECK(offset >= 20 && count <= 20);
		memcpy(tx->data + 7, radio_json + offset - 4, count);
	}
}
static int transaction_response(unsigned char *data)
{
	if (data[0] == RIFT_CMD_RADIO_CONTROL) {
		for (int i = 0; i < transaction_count; i++) {
			struct radio_transaction *tx = &transactions[i];
			if (tx->ready <= fake_time && !tx->status_read) {
				tx->status_read = true;
				transaction_data = i;
				return FEATURE_BUFFER_SIZE;
			}
		}
		data[3] = 0x80;
		return FEATURE_BUFFER_SIZE;
	}
	CHECK(data[0] == RIFT_CMD_RADIO_READ_DATA && transaction_data >= 0);
	struct radio_transaction *tx = &transactions[transaction_data];
	CHECK(tx->status_read && tx->ready <= fake_time);
	tx->data_read = true;
	memcpy(data, tx->data, FEATURE_BUFFER_SIZE);
	data_fetches++;
	return FEATURE_BUFFER_SIZE;
}
/* Haptics-only protocol model: one live command, pending/clear/timeout status,
 * and an unread result retained for the production drain. No device is opened. */
static struct {
	uint64_t sent, ready, ack, delay;
	int hand, amplitude, low_freq, error;
} pulses[128];
static int pulse_model, pulse_count, pulse_active;
static int pulse_send(const unsigned char *data, size_t length)
{
	if (data[0] == RIFT_CMD_RADIO_READ_DATA) {
		CHECK(length == 31);
		memcpy(staged_data, data, length);
	} else {
		CHECK(data[0] == RIFT_CMD_RADIO_CONTROL && length >= 6);
		CHECK(data[3] == 2 && data[4] == 3);
		CHECK(pulse_active == -1 && pulse_count < 128);
		pulse_active = pulse_count++;
		pulses[pulse_active].sent = fake_time;
		pulses[pulse_active].ready = fake_time + pulses[pulse_active].delay;
		pulses[pulse_active].hand = data[5];
		pulses[pulse_active].amplitude = staged_data[7];
		pulses[pulse_active].low_freq = staged_data[3] != 0;
	}
	return (int)length;
}
static int pulse_response(unsigned char *data, size_t length)
{
	if (data[0] == RIFT_CMD_RADIO_READ_DATA) return (int)length;
	CHECK(data[0] == RIFT_CMD_RADIO_CONTROL && pulse_active >= 0);
	if (fake_time < pulses[pulse_active].ready) data[3] = 0x80;
	else if (pulses[pulse_active].error == -EIO) {
		pulses[pulse_active].error = 0;
		return 1; /* a short status does not consume completion */
	} else {
		if (pulses[pulse_active].error == -ETIMEDOUT) data[3] = 8;
		pulses[pulse_active].ack = fake_time;
		pulse_active = -1;
	}
	return (int)length;
}
/* Idle-timeout model: records every command, answers it with the chosen status and keeps the
 * controller's value, which a successful write changes only if idle_applies is set. */
static struct { int write, ok, device; uint32_t value; uint64_t t; } idle_log[512];
static int idle_model, idle_count, idle_active, idle_fail_next, idle_applies, idle_queue_n, idle_queue_i;
static uint32_t idle_value, idle_queue[8];
static unsigned char idle_staged[31];
static int idle_send(const unsigned char *data, size_t length)
{
	CHECK(idle_count < 512 && length >= 6 && (data[3] == 2 || data[3] == 3));
	int i = idle_count++;
	idle_log[i].write = data[3] == 2;
	idle_log[i].ok = idle_fail_next == 0;
	idle_log[i].device = data[5];
	idle_log[i].t = fake_time;
	if (idle_fail_next > 0) idle_fail_next--;
	uint32_t staged = idle_staged[3] | idle_staged[4] << 8 | idle_staged[5] << 16 | (uint32_t)idle_staged[6] << 24;
	if (idle_log[i].write) {
		idle_log[i].value = staged;
		if (idle_log[i].ok && idle_applies) idle_value = staged;
	} else {
		CHECK(staged == 0);
		idle_log[i].value = idle_queue_i < idle_queue_n ? idle_queue[idle_queue_i++] : idle_value;
	}
	idle_active = 1;
	return (int)length;
}
static int idle_response(unsigned char *data, size_t length)
{
	if (data[0] == RIFT_CMD_RADIO_CONTROL) {
		const int i = idle_count - 1;
		if (!idle_log[i].ok) data[3] = 0x08;
		idle_active = idle_log[i].ok && !idle_log[i].write ? 2 : 0;
	} else {
		CHECK(idle_active == 2);
		uint32_t v = idle_log[idle_count - 1].value;
		for (int b = 0; b < 4; b++) data[3 + b] = (v >> (8 * b)) & 0xff;
		idle_active = 0;
	}
	return (int)length;
}
int hid_send_feature_report(hid_device *handle, const unsigned char *data, size_t length)
{
	CHECK(handle != NULL && data != NULL);
	fake_time += hid_delay_ns;
	hid_sends++;
	if (idle_model && data[0] == RIFT_CMD_RADIO_READ_DATA) memcpy(idle_staged, data, 31);
	if (idle_model && data[0] == RIFT_CMD_RADIO_CONTROL && data[4] == RIFT_HMD_RADIO_IDLE_TIMEOUT_CONTROL)
		return idle_send(data, length);
	if (pulse_model) return pulse_send(data, length);
	if (independent_radio) {
		if (data[0] == RIFT_CMD_RADIO_READ_DATA) memcpy(staged_data, data, length);
		else { CHECK(data[0] == RIFT_CMD_RADIO_CONTROL); queue_transaction(data); }
		return (int)length;
	}
	if (simulate_flash && data[0] == RIFT_CMD_RADIO_CONTROL && data[3] == 0x02 && data[4] == 0x03) {
		haptic_writes++;
		last_haptic = 1;
		/* A fresh control command supersedes the stalled flash command. Merely
		 * polling its old result must remain busy until that happens. */
		pending_polls = 0;
	}
	if (simulate_flash && data[0] == RIFT_CMD_RADIO_CONTROL && data[3] == 0x03) last_haptic = 0;
	if (simulate_flash && data[0] == RIFT_CMD_RADIO_READ_DATA) {
		flash_offset = data[3] | data[4] << 8;
		flash_length = data[5] | data[6] << 8;
		if (flash_offset == 0 && pending_header) {
			pending_polls = pending_header;
			pending_header = 0;
		}
		if (flash_error && flash_offset != 0x1bf0) return -1;
	}
	return (int)length;
}
int hid_get_feature_report(hid_device *handle, unsigned char *data, size_t length)
{
	CHECK(handle != NULL && length == FEATURE_BUFFER_SIZE);
	fake_time += hid_delay_ns;
	if (data[0] == RIFT_CMD_RADIO_CONTROL) status_reads++;
	if (get_error && data[0] == RIFT_CMD_RADIO_READ_DATA) return -1;
	/* Each fixture controls the controller identity independently of its JSON. */
	memset(data + 1, 0, length - 1);
	if (idle_active) return idle_response(data, length);
	if (pulse_model) return pulse_response(data, length);
	/* A status read that fails does not consume the command's completion. */
	if (data[0] == RIFT_CMD_RADIO_CONTROL && fail_status_reads > 0) { fail_status_reads--; return 1; }
	if (independent_radio) return transaction_response(data);
	if (simulate_flash && data[0] == RIFT_CMD_RADIO_CONTROL && flash_offset == 0x1bf0 && hash_timeouts) {
		hash_timeouts--;
		data[3] = 0x08;
		return (int)length;
	}
	if (simulate_flash && data[0] == RIFT_CMD_RADIO_READ_DATA && short_data) return 1;
	if (simulate_flash && data[0] == RIFT_CMD_RADIO_CONTROL && short_response)
		return short_response - 1;
	if (simulate_flash && data[0] == RIFT_CMD_RADIO_CONTROL && pending_polls) {
		pending_polls--;
		data[3] = 0x80;
	}
	if (simulate_flash && data[0] == RIFT_CMD_RADIO_READ_DATA) {
		data_fetches++;
		if (last_haptic) return (int)length;
		if (flash_offset == 0x1bf0) {
			hash_reads++;
			memcpy(data + 7, flash_hash, sizeof flash_hash);
		} else {
			CHECK(radio_json != NULL);
			size_t size = strlen(radio_json);
			if (flash_offset == 0) {
				flash_headers++;
				data[7] = 1;
				data[9] = size & 0xff;
				data[10] = size >> 8;
				memcpy(data + 11, radio_json, size < 16 ? size : 16);
			} else {
				CHECK(flash_offset >= 20 && (size_t)(flash_offset - 4 + flash_length) <= size);
				memcpy(data + 7, radio_json + flash_offset - 4, flash_length);
			}
		}
	}
	return (int)length;
}
int ohmd_get_config(ohmd_context *ctx, const char *key, char **buf, unsigned long *length)
{
	CHECK(ctx != NULL && key != NULL && cached_json != NULL);
	cache_reads++;
	if (cache_error) { cache_error = 0; return ENOMEM; }
	if (simulate_flash && !independent_radio) {
		for (size_t i = 0; i < sizeof flash_hash; i++) {
			char hex[3];
			snprintf(hex, sizeof hex, "%02x", flash_hash[i]);
			CHECK(strncmp(key + 18 + 2 * i, hex, 2) == 0);
		}
	}
	*length = strlen(cached_json);
	*buf = cal_malloc(*length + 1);
	CHECK(*buf != NULL);
	memcpy(*buf, cached_json, *length + 1);
	if (fail_cached_copy) { fail_cached_copy = 0; fail_alloc = 1; }
	return 0;
}
int ohmd_set_config(ohmd_context *ctx, const char *key, char *buf, unsigned long length)
{
	CHECK(ctx != NULL && key != NULL && buf != NULL && length == strlen(buf));
	cache_writes++;
	return set_config_error;
}

/* Optimized unity builds may retain the driver's callback table with constant test
 * data. These callbacks are outside this fixture and must never execute. */
uint64_t ohmd_monotonic_conv(uint64_t ticks, uint64_t source, uint64_t destination)
{
	CHECK(source > 0);
	return (ticks / source) * destination + (ticks % source) * destination / source;
}
double ohmd_get_tick(void) { CHECK(update_fixture); return (double)fake_time / 1000000000; }
void rift_tracker_retry_video(rift_tracker_ctx *ctx, uint64_t now_ns)
{
	CHECK(update_fixture && ctx && now_ns == fake_time);
}
static int allow_exposure_callbacks, exposure_callbacks;
static uint32_t last_exposure_hmd_ts, last_exposure_ts;
static uint16_t last_exposure_cb_count;
static uint8_t last_exposure_phase;
static bool fake_images_unwanted;
void rift_tracker_on_new_exposure(rift_tracker_ctx *ctx, uint32_t hmd_ts,
    uint16_t exposure_count, uint32_t exposure_hmd_ts, uint8_t led_pattern_phase)
{
	(void)ctx;
	CHECK(allow_exposure_callbacks);
	exposure_callbacks++;
	last_exposure_hmd_ts = hmd_ts;
	last_exposure_cb_count = exposure_count;
	last_exposure_ts = exposure_hmd_ts;
	last_exposure_phase = led_pattern_phase;
}
bool rift_tracker_images_unwanted(rift_tracker_ctx *ctx)
{
	(void)ctx;
	return fake_images_unwanted;
}

static unsigned char fake_hmd_queue[32][64];
static int fake_hmd_queue_len, fake_hmd_queue_idx;
int hid_read(hid_device *handle, unsigned char *data, size_t length)
{
	CHECK(update_fixture && handle == (hid_device *)(uintptr_t)1 && data && length == FEATURE_BUFFER_SIZE);
	if (fake_hmd_queue_idx < fake_hmd_queue_len) {
		memcpy(data, fake_hmd_queue[fake_hmd_queue_idx++], 64);
		fake_time += 2000; /* 2 us per non-blocking HID drain */
		return 64;
	}
	return 0;
}
static void parser_failures_release_the_copy(void)
{
	const char *bad[] = {"{", "[x]", "\"unterminated", "/*", "{\"x\" /*", "{foo:1}"};
	for (size_t i = 0; i < sizeof bad / sizeof bad[0]; i++) {
		char text[64];
		strcpy(text, bad[i]);
		int before = syntax_logs, error;
		CHECK(nx_json_parse_silent(text, NULL, &error) == NULL && syntax_logs == before);
		strcpy(text, bad[i]);
		CHECK(nx_json_parse(text, NULL) == NULL && syntax_logs > before);
	}
	rift_touch_calibration calibration = {0};
	CHECK(rift_touch_parse_calibration("{", &calibration, NULL) < 0);
	CHECK(owned == 0);
	CHECK(rift_touch_parse_calibration("{\"TrackedObject\":{\"JsonVersion\":99}}", &calibration, NULL) < 0);
	CHECK(owned == 0);
	fail_alloc = 1;
	CHECK(rift_touch_parse_calibration((char *)valid_json, &calibration, NULL) < 0);
	CHECK(owned == 0 && fail_alloc == 0);
	CHECK(rift_touch_parse_calibration((char *)valid_json, &calibration, NULL) == 0);
	CHECK(owned == 0);
	rift_touch_clear_calibration(&calibration);
	CHECK(live_leds == 0);
}
static void rejected_cache_and_invalid_radio_release_buffers(void)
{
	const char *cases[] = {"{", "{\"TrackedObject\":{\"JsonVersion\":99}}"};
	for (size_t i = 0; i < sizeof cases / sizeof cases[0]; i++) {
		ohmd_context ctx = {0};
		rift_touch_calibration_state state = {0};
		rift_touch_calibration calibration = {0};
		rift_hmd_radio_state radio = {.ops = &rift_hmd_radio_headset_ops, .handle = (hid_device *)(uintptr_t)1};
		cached_json = cases[i];
		CHECK(rift_touch_get_calibration(&ctx, &radio, 1, &calibration, &state) < 0);
		CHECK(state.cache_rejected && owned == 0 && cache_writes == 0);
	}
}
static void radio_storage_is_borrowed_even_on_failure(void)
{
	ohmd_context ctx = {0};
	rift_touch_calibration_state state = {0};
	rift_touch_calibration calibration = {0};
	char json[sizeof valid_json];
	memcpy(json, "{", 2);
	rift_hmd_radio_state radio = {
		.ops = &rift_hmd_radio_headset_ops,
		.cur_read_cmd = RIFT_FW_READ_CMD_CALIBRATION,
		.device_in_progress = 1,
		.read_block = (uint8_t *)json,
		.read_data_size = 1,
		.read_data_offset = 5,
	};
	CHECK(rift_touch_get_calibration(&ctx, &radio, 1, &calibration, &state) < 0);
	CHECK(owned == 0 && strcmp(json, "{") == 0 && cache_writes == 0);
	memcpy(json, valid_json, sizeof json);
	radio.cur_read_cmd = RIFT_FW_READ_CMD_CALIBRATION;
	radio.device_in_progress = 1;
	radio.read_data_size = strlen(json);
	radio.read_data_offset = radio.read_data_size + 4;
	CHECK(rift_touch_get_calibration(&ctx, &radio, 1, &calibration, &state) == 0);
	CHECK(owned == 0 && strcmp(json, valid_json) == 0 && radio.device_in_progress == -1 && cache_writes == 1);
	rift_touch_clear_calibration(&calibration);
	CHECK(live_leds == 0);
}
static void cached_success_releases_both_buffers(void)
{
	ohmd_context ctx = {0};
	rift_touch_calibration_state state = {0};
	rift_touch_calibration calibration = {0};
	rift_hmd_radio_state radio = {.ops = &rift_hmd_radio_headset_ops, .handle = (hid_device *)(uintptr_t)1};
	cached_json = valid_json;
	CHECK(rift_touch_get_calibration(&ctx, &radio, 1, &calibration, &state) == 0);
	CHECK(owned == 0 && radio.device_in_progress == -1 && cache_writes == 0);
	rift_touch_clear_calibration(&calibration);
	CHECK(live_leds == 0);
}
static void late_failures_leave_the_previous_calibration_unchanged(void)
{
	const char *bad[] = {
		"{\"TrackedObject\":{\"JsonVersion\":2,\"ImuPosition\":[1,2,3]," INPUT_CALIBRATION "\"ModelPoints\":{\"Point0\":null}}}",
		"{\"TrackedObject\":{\"JsonVersion\":2,\"ImuPosition\":[1,2,3]," INPUT_CALIBRATION "\"ModelPoints\":{\"Point0\":0}}}",
	};
	char good[] = "{\"TrackedObject\":{\"JsonVersion\":2,\"ImuPosition\":[1,2,3]," INPUT_CALIBRATION "\"ModelPoints\":{\"Point0\":[1,2,3,0,1,0]}}}";
	rift_touch_calibration calibration = {0};
	calibration.imu_position.x = 17;
	calibration.joy_x_range_min = 999;
	rift_leds_init(&calibration.leds, 1);
	CHECK(calibration.leds.points != NULL && live_leds == 1);
	calibration.leds.points[0].id = 42;
	unsigned char before[sizeof calibration];
	memcpy(before, &calibration, sizeof before);
	for (size_t k = 0; k < sizeof bad / sizeof bad[0]; k++) {
		for (int n = 0; n < 32; n++)
			CHECK(rift_touch_parse_calibration((char *)bad[k], &calibration, NULL) < 0);
	}
	CHECK(owned == 0 && live_leds == 1);
	CHECK(memcmp(before, &calibration, sizeof before) == 0);
	CHECK(calibration.leds.points[0].id == 42);
	fail_led_alloc = 1;
	CHECK(rift_touch_parse_calibration(good, &calibration, NULL) < 0);
	CHECK(fail_led_alloc == 0 && owned == 0 && live_leds == 1);
	CHECK(memcmp(before, &calibration, sizeof before) == 0);
	CHECK(rift_touch_parse_calibration(good, &calibration, NULL) == 0);
	CHECK(owned == 0 && live_leds == 1);
	CHECK(calibration.imu_position.x == 1 && calibration.leds.num_points == 1);
	CHECK(calibration.leds.points[0].id == 0 && calibration.leds.points[0].pos.z == 3);
	rift_touch_clear_calibration(&calibration);
	CHECK(live_leds == 0);
}
/* The pose code's stack arrays hold MAX_OBJECT_LEDS points. */
static void test_led_count_limit(void)
{
	for (int count = 64; count <= 65; count++) {
		char json[8192];
		int n = snprintf(json, sizeof json, "{\"TrackedObject\":{\"JsonVersion\":2,\"ImuPosition\":[1,2,3],%s\"ModelPoints\":{", INPUT_CALIBRATION);
		for (int i = 0; i < count; i++)
			n += snprintf(json + n, sizeof json - n, "%s\"Point%d\":[0,0,0,0,1,0]", i ? "," : "", i);
		snprintf(json + n, sizeof json - n, "}}}");
		rift_touch_calibration calibration = {0};
		CHECK((rift_touch_parse_calibration(json, &calibration, NULL) == 0) == (count == 64));
		CHECK(calibration.leds.num_points == (count == 64 ? 64 : 0));
		rift_touch_clear_calibration(&calibration);
		CHECK(live_leds == 0);
	}
}
static void retry_fixture(rift_hmd_t *hmd, ohmd_context *ctx)
{
	memset(hmd, 0, sizeof *hmd);
	hmd->ctx = ctx;
	hmd->tracker_ctx = (rift_tracker_ctx *)(uintptr_t)1;
	hmd->radio.ops = &rift_hmd_radio_headset_ops;
	hmd->radio.handle = (hid_device *)(uintptr_t)1;
	hmd->touch_dev[0].base.id = 1;
	hmd->touch_dev[0].device_num = RIFT_TOUCH_CONTROLLER_RIGHT;
	hmd->touch_dev[1].base.id = 2;
	hmd->touch_dev[1].device_num = RIFT_TOUCH_CONTROLLER_LEFT;
	simulate_flash = 1;
	fake_time = hid_delay_ns = 0;
	flash_error = short_data = fail_cached_copy = fail_alloc = fail_led_alloc = 0;
	get_error = cache_error = update_fixture = data_fetches = haptic_writes = pending_header = last_haptic = 0;
	diagnostics[0] = 0;
	fail_node_after = -1;
	CHECK(live_nodes == 0);
	pulse_model = 0;
	idle_model = idle_count = idle_active = idle_fail_next = idle_applies = idle_queue_n = idle_queue_i = 0;
	idle_value = 60;
	independent_radio = transaction_count = 0;
	fail_status_reads = set_config_error = hash_timeouts = status_reads = 0;
	transaction_data = -1;
	memset(flash_hash, 0, sizeof flash_hash);
	cache_reads = cache_writes = hash_reads = flash_headers = hid_sends = pending_polls = short_response = 0;
	warning_logs = syntax_logs = tracker_creations = imu_updates = 0;
	cached_json = "{\"TrackedObject\":{\"JsonVersion\":2,\"ImuPosition\":[0,0,0],\"ModelPoints\":{\"Point0\":null}}}";
}
static void report_frame(rift_hmd_t *hmd, int hand, uint64_t time)
{
	if (fake_time < time) fake_time = time;
	pkt_rift_radio_message message = {0};
	message.touch.timestamp = (uint32_t)(time / 1000);
	handle_touch_controller_message(hmd, time, &hmd->touch_dev[hand], &message);
}
static void clear_retry_fixture(rift_hmd_t *hmd)
{
	free(hmd->radio.read_block);
	rift_touch_clear_calibration(&hmd->touch_dev[0].calibration);
	rift_touch_clear_calibration(&hmd->touch_dev[1].calibration);
	CHECK(owned == 0 && live_leds == 0 && live_nodes == 0);
	for (int hand = 0; hand < 2; hand++) {
		if (hmd->touch_dev[hand].have_calibration) {
			rift_touch_calibration_state *state = &hmd->touch_dev[hand].calibration_state;
			CHECK(state->retry_time == 0 && state->retry_delay == 0 && state->error == 0);
		}
	}
}
/* Another radio in place of the headset's: calibration reads, haptics and the
 * command bookkeeping reach only its ops, never the headset's HID interface. */
static int ops_flash_reads, ops_haptics, ops_drains, ops_abandons;
static int ops_haptic_device, ops_haptic_low_freq, ops_haptic_amplitude;
static int fake_read_flash(rift_hmd_radio_state *radio, uint8_t device_type,
		uint16_t offset, uint16_t length, uint8_t *data)
{
	CHECK(radio && device_type == RIFT_TOUCH_CONTROLLER_RIGHT && length <= 20);
	/* each read is polled once before it ends */
	if (ops_flash_reads++ % 2 == 0) return -EINPROGRESS;
	size_t size = strlen(valid_json);
	memset(data, 0, length);
	if (offset == 0x1bf0) {
		CHECK(length == 16);
		memcpy(data, flash_hash, 16);
	} else if (offset == 0) {
		CHECK(length == 20);
		data[0] = 1;
		data[2] = size & 0xff;
		data[3] = size >> 8;
		memcpy(data + 4, valid_json, 16);
	} else {
		CHECK(offset >= 20 && offset - 4 + length <= size);
		memcpy(data, valid_json + offset - 4, length);
	}
	return length + 7;
}
static int fake_send_haptics(rift_hmd_radio_state *radio, uint8_t device_type, bool low_freq, uint8_t amplitude)
{
	CHECK(radio);
	ops_haptic_device = device_type; ops_haptic_low_freq = low_freq; ops_haptic_amplitude = amplitude;
	return ops_haptics++ == 0 ? -EINPROGRESS : 0;
}
static int fake_drain_abandoned(ohmd_context *ctx, rift_hmd_radio_state *radio)
{
	CHECK(ctx && radio);
	ops_drains++;
	return 0;
}
static void fake_abandon_command(rift_hmd_radio_state *radio) { CHECK(radio); ops_abandons++; }
static const rift_hmd_radio_ops fake_radio_ops = {
	.read_flash = fake_read_flash,
	.send_haptics = fake_send_haptics,
	.drain_abandoned = fake_drain_abandoned,
	.abandon_command = fake_abandon_command,
};
static void another_radio_carries_calibration_and_haptics(void)
{
	ohmd_context ctx = {0}; rift_hmd_t hmd; retry_fixture(&hmd, &ctx);
	hmd.radio.ops = &fake_radio_ops;
	hmd.radio.handle = NULL; /* any HID access fails its fake's CHECK */
	memset(flash_hash, 0x5a, sizeof flash_hash);
	cached_json = "{"; /* rejected: the calibration comes from the radio */
	rift_touch_controller_t *right = &hmd.touch_dev[0];
	int ret;
	while ((ret = rift_touch_get_calibration(&ctx, &hmd.radio, right->device_num,
			&right->calibration, &right->calibration_state)) == -EINPROGRESS) {}
	CHECK(ret == 0 && right->calibration_state.have_hash && memcmp(right->calibration_state.hash, flash_hash, 16) == 0);
	CHECK(right->calibration.joy_x_range_max == 100 && right->calibration.trigger_max_range == 100);
	/* hash, header and the blocks after them, each polled once */
	CHECK(ops_flash_reads == 2 * (2 + (int)((strlen(valid_json) - 16 + 19) / 20)));
	CHECK(cache_writes == 1 && ops_drains > 0 && ops_abandons == 1); /* the end of the read */

	CHECK(rift_touch_send_haptics(&ctx, &hmd.radio, RIFT_TOUCH_CONTROLLER_LEFT, true, 99) == -EINPROGRESS);
	CHECK(rift_touch_send_haptics(&ctx, &hmd.radio, RIFT_TOUCH_CONTROLLER_LEFT, true, 99) == 0);
	CHECK(ops_haptics == 2 && ops_haptic_device == RIFT_TOUCH_CONTROLLER_LEFT && ops_haptic_low_freq && ops_haptic_amplitude == 99);
	CHECK(hid_sends == 0 && status_reads == 0 && data_fetches == 0);
	cached_json = NULL;
	clear_retry_fixture(&hmd);
}
/* A radio the caller serves (ohmd_cv1touch_set_radio): the driver lists its two controllers and no
 * headset, and the engine with no headset sends nothing itself. Reports, flash reads, haptics and
 * the sensors' address go through the caller's callbacks only. */
static int ext_passes, ext_flash_calls, ext_haptics, ext_cancels, ext_tracker_calls, ext_haptic_amplitude;
static uint8_t ext_address[5] = {0x11, 0x22, 0x33, 0x44, 0x55};
static bool ext_gone;
static int ext_read_report(void *user, unsigned char *buf, int size, int wait_ms)
{
	CHECK(user == &ext_passes && size == FEATURE_BUFFER_SIZE && wait_ms >= 0);
	if (ext_gone)
		return -1;
	/* one report from the right controller in each update, then none */
	if (wait_ms == 0)
		return 0;
	ext_passes++;
	memset(buf, 0, size);
	buf[0] = RIFT_RADIO_REPORT_ID;
	buf[3] = 0x1c;
	buf[5] = RIFT_TOUCH_CONTROLLER_RIGHT;
	buf[6] = (uint8_t)ext_passes; /* the controller's clock */
	buf[7] = 0x10;
	return 64;
}
static int ext_read_flash(void *user, uint8_t device_type, uint16_t offset, uint16_t length, uint8_t *data)
{
	CHECK(user == &ext_passes && device_type == RIFT_TOUCH_CONTROLLER_RIGHT && length <= 20);
	/* each read is polled once before it ends */
	if (ext_flash_calls++ % 2 == 0) return 1;
	size_t size = strlen(valid_json);
	memset(data, 0, length);
	if (offset == 0x1bf0) {
		memcpy(data, flash_hash, 16);
	} else if (offset == 0) {
		data[0] = 1;
		data[2] = size & 0xff;
		data[3] = size >> 8;
		memcpy(data + 4, valid_json, 16);
	} else {
		memcpy(data, valid_json + offset - 4, length);
	}
	return 0;
}
static int ext_send_haptics(void *user, uint8_t device_type, bool low_freq, uint8_t amplitude)
{
	CHECK(user == &ext_passes && device_type == RIFT_TOUCH_CONTROLLER_LEFT && !low_freq);
	ext_haptics++;
	ext_haptic_amplitude = amplitude;
	return 0;
}
static void ext_cancel(void *user) { CHECK(user == &ext_passes); ext_cancels++; }
rift_tracker_ctx *rift_tracker_new(ohmd_context *ctx, const uint8_t address[5])
{
	CHECK(ctx && memcmp(address, ext_address, 5) == 0);
	ext_tracker_calls++;
	return (rift_tracker_ctx *)(uintptr_t)1;
}
void rift_tracker_free(rift_tracker_ctx *ctx) { CHECK(ctx == (rift_tracker_ctx *)(uintptr_t)1); }
static int ext_exposure_asks;
static const ohmd_cv1touch_radio *ext_exposure_radio;
void rift_tracker_take_radio_exposure(rift_tracker_ctx *ctx, const ohmd_cv1touch_radio *radio)
{
	CHECK(ctx == (rift_tracker_ctx *)(uintptr_t)1);
	ext_exposure_radio = radio;
	ext_exposure_asks++;
}
void ohmd_set_default_device_properties(ohmd_device_properties *props) { memset(props, 0, sizeof *props); }
void *ohmd_allocfn(ohmd_context *ctx, const char *e_msg, size_t size) { (void)ctx; (void)e_msg; return calloc(1, size); }
static void a_radio_the_caller_serves_replaces_the_headset(void)
{
	ohmd_context ctx = {0}; rift_hmd_t fixture; retry_fixture(&fixture, &ctx);
	ctx.cv1touch_radio = (ohmd_cv1touch_radio){
		.user = &ext_passes, .read_report = ext_read_report, .read_flash = ext_read_flash,
		.send_haptics = ext_send_haptics, .cancel = ext_cancel,
	};
	memcpy(ctx.cv1touch_radio.address, ext_address, 5);
	ctx.cv1touch_config.radio_wait_ms = 1;
	ohmd_driver driver = {.ctx = &ctx};
	static ohmd_device_list list;
	get_device_list(&driver, &list);
	CHECK(list.num_devices == 2);
	CHECK(list.devices[0].id == 1 && (list.devices[0].device_flags & OHMD_DEVICE_FLAGS_RIGHT_CONTROLLER));
	CHECK(list.devices[1].id == 2 && (list.devices[1].device_flags & OHMD_DEVICE_FLAGS_LEFT_CONTROLLER));
	rift_hmd_t *hmd = open_radio(&driver);
	CHECK(hmd && hmd->handle == NULL && hmd->radio_handle == NULL && ext_tracker_calls == 1);
	memset(flash_hash, 0x5a, sizeof flash_hash);
	cached_json = "{"; /* rejected: the calibration comes from the radio */
	update_fixture = 1;
	for (int i = 0; i < 100 && !hmd->touch_dev[0].have_calibration; i++) {
		fake_time += 1000000;
		update_hmd(hmd);
	}
	CHECK(hmd->touch_dev[0].have_calibration && hmd->touch_dev[0].calibration.joy_x_range_max == 100);
	CHECK(ext_flash_calls == 2 * (2 + (int)((strlen(valid_json) - 16 + 19) / 20)) && cache_writes == 1);
	CHECK(ext_cancels == 1); /* the end of the read */
	hmd->touch_dev[1].haptic_state = (rift_haptic_state){.haptics_on = true, .amplitude = 77,
		.duration = 1.0f, .dirty = true, .end_time = (uint64_t)(-1)};
	update_hmd(hmd);
	CHECK(ext_haptics == 1 && ext_haptic_amplitude == 77);
	/* each pass asks the caller's radio for the exposure its reports announced */
	CHECK(ext_exposure_asks == ext_passes && ext_exposure_radio == &ctx.cv1touch_radio);
	/* a radio that is gone fails every read until the engine closes: said once */
	ext_gone = true;
	diagnostics[0] = 0;
	for (int i = 0; i < 5; i++)
		update_hmd(hmd);
	const char *said = strstr(diagnostics, "error reading from controllers");
	CHECK(said && !strstr(said + 1, "error reading from controllers") && hmd->io_errors >= 5);
	/* nothing reached a HID handle: no keepalive, feature report or read */
	CHECK(hid_sends == 0 && status_reads == 0 && data_fetches == 0);
	cached_json = NULL;
	free(hmd->radio.read_block); /* as clear_retry_fixture: its realloc is not counted */
	rift_touch_clear_calibration(&hmd->touch_dev[0].calibration);
	free(hmd);
	CHECK(owned == 0 && live_leds == 0 && live_nodes == 0);
}
static void flash_allocation_failure_keeps_the_previous_buffer(void)
{
	ohmd_context ctx = {0};
	rift_hmd_t hmd;
	retry_fixture(&hmd, &ctx);
	radio_json = valid_json;
	unsigned char *old = malloc(8);
	CHECK(old != NULL);
	hmd.radio.read_block = old;
	hmd.radio.read_block_alloc = 8;
	fail_radio_alloc = 1;
	rift_touch_calibration_state state = {0};
	CHECK(rift_touch_get_calibration(&ctx, &hmd.radio, RIFT_TOUCH_CONTROLLER_RIGHT,
		&hmd.touch_dev[0].calibration, &state) == -ENOMEM);
	CHECK(fail_radio_alloc == 0 && hmd.radio.read_block == old && hmd.radio.read_block_alloc == 8);
	CHECK(owned == 0 && live_leds == 0 && hmd.radio.cur_read_cmd == RIFT_RADIO_CMD_NONE);
	clear_retry_fixture(&hmd);
}
static void transport_failures_report_each_change_once(void)
{
	ohmd_context ctx = {0};
	rift_hmd_t hmd;
	retry_fixture(&hmd, &ctx);
	radio_json = cached_json;
	short_response = 1;
	for (uint64_t frame = 0; frame <= 15500; frame++)
		report_frame(&hmd, 0, 1000000000 + frame * 2000000);
	/* The short status never confirms completion: only the original command
	 * was sent. Further attempts drain it instead of piling up replacements.
	 * The first hash failure stays quiet. The failed drain is reported on
	 * the second failure, then once more when it has stayed stuck for 10 s. */
	CHECK(hid_sends == 2 && warning_logs == 2 && cache_reads == 0);
	short_response = 0;
	/* A different error is a new state. Repeated malformed data stays quiet. */
	for (uint64_t frame = 15501; frame < 100000; frame++)
		report_frame(&hmd, 0, 1000000000 + frame * 2000000);
	/* One abandoned hash payload was discarded, then three fresh hashes read. */
	CHECK(hash_reads == 4 && flash_headers == 3 && cache_reads == 1 && warning_logs == 4);
	clear_retry_fixture(&hmd);
}
static void corrupt_cache_falls_back_to_the_radio(void)
{
	ohmd_context ctx = {0};
	rift_hmd_t hmd;
	retry_fixture(&hmd, &ctx);
	radio_json = valid_json;
	report_frame(&hmd, 0, 1000000000);
	CHECK(hmd.touch_dev[0].have_calibration && tracker_creations == 1 && imu_updates == 1);
	CHECK(cache_reads == 1 && hash_reads == 1 && flash_headers == 1 && cache_writes == 1);
	clear_retry_fixture(&hmd);
}
static void terminal_failures_back_off_and_recover(void)
{
	const char *bad[] = { "{", "{                  ",
		"{\"TrackedObject\":{\"JsonVersion\":2,\"ImuPosition\":[0,0,0],\"ModelPoints\":{\"Point0\":0}}}" };
	for (size_t i = 0; i < sizeof bad / sizeof bad[0]; i++) {
		ohmd_context ctx = {0};
		rift_hmd_t hmd;
		retry_fixture(&hmd, &ctx);
		radio_json = bad[i];
		for (uint64_t frame = 0; frame < 100000; frame++)
			report_frame(&hmd, 0, 1000000000 + frame * 2000000);
		CHECK(!hmd.touch_dev[0].have_calibration && tracker_creations == 0);
		CHECK(hash_reads == 9 && flash_headers == 9 && cache_reads == 1 && cache_writes == 0);
		CHECK(hid_sends < 200 && warning_logs == 2 && syntax_logs == 0);
		CHECK(hmd.radio.cur_read_cmd == RIFT_RADIO_CMD_NONE && !hmd.radio.command_result_pending);
		radio_json = valid_json;
		/* Keep reports flowing: a valid firmware block loads at the next capped retry. */
		for (uint64_t frame = 100000; frame <= 121500; frame++) {
			report_frame(&hmd, 0, 1000000000 + frame * 2000000);
			CHECK(hmd.touch_dev[0].have_calibration == (frame == 121500));
		}
		CHECK(hash_reads == 10 && flash_headers == 10 && cache_reads == 1 && cache_writes == 1);
		CHECK(warning_logs == 2 && syntax_logs == 0 && tracker_creations == 1 && imu_updates == 1);
		clear_retry_fixture(&hmd);
	}
}
static void the_other_hand_can_load_while_a_failed_hand_waits(void)
{
	ohmd_context ctx = {0};
	rift_hmd_t hmd;
	retry_fixture(&hmd, &ctx);
	radio_json = cached_json;
	for (uint64_t frame = 0; frame <= 15500; frame++)
		report_frame(&hmd, 0, 1000000000 + frame * 2000000);
	CHECK(hash_reads == 6 && flash_headers == 6 && cache_reads == 1);
	/* The other hand can load while this one's next retry is still at 64 s. */
	radio_json = valid_json;
	report_frame(&hmd, 1, 32002000000);
	CHECK(hmd.touch_dev[1].have_calibration && !hmd.touch_dev[0].have_calibration);
	/* An unconfirmed return keeps this hand's failure history and deadline. */
	report_frame(&hmd, 0, 33100000000);
	CHECK(!hmd.touch_dev[0].have_calibration && hash_reads == 7);
	report_frame(&hmd, 0, 64000000000);
	CHECK(hmd.touch_dev[0].have_calibration && tracker_creations == 2 && imu_updates == 2);
	CHECK(hash_reads == 8 && flash_headers == 8 && cache_reads == 2);
	clear_retry_fixture(&hmd);
}
static void pending_and_busy_commands_continue_on_the_next_report(void)
{
	ohmd_context ctx = {0};
	rift_hmd_t hmd;
	retry_fixture(&hmd, &ctx);
	radio_json = valid_json;
	hmd.radio.cur_read_cmd = RIFT_RADIO_WRITE_CMD_HAPTICS;
	hmd.radio.device_in_progress = RIFT_TOUCH_CONTROLLER_LEFT;
	report_frame(&hmd, 0, 1000000000);
	CHECK(hid_sends == 0 && warning_logs == 0);
	/* A return after silence must not cancel this hand's pending haptics either. */
	hmd.radio.device_in_progress = RIFT_TOUCH_CONTROLLER_RIGHT;
	hmd.radio.command_result_pending = true;
	report_frame(&hmd, 0, 2100000000);
	CHECK(hid_sends == 0 && warning_logs == 0 && hmd.radio.command_result_pending);
	CHECK(hmd.radio.cur_read_cmd == RIFT_RADIO_WRITE_CMD_HAPTICS);
	hmd.radio.cur_read_cmd = RIFT_RADIO_CMD_NONE;
	hmd.radio.command_result_pending = false;
	pending_polls = 2;
	report_frame(&hmd, 0, 2102000000);
	CHECK(hid_sends == 2 && cache_reads == 0 && !hmd.touch_dev[0].have_calibration);
	report_frame(&hmd, 0, 2104000000);
	CHECK(hid_sends == 2 && cache_reads == 0 && !hmd.touch_dev[0].have_calibration);
	report_frame(&hmd, 0, 2106000000);
	CHECK(hmd.touch_dev[0].have_calibration && cache_reads == 1 && hash_reads == 1 && flash_headers == 1);
	clear_retry_fixture(&hmd);
}
static void slow_failures_wait_from_completion(void)
{
	ohmd_context ctx = {0};
	rift_hmd_t hmd;
	retry_fixture(&hmd, &ctx);
	radio_json = cached_json;
	hid_delay_ns = 300000000;
	uint64_t next = 1000000000, received = 1000000000;
	unsigned int delay = 1;
	for (int attempt = 1; attempt <= 9; attempt++) {
		fake_time = next;
		report_frame(&hmd, 0, received);
		received += 2000000;
		CHECK(hash_reads == attempt && flash_headers == attempt);
		uint64_t completed = fake_time;
		CHECK(completed > next + 1000000000);
		int sends = hid_sends;
		/* Queued timestamps remain old while the fresh monotonic clock advances. */
		report_frame(&hmd, 0, received);
		received += 2000000;
		CHECK(hid_sends == sends);
		next = completed + (uint64_t)delay * 1000000000;
		fake_time = next - 1;
		report_frame(&hmd, 0, received);
		received += 2000000;
		CHECK(hid_sends == sends);
		delay = delay < 30 ? delay * 2 : 60;
	}
	CHECK(cache_reads == 1 && warning_logs == 2 && !hmd.touch_dev[0].have_calibration);
	clear_retry_fixture(&hmd);
}
static void naps_do_not_reset_failure_history(void)
{
	ohmd_context ctx = {0};
	rift_hmd_t hmd;
	retry_fixture(&hmd, &ctx);
	radio_json = cached_json;
	for (uint64_t wake = 1000000000; wake <= 301000000000; wake += 3000000000) {
		if (wake > 1000000000) {
			pkt_rift_radio_message beacon = {0};
			fake_time = wake - 2000000000;
			handle_touch_controller_message(&hmd, fake_time, &hmd.touch_dev[0], &beacon);
			fake_time = wake - 1000000000;
			handle_touch_controller_message(&hmd, fake_time, &hmd.touch_dev[0], &beacon);
		}
		report_frame(&hmd, 0, wake);
	}
	CHECK(hash_reads == 10 && flash_headers == 10 && cache_reads == 1);
	CHECK(warning_logs == 2 && !hmd.touch_dev[0].have_calibration);
	clear_retry_fixture(&hmd);
}
static void another_hash_can_use_its_valid_cache(void)
{
	ohmd_context ctx = {0};
	rift_hmd_t hmd;
	retry_fixture(&hmd, &ctx);
	flash_hash[0] = 0x11;
	radio_json = cached_json;
	report_frame(&hmd, 0, 1000000000);
	CHECK(!hmd.touch_dev[0].have_calibration && cache_reads == 1 && flash_headers == 1);
	flash_hash[0] = 0x22;
	cached_json = valid_json;
	flash_error = 1;
	/* Exactly one second later: no silence-based reset can help this case. */
	report_frame(&hmd, 0, 2000000000);
	CHECK(hmd.touch_dev[0].have_calibration && cache_reads == 2 && flash_headers == 1);
	CHECK(hash_reads == 2 && warning_logs == 1 && tracker_creations == 1);
	clear_retry_fixture(&hmd);
}
static void a_new_hash_is_observed_at_the_capped_retry(void)
{
	for (int valid = 0; valid <= 1; valid++) {
		ohmd_context ctx = {0};
		rift_hmd_t hmd;
		retry_fixture(&hmd, &ctx);
		flash_hash[0] = 0x31;
		radio_json = cached_json;
		for (uint64_t frame = 0; frame <= 31500; frame++)
			report_frame(&hmd, 0, 1000000000 + frame * 2000000);
		CHECK(hash_reads == 7 && cache_reads == 1 && flash_headers == 7);
		flash_hash[0] = 0x42;
		if (valid) { cached_json = valid_json; flash_error = 1; }
		/* Replacement is discovered at the next scheduled read, 60 s later. */
		for (uint64_t frame = 31501; frame < 61500; frame++) {
			report_frame(&hmd, 0, 1000000000 + frame * 2000000);
			CHECK(hash_reads == 7 && !hmd.touch_dev[0].have_calibration);
		}
		report_frame(&hmd, 0, 124000000000);
		CHECK(hash_reads == 8 && cache_reads == 2);
		CHECK(hmd.touch_dev[0].have_calibration == (bool)valid);
		if (valid) {
			CHECK(flash_headers == 7 && warning_logs == 2 && tracker_creations == 1);
		} else {
			CHECK(warning_logs == 3); /* only the new rejected cache: its first terminal failure stays quiet */
			report_frame(&hmd, 0, 124999999999);
			CHECK(hash_reads == 8);
			report_frame(&hmd, 0, 125000000000);
			CHECK(hash_reads == 9 && cache_reads == 2 && warning_logs == 4);
		}
		clear_retry_fixture(&hmd);
	}
}
static void a_truncated_hash_reply_does_not_confirm_an_identity_change(void)
{
	ohmd_context ctx = {0};
	rift_hmd_t hmd;
	retry_fixture(&hmd, &ctx);
	flash_hash[0] = 0x51;
	radio_json = cached_json;
	report_frame(&hmd, 0, 1000000000);
	short_data = 1;
	report_frame(&hmd, 0, 2000000000);
	CHECK(cache_reads == 1 && hash_reads == 1 && flash_headers == 1 && warning_logs == 2);
	short_data = 0;
	report_frame(&hmd, 0, 3999999999);
	CHECK(hash_reads == 1);
	report_frame(&hmd, 0, 4000000000);
	CHECK(cache_reads == 1 && hash_reads == 2 && flash_headers == 2 && warning_logs == 3);
	clear_retry_fixture(&hmd);
}
static void a_cache_allocation_failure_is_not_quarantined(void)
{
	for (int leds = 0; leds <= 1; leds++) {
		ohmd_context ctx = {0};
		rift_hmd_t hmd;
		retry_fixture(&hmd, &ctx);
		radio_json = cached_json;
		cached_json = valid_json;
		if (leds) fail_led_alloc = 1; else fail_cached_copy = 1;
		report_frame(&hmd, 0, 1000000000);
		CHECK(!hmd.touch_dev[0].have_calibration && owned == 0 && live_leds == 0);
		CHECK(hash_reads == 1 && cache_reads == 1 && flash_headers == 0 && warning_logs == 0);
		report_frame(&hmd, 0, 1999999999);
		CHECK(hash_reads == 1);
		report_frame(&hmd, 0, 2000000000);
		CHECK(hmd.touch_dev[0].have_calibration && cache_reads == 2 && hash_reads == 2);
		CHECK(flash_headers == 0 && warning_logs == 0 && tracker_creations == 1);
		clear_retry_fixture(&hmd);
	}
}
/* Exercise the engine's actual no-report update path, including haptics. */
static void engine_frame(rift_hmd_t *hmd, uint64_t time)
{
	fake_time = time;
	update_fixture = 1;
	hmd->handle = (hid_device *)(uintptr_t)1;
	hmd->sensor_config.keep_alive_interval = 60000;
	update_hmd(hmd);
}
static void pulse_fixture(rift_hmd_t *hmd, ohmd_context *ctx)
{
	retry_fixture(hmd, ctx);
	hmd->radio.device_in_progress = -1;
	for (int hand = 0; hand < 2; hand++) {
		hmd->touch_dev[hand].base.hmd = hmd;
		hmd->touch_dev[hand].have_calibration = true;
	}
	pulse_model = 1;
	pulse_count = 0;
	pulse_active = -1;
	memset(pulses, 0, sizeof pulses);
}
static void pulse_request(rift_hmd_t *hmd, int hand, float duration, float frequency, float amplitude)
{
	CHECK(set_touch_haptics((ohmd_device *)&hmd->touch_dev[hand], amplitude > 0,
	                       duration, frequency, amplitude) == 0);
}
static void pulse_frame(rift_hmd_t *hmd, unsigned ms)
{
	engine_frame(hmd, (uint64_t)ms * 1000000);
}

/* Real setter -> update_hmd -> radio, not a copy of the haptics state machine.
 * These synthetic delays test software timer ownership, not physical vibration. */
static void a_replacement_waits_for_its_own_confirmation(int hand, unsigned latency, int variant)
{
	ohmd_context ctx = {0}; rift_hmd_t hmd;
	pulse_fixture(&hmd, &ctx);
	rift_haptic_state *hs = &hmd.touch_dev[hand].haptic_state;
	pulses[0].delay = 4000000;
	pulses[1].delay = latency * 1000000;
	pulse_request(&hmd, hand, .1f, 160, .2f); pulse_frame(&hmd, 1000);
	pulse_request(&hmd, hand, .01f, 320, variant == 1 ? .2f : .8f);
	pulse_frame(&hmd, 1002);
	CHECK(pulse_count == 1 && hs->end_time == UINT64_MAX);
	if (variant == 2) pulse_request(&hmd, hand, .01f, 320, .6f);
	pulse_frame(&hmd, 1004);
	CHECK(pulse_count == 2 && pulses[0].ack == 1004000000);
	CHECK(pulses[1].amplitude == (variant == 2 ? 153 : variant == 1 ? 51 : 204));
	CHECK(!pulses[1].low_freq && pulses[1].hand == hmd.touch_dev[hand].device_num);
	for (unsigned t = 1004; t <= 1040; t += 2) {
		pulse_frame(&hmd, t);
		if (!pulses[1].ack) {
			CHECK(hs->haptics_on && hs->in_progress && hs->end_time == UINT64_MAX);
			CHECK(pulse_count == 2);
		} else {
			CHECK(hs->end_time == pulses[1].ack + 10000000);
			if ((uint64_t)t * 1000000 <= hs->end_time) CHECK(pulse_count == 2);
		}
	}
	CHECK(pulse_count == 3 && pulses[2].amplitude == 0);
	CHECK(pulses[2].sent > pulses[1].ack + 10000000);
	clear_retry_fixture(&hmd);
}
static void haptic_confirmation_controls(int hand)
{
	ohmd_context ctx = {0}; rift_hmd_t hmd;
	/* No replacement; matching renewal pending and confirmed; A-B-A coalescing. */
	for (int mode = 0; mode < 4; mode++) {
		pulse_fixture(&hmd, &ctx);
		pulses[0].delay = 20000000;
		pulse_request(&hmd, hand, .01f, 160, .2f); pulse_frame(&hmd, 1000);
		if (mode == 1) pulse_request(&hmd, hand, .02f, 160, .2f);
		if (mode == 3) {
			pulse_request(&hmd, hand, .01f, 320, .8f); pulse_frame(&hmd, 1002);
			pulse_request(&hmd, hand, .02f, 160, .2f);
		}
		for (unsigned t = 1004; t <= 1020; t += 2) pulse_frame(&hmd, t);
		uint64_t end = mode == 1 || mode == 3 ? 1040000000 : 1030000000;
		CHECK(pulse_count == 1 && hmd.touch_dev[hand].haptic_state.end_time == end);
		if (mode == 2) {
			pulse_request(&hmd, hand, .02f, 160, .2f); pulse_frame(&hmd, 1022);
			end = 1042000000;
			CHECK(pulse_count == 1 && hmd.touch_dev[hand].haptic_state.end_time == end);
		}
		pulse_frame(&hmd, end / 1000000); CHECK(pulse_count == 1);
		pulse_frame(&hmd, end / 1000000 + 2);
		CHECK(pulse_count == 2 && pulses[1].amplitude == 0);
		clear_retry_fixture(&hmd);
	}
	/* Stop during on, then a new on during off: neither old ack starts that on. */
	pulse_fixture(&hmd, &ctx);
	pulses[0].delay = pulses[1].delay = pulses[2].delay = 4000000;
	pulse_request(&hmd, hand, .1f, 160, .2f); pulse_frame(&hmd, 1000);
	pulse_request(&hmd, hand, 0, 0, 0); pulse_frame(&hmd, 1002); pulse_frame(&hmd, 1004);
	CHECK(pulse_count == 2 && pulses[1].amplitude == 0);
	CHECK(!hmd.touch_dev[hand].haptic_state.haptics_on);
	pulse_request(&hmd, hand, .01f, 320, .8f); pulse_frame(&hmd, 1006); pulse_frame(&hmd, 1008);
	CHECK(pulse_count == 3 && hmd.touch_dev[hand].haptic_state.end_time == UINT64_MAX);
	pulse_frame(&hmd, 1012);
	CHECK(hmd.touch_dev[hand].haptic_state.end_time == 1022000000);
	clear_retry_fixture(&hmd);
	/* Another replacement while the replacement itself is pending. */
	pulse_fixture(&hmd, &ctx);
	pulses[0].delay = 4000000; pulses[1].delay = 12000000; pulses[2].delay = 20000000;
	pulse_request(&hmd, hand, .1f, 160, .2f); pulse_frame(&hmd, 1000);
	pulse_request(&hmd, hand, .01f, 320, .8f); pulse_frame(&hmd, 1004);
	pulse_request(&hmd, hand, .01f, 160, .6f); pulse_frame(&hmd, 1006); pulse_frame(&hmd, 1016);
	CHECK(pulse_count == 3 && hmd.touch_dev[hand].haptic_state.end_time == UINT64_MAX);
	pulse_frame(&hmd, 1028); CHECK(hmd.touch_dev[hand].haptic_state.haptics_on);
	pulse_frame(&hmd, 1036); CHECK(hmd.touch_dev[hand].haptic_state.end_time == 1046000000);
	pulse_frame(&hmd, 1048); CHECK(pulse_count == 4 && pulses[3].amplitude == 0);
	clear_retry_fixture(&hmd);
	/* Old or replacement timeout, or old unread status: no premature success;
	 * preserve retry delay and drain before the replacement/retry is sent. */
	for (int mode = 0; mode < 3; mode++) {
		pulse_fixture(&hmd, &ctx);
		pulses[0].delay = pulses[1].delay = pulses[2].delay = 4000000;
		pulses[mode == 2 ? 1 : 0].error = mode == 1 ? -EIO : -ETIMEDOUT;
		pulse_request(&hmd, hand, .1f, 160, .2f); pulse_frame(&hmd, 1000);
		pulse_request(&hmd, hand, .01f, 320, .8f); pulse_frame(&hmd, 1004);
		if (mode == 2) pulse_frame(&hmd, 1008);
		CHECK(hmd.touch_dev[hand].haptic_state.end_time == UINT64_MAX);
		unsigned retry = mode == 2 ? 1018 : 1014;
		pulse_frame(&hmd, retry - 2); CHECK(pulse_count == (mode == 2 ? 2 : 1));
		pulse_frame(&hmd, retry);
		CHECK(pulse_count == (mode == 2 ? 3 : 2) && !hmd.radio.discard_reply);
		pulse_frame(&hmd, retry + 4);
		CHECK(hmd.touch_dev[hand].haptic_state.end_time == (uint64_t)(retry + 14) * 1000000);
		clear_retry_fixture(&hmd);
	}
}
static void haptics_confirm_only_the_wanted_state(void)
{
	for (int hand = 0; hand < 2; hand++) {
		for (unsigned latency = 0; latency <= 20; latency += 2)
			a_replacement_waits_for_its_own_confirmation(hand, latency, 0);
		a_replacement_waits_for_its_own_confirmation(hand, 12, 1);
		a_replacement_waits_for_its_own_confirmation(hand, 12, 2);
		haptic_confirmation_controls(hand);
	}
	/* Keep the existing on/off failure caps and 10 ms retry spacing. */
	for (int off = 0; off < 2; off++) {
		ohmd_context ctx = {0}; rift_hmd_t hmd;
		pulse_fixture(&hmd, &ctx);
		rift_haptic_state *hs = &hmd.touch_dev[0].haptic_state;
		pulse_request(&hmd, 0, .1f, 160, .2f);
		if (off) {
			pulse_frame(&hmd, 1000);
			pulse_request(&hmd, 0, 0, 0, 0);
		}
		int first = pulse_count, cap = off ? 50 : 20;
		for (int i = first; i < first + cap; i++) pulses[i].error = -ETIMEDOUT;
		for (int i = 0; i < cap; i++) {
			pulse_frame(&hmd, 1002 + i * 10);
			CHECK(pulse_count == first + i + 1 && hs->failures == (off && i == cap - 1 ? 0 : i + 1));
			if (i + 1 < cap) {
				pulse_frame(&hmd, 1010 + i * 10);
				CHECK(pulse_count == first + i + 1);
			}
		}
		CHECK(!hs->haptics_on);
		pulse_frame(&hmd, 2000);
		CHECK(pulse_count == first + cap && hs->sent_amplitude == 0);
		clear_retry_fixture(&hmd);
	}
	/* Both hands share the same radio, but not the same confirmation timer. */
	ohmd_context ctx = {0}; rift_hmd_t hmd;
	pulse_fixture(&hmd, &ctx);
	pulses[0].delay = 4000000; pulses[1].delay = 20000000;
	pulse_request(&hmd, 0, .1f, 160, .2f); pulse_request(&hmd, 1, .01f, 320, .8f);
	pulse_frame(&hmd, 1000); pulse_frame(&hmd, 1002); CHECK(pulse_count == 1);
	pulse_frame(&hmd, 1004); CHECK(pulse_count == 2 && pulses[0].hand != pulses[1].hand);
	CHECK(hmd.touch_dev[1].haptic_state.end_time == UINT64_MAX);
	pulse_frame(&hmd, 1024); CHECK(hmd.touch_dev[1].haptic_state.end_time == 1034000000);
	clear_retry_fixture(&hmd);
	pulse_model = 0;
}

static void pending_reads_finish_or_expire_without_reports(int expire)
{
	ohmd_context ctx = {0};
	rift_hmd_t hmd;
	retry_fixture(&hmd, &ctx);
	radio_json = valid_json;
	/* A bad cache starts a flash read; only its header remains pending. */
	pending_header = expire ? 1000000 : 2;
	report_frame(&hmd, 0, 1000000000);
	CHECK(hmd.radio.command_result_pending && !hmd.touch_dev[0].have_calibration);
	CHECK(cache_reads == 1 && hmd.touch_dev[0].calibration_state.cache_rejected);
	for (int hand = 0; hand < 2; hand++) {
		hmd.touch_dev[hand].haptic_state.haptics_on = true;
		hmd.touch_dev[hand].haptic_state.amplitude = 17 + hand;
		hmd.touch_dev[hand].haptic_state.end_time = UINT64_MAX;
		hmd.touch_dev[hand].haptic_state.duration = 0.1f;
	}
	/* No right-hand reports follow. The original command remains independently busy. */
	uint64_t deadline = expire ? 6000000000 : 2000000000;
	for (uint64_t time = 1002000000; time < deadline; time += 2000000)
		engine_frame(&hmd, time);
	if (expire) {
		CHECK(!hmd.touch_dev[0].have_calibration && haptic_writes == 0 && pending_polls > 0);
		engine_frame(&hmd, deadline);
		CHECK(haptic_writes == 0 && hmd.touch_dev[0].calibration_state.error == -ETIMEDOUT);
		CHECK(hmd.touch_dev[0].calibration_state.retry_time == 7000000000);
		int sent = hid_sends;
		for (uint64_t time = deadline + 2000000; time < deadline + 100000000; time += 2000000)
			engine_frame(&hmd, time);
		CHECK(hid_sends == sent && haptic_writes == 0); /* no unsafe replacement */
		pending_polls = 0; /* The original radio command finally completes. */
		engine_frame(&hmd, deadline + 100000000);
		CHECK(haptic_writes == 2);
	} else {
		CHECK(hmd.touch_dev[0].have_calibration && tracker_creations == 1);
	}
	cached_json = valid_json;
	report_frame(&hmd, 1, deadline + 102000000);
	CHECK(hmd.touch_dev[1].have_calibration);
	engine_frame(&hmd, deadline + 300000000);
	CHECK(haptic_writes == 4); /* one on and one off per hand; no duplicate sends */
	CHECK(hmd.radio.cur_read_cmd == RIFT_RADIO_CMD_NONE && !hmd.radio.command_result_pending);
	clear_retry_fixture(&hmd);
}
static void short_status_does_not_fetch_stale_data_or_confirm_haptics(void)
{
	for (int size = 1; size <= 3; size++) {
		ohmd_context ctx = {0};
		rift_hmd_t hmd;
		retry_fixture(&hmd, &ctx);
		radio_json = cached_json;
		flash_hash[0] = 0x51;
		report_frame(&hmd, 0, 1000000000);
		CHECK(hmd.touch_dev[0].calibration_state.hash[0] == 0x51);
		flash_hash[0] = 0x72;
		cached_json = valid_json;
		short_response = size + 1;
		int fetched = data_fetches;
		report_frame(&hmd, 0, 2000000000);
		CHECK(data_fetches == fetched && !hmd.touch_dev[0].have_calibration);
		CHECK(hmd.touch_dev[0].calibration_state.hash[0] == 0x51);
		CHECK(hmd.touch_dev[0].calibration_state.retry_delay == 2);
		CHECK(rift_touch_send_haptics(&ctx, &hmd.radio, RIFT_TOUCH_CONTROLLER_LEFT, false, 12) == -EIO);
		CHECK(data_fetches == fetched);
		clear_retry_fixture(&hmd);
	}
}
static void stale_numeric_errno_does_not_poison_valid_calibration(void)
{
	rift_touch_calibration calibration = {0};
	errno = ERANGE;
	CHECK(rift_touch_parse_calibration((char *)valid_json, &calibration, NULL) == 0);
	rift_touch_clear_calibration(&calibration);
	char number[] = "0.5";
	errno = ERANGE;
	int error;
	const nx_json *value = nx_json_parse_silent(number, NULL, &error);
	CHECK(value && value->type == NX_JSON_DOUBLE && value->dbl_value == 0.5);
	nx_json_free(value);
	ohmd_context ctx = {0};
	rift_hmd_t hmd;
	retry_fixture(&hmd, &ctx);
	cached_json = "{\"TrackedObject\":{\"JsonVersion\":2,\"ImuPosition\":[1e999,0,0]}}";
	radio_json = valid_json;
	report_frame(&hmd, 0, 1000000000);
	CHECK(hmd.touch_dev[0].have_calibration && hash_reads == 1 && flash_headers == 1);
	CHECK(cache_reads == 1 && cache_writes == 1);
	clear_retry_fixture(&hmd);
}
static void cache_reader_oom_uses_the_backoff(void)
{
	ohmd_context ctx = {0};
	rift_hmd_t hmd;
	retry_fixture(&hmd, &ctx);
	cached_json = radio_json = valid_json;
	cache_error = 1;
	report_frame(&hmd, 0, 1000000000);
	CHECK(!hmd.touch_dev[0].have_calibration && flash_headers == 0);
	CHECK(hmd.touch_dev[0].calibration_state.error == -ENOMEM);
	CHECK(!hmd.touch_dev[0].calibration_state.cache_rejected);
	report_frame(&hmd, 0, 1999999999);
	CHECK(hash_reads == 1 && cache_reads == 1);
	report_frame(&hmd, 0, 2000000000);
	CHECK(hmd.touch_dev[0].have_calibration && cache_reads == 2 && flash_headers == 0);
	clear_retry_fixture(&hmd);
}
static void hid_failures_report_io_instead_of_permissions(void)
{
	for (int get = 0; get <= 1; get++) {
		ohmd_context ctx = {0};
		rift_hmd_t hmd;
		retry_fixture(&hmd, &ctx);
		radio_json = valid_json;
		if (get) get_error = 1;
		else {
			hmd.radio.cur_read_cmd = RIFT_FW_READ_CMD_CALIBRATION_HDR;
			hmd.radio.device_in_progress = RIFT_TOUCH_CONTROLLER_RIGHT;
			flash_error = 1;
		}
		report_frame(&hmd, 0, 1000000000);
		CHECK(hmd.touch_dev[0].calibration_state.error == -EIO);
		CHECK(warning_logs == 0);
		report_frame(&hmd, 0, 2000000000);
		CHECK(strstr(diagnostics, strerror(EIO)) != NULL);
		CHECK(strstr(diagnostics, strerror(EPERM)) == NULL);
		clear_retry_fixture(&hmd);
	}
}
static void node_allocation_failures_unwind_and_retry_the_cache(void)
{
	rift_touch_calibration calibration = {0};
	node_allocations = 0;
	CHECK(rift_touch_parse_calibration((char *)valid_json, &calibration, NULL) == 0);
	int allocations = node_allocations;
	CHECK(allocations > 20);
	unsigned char before[sizeof calibration];
	memcpy(before, &calibration, sizeof before);
	for (int node = 0; node < allocations; node++) {
		fail_node_after = node;
		CHECK(rift_touch_parse_calibration((char *)valid_json, &calibration, NULL) == -ENOMEM);
		CHECK(fail_node_after == -1 && owned == 0 && live_nodes == 0 && live_leds == 1);
		CHECK(memcmp(before, &calibration, sizeof before) == 0);
	}
	rift_touch_clear_calibration(&calibration);
	/* Also cover every nxjson node type, including types absent from this schema. */
	const char *types[] = {"{}", "[]", "\"text\"", "1", "true", "false", "null"};
	for (size_t i = 0; i < sizeof types / sizeof types[0]; i++) {
		char text[16]; strcpy(text, types[i]);
		int error;
		fail_node_after = 0;
		CHECK(nx_json_parse_silent(text, NULL, &error) == NULL && error == -ENOMEM);
		CHECK(live_nodes == 0);
		strcpy(text, types[i]);
		fail_node_after = 0;
		CHECK(nx_json_parse(text, NULL) == NULL && live_nodes == 0);
	}
	/* A root node already exists when this child's allocation fails. A missing
	 * null child must not turn into a successful partial object. */
	char nested[] = "{\"unused\":null}";
	int error;
	fail_node_after = 1;
	CHECK(nx_json_parse_silent(nested, NULL, &error) == NULL && error == -ENOMEM);
	CHECK(live_nodes == 0);
	ohmd_context ctx = {0};
	rift_hmd_t hmd;
	retry_fixture(&hmd, &ctx);
	cached_json = radio_json = valid_json;
	fail_node_after = 4;
	report_frame(&hmd, 0, 1000000000);
	CHECK(!hmd.touch_dev[0].have_calibration && owned == 0 && live_nodes == 0);
	CHECK(hmd.touch_dev[0].calibration_state.error == -ENOMEM);
	CHECK(!hmd.touch_dev[0].calibration_state.cache_rejected && flash_headers == 0);
	report_frame(&hmd, 0, 2000000000);
	CHECK(hmd.touch_dev[0].have_calibration && cache_reads == 2 && flash_headers == 0);
	clear_retry_fixture(&hmd);
}
static void replace_fixture(char *out, const char *needle, const char *replacement)
{
	const char *p = strstr(valid_json, needle);
	CHECK(p != NULL);
	int result = snprintf(out, sizeof valid_json + 64, "%.*s%s%s",
		(int)(p - valid_json), valid_json, replacement, p + strlen(needle));
	CHECK(result >= 0 && result < (int)sizeof valid_json + 64);
}
static void a_missing_root_is_not_a_successful_parse(void)
{
	const char *empty[] = { "]", " ]", ",]", "/**/]" };
	for (size_t i = 0; i < sizeof empty / sizeof empty[0]; i++) {
		char text[32]; strcpy(text, empty[i]);
		int error = 0;
		CHECK(nx_json_parse_silent(text, NULL, &error) == NULL && error == -EINVAL);
		CHECK(live_nodes == 0);
	}
	rift_touch_calibration calibration = {0};
	CHECK(rift_touch_parse_calibration((char *)valid_json, &calibration, NULL) == 0);
	unsigned char before[sizeof calibration]; memcpy(before, &calibration, sizeof before);
	const char *bad[] = { "]", "{}", "[]", "null", "0", "true", "\"text\"",
		"{\"TrackedObject\":{}}", "[ {\"TrackedObject\":{}} ]" };
	for (size_t i = 0; i < sizeof bad / sizeof bad[0]; i++) {
		CHECK(rift_touch_parse_calibration((char *)bad[i], &calibration, NULL) == -EINVAL);
		CHECK(memcmp(before, &calibration, sizeof before) == 0);
		CHECK(owned == 0 && live_nodes == 0 && live_leds == 1);
	}
	rift_touch_clear_calibration(&calibration);
}
static void required_decoder_fields_are_validated(void)
{
	const char *keys[] = { "TrackedObject", "JsonVersion", "ImuPosition",
		"JoyXRangeMin", "JoyXRangeMax",
		"JoyYRangeMin", "JoyYRangeMax",
		"TriggerMinRange", "TriggerMidRange", "TriggerMaxRange",
		"MiddleMinRange", "MiddleMidRange", "MiddleMaxRange",
		"GyroCalibration", "AccCalibration", "CapSenseMin", "CapSenseTouch", "ModelPoints", "Point0" };
	rift_touch_calibration calibration = {0};
	CHECK(rift_touch_parse_calibration((char *)valid_json, &calibration, NULL) == 0);
	unsigned char before[sizeof calibration]; memcpy(before, &calibration, sizeof before);
	for (size_t i = 0; i < sizeof keys / sizeof keys[0]; i++) {
		char text[sizeof valid_json]; strcpy(text, valid_json);
		char needle[64]; snprintf(needle, sizeof needle, "\"%s\":", keys[i]);
		char *field = strstr(text, needle); CHECK(field != NULL);
		field[1] = '!'; /* Missing the named field; the rest of the object is unchanged. */
		CHECK(rift_touch_parse_calibration(text, &calibration, NULL) == -EINVAL);
		CHECK(memcmp(before, &calibration, sizeof before) == 0);
	}
	const char *changes[][2] = {
		{ "\"JoyXRangeMin\":0,\"JoyXRangeMax\":100,\"JoyXDeadMin\":40,\"JoyXDeadMax\":60", "\"JoyXRangeMin\":0,\"JoyXRangeMax\":0,\"JoyXDeadMin\":0,\"JoyXDeadMax\":0" },
		{ "\"JoyYRangeMin\":0,\"JoyYRangeMax\":100,\"JoyYDeadMin\":40,\"JoyYDeadMax\":60", "\"JoyYRangeMin\":0,\"JoyYRangeMax\":0,\"JoyYDeadMin\":0,\"JoyYDeadMax\":0" },
		{ "\"CapSenseMin\":[0,0,0,0,0,0,0,0]", "\"CapSenseMin\":[100,0,0,0,0,0,0,0]" },
		{ "\"JsonVersion\":2", "\"JsonVersion\":4294967298" },
		{ "\"JsonVersion\":2", "\"JsonVersion\":2.0" },
		{ "\"Point0\":[0,0,0,0,1,0]", "\"Point0\":[false,0,0,0,1,0]" },
		{ "\"JoyXRangeMax\":100", "\"JoyXRangeMax\":65636" },
		{ "\"TriggerMinRange\":0", "\"TriggerMinRange\":-65536" },
		{ "\"CapSenseMin\":[0,0,0,0,0,0,0,0]", "\"CapSenseMin\":[false,0,0,0,0,0,0,0]" },
		{ "\"CapSenseTouch\":[100,100,100,100,0,0,0,100]", "\"CapSenseTouch\":[65636,100,100,100,0,0,0,100]" },
		{ "\"JoyXRangeMin\":0", "\"JoyXRangeMin\":100" },
		{ "\"JoyYRangeMin\":0", "\"JoyYRangeMin\":100" },
		{ "\"TriggerMinRange\":0", "\"TriggerMinRange\":50" },
		{ "\"TriggerMaxRange\":100", "\"TriggerMaxRange\":50" },
		{ "\"MiddleMinRange\":0", "\"MiddleMinRange\":50" },
		{ "\"MiddleMaxRange\":100", "\"MiddleMaxRange\":50" },
		{ "\"JoyXRangeMax\":100", "\"JoyXRangeMax\":65536" },
		{ "\"TriggerMinRange\":0", "\"TriggerMinRange\":-1" },
		{ "\"MiddleMidRange\":50", "\"MiddleMidRange\":true" },
		{ "\"ImuPosition\":[0,0,0]", "\"ImuPosition\":[0,0]" },
		{ "\"ImuPosition\":[0,0,0]", "\"ImuPosition\":[0,0,1e100]" },
		{ "\"GyroCalibration\":[1,0,0,0,1,0,0,0,1,0,0,0]", "\"GyroCalibration\":[1,0,0]" },
		{ "\"AccCalibration\":[1,0,0,0,1,0,0,0,1,0,0,0]", "\"AccCalibration\":[0,0,0,0,0,0,0,0,0,0,0,0]" },
		{ "\"CapSenseMin\":[0,0,0,0,0,0,0,0]", "\"CapSenseMin\":[0,0,0,0,0,0,0]" },
		{ "\"CapSenseTouch\":[100,100,100,100,0,0,0,100]", "\"CapSenseTouch\":[0,100,100,100,0,0,0,100]" },
		{ "\"CapSenseTouch\":[100,100,100,100,0,0,0,100]", "\"CapSenseTouch\":[100,100,100,100,0,0,0,0]" },
		{ "\"ModelPoints\":{\"Point0\":[0,0,0,0,1,0]}", "\"ModelPoints\":{}" },
		{ "\"Point0\":[0,0,0,0,1,0]", "\"Point0\":[0,0,0,0,1]" },
		{ "\"Point0\":[0,0,0,0,1,0]", "\"Point0\":[0,0,0,0,0,0]" },
		{ "\"Point0\":[0,0,0,0,1,0]", "\"Point0\":[0,0,0,0,true,0]" },
	};
	for (size_t i = 0; i < sizeof changes / sizeof changes[0]; i++) {
		char text[sizeof valid_json + 64]; replace_fixture(text, changes[i][0], changes[i][1]);
		CHECK(rift_touch_parse_calibration(text, &calibration, NULL) == -EINVAL);
		CHECK(memcmp(before, &calibration, sizeof before) == 0);
		CHECK(owned == 0 && live_nodes == 0 && live_leds == 1);
	}
	/* Every consumed capacitive channel needs a nonzero denominator. Unused
	 * channels 4–6 may retain the factory's zero values, as in valid_json. */
	for (int channel = 0; channel < 8; channel++) {
		if (channel >= 4 && channel <= 6) continue;
		char array[80];
		snprintf(array, sizeof array, "\"CapSenseTouch\":[%d,%d,%d,%d,0,0,0,%d]",
			channel == 0 ? 0 : 100, channel == 1 ? 0 : 100, channel == 2 ? 0 : 100,
			channel == 3 ? 0 : 100, channel == 7 ? 0 : 100);
		char text[sizeof valid_json + 64]; replace_fixture(text, "\"CapSenseTouch\":[100,100,100,100,0,0,0,100]", array);
		CHECK(rift_touch_parse_calibration(text, &calibration, NULL) == -EINVAL);
	}
	rift_touch_clear_calibration(&calibration);
}
static void an_empty_cached_root_preserves_the_model_and_falls_back(void)
{
	ohmd_context ctx = {0}; rift_hmd_t hmd; retry_fixture(&hmd, &ctx);
	CHECK(rift_touch_parse_calibration((char *)valid_json, &hmd.touch_dev[0].calibration, NULL) == 0);
	unsigned char before[sizeof hmd.touch_dev[0].calibration];
	memcpy(before, &hmd.touch_dev[0].calibration, sizeof before);
	cached_json = "]"; radio_json = valid_json; pending_header = 1;
	report_frame(&hmd, 0, 1000000000);
	CHECK(!hmd.touch_dev[0].have_calibration && hmd.touch_dev[0].calibration_state.cache_rejected);
	CHECK(memcmp(before, &hmd.touch_dev[0].calibration, sizeof before) == 0);
	engine_frame(&hmd, 1002000000);
	CHECK(hmd.touch_dev[0].have_calibration && cache_reads == 1 && cache_writes == 1);
	CHECK(hash_reads == 1 && flash_headers == 1);
	clear_retry_fixture(&hmd);
}
static void an_empty_radio_root_uses_the_backoff(void)
{
	ohmd_context ctx = {0}; rift_hmd_t hmd; retry_fixture(&hmd, &ctx);
	radio_json = "]";
	report_frame(&hmd, 0, 1000000000);
	CHECK(!hmd.touch_dev[0].have_calibration && hmd.touch_dev[0].calibration_state.error == -EINVAL);
	CHECK(hmd.touch_dev[0].calibration_state.retry_time == 2000000000);
	report_frame(&hmd, 0, 1999999999); CHECK(hash_reads == 1);
	radio_json = valid_json;
	report_frame(&hmd, 0, 2000000000);
	CHECK(hmd.touch_dev[0].have_calibration && hash_reads == 2);
	clear_retry_fixture(&hmd);
}
static void a_long_download_keeps_making_validated_progress(void)
{
	ohmd_context ctx = {0}; rift_hmd_t hmd; retry_fixture(&hmd, &ctx);
	char padded[8192];
	memset(padded, ' ', 4096);
	memcpy(padded + 4096, valid_json, sizeof valid_json);
	radio_json = padded; cached_json = "]"; independent_radio = 2;
	report_frame(&hmd, 0, 1000000000);
	for (uint64_t time = 1002000000; time <= 11000000000 && !hmd.touch_dev[0].have_calibration; time += 2000000)
		engine_frame(&hmd, time);
	CHECK(hmd.touch_dev[0].have_calibration && fake_time > 7000000000);
	CHECK(transaction_count > 200 && cache_reads == 1 && cache_writes == 1);
	fprintf(stderr, "synthetic download: %zu bytes, %d commands, %.3f s virtual time (30 ms per command)\n",
		strlen(padded), transaction_count, (double)(fake_time - 1000000000) / 1000000000);
	CHECK(hmd.touch_dev[0].calibration_state.error == 0 && tracker_creations == 1);
	clear_retry_fixture(&hmd);
}
static void recovery_drains_before_sending_and_leaves_no_extra_reply(void)
{
	for (int haptic = 0; haptic <= 1; haptic++) {
		for (int hand = 0; hand < 2; hand++) {
			ohmd_context ctx = {0}; rift_hmd_t hmd; retry_fixture(&hmd, &ctx);
			independent_radio = 3; flash_hash[0] = 0x51; radio_json = valid_json;
			report_frame(&hmd, 0, 1000000000);
			CHECK(transaction_count == 2);
			engine_frame(&hmd, 6000000000);
			CHECK(hmd.touch_dev[0].calibration_state.error == -ETIMEDOUT);
			flash_hash[0] = 0x72; cached_json = valid_json;
			rift_touch_controller_t *touch = &hmd.touch_dev[hand];
			fake_time = 6500000000;
			if (haptic) CHECK(rift_touch_send_haptics(&ctx, &hmd.radio, touch->device_num, false, 37) == -EBUSY);
			else if (hand) report_frame(&hmd, hand, fake_time);
			else CHECK(rift_touch_get_calibration(&ctx, &hmd.radio, touch->device_num,
				&touch->calibration, &touch->calibration_state) == -EBUSY);
			CHECK(transaction_count == 2 && !transactions[1].status_read);
			fake_time = 6600000000;
			int ret = haptic ? rift_touch_send_haptics(&ctx, &hmd.radio, touch->device_num, false, 37) :
				rift_touch_get_calibration(&ctx, &hmd.radio, touch->device_num, &touch->calibration, &touch->calibration_state);
			CHECK(ret == -EINPROGRESS && transaction_count == 3);
			CHECK(transactions[1].status_read && transactions[1].data_read);
			fake_time = 6630000000;
			ret = haptic ? rift_touch_send_haptics(&ctx, &hmd.radio, touch->device_num, false, 37) :
				rift_touch_get_calibration(&ctx, &hmd.radio, touch->device_num, &touch->calibration, &touch->calibration_state);
			CHECK(ret == 0 && transaction_count == 3);
			if (!haptic) CHECK(touch->calibration_state.hash[0] == 0x72);
			/* A distinct next hand/hash must not consume a duplicate replacement. */
			flash_hash[0] = 0x93;
			rift_touch_controller_t *other = &hmd.touch_dev[1 - hand];
			CHECK(rift_touch_get_calibration(&ctx, &hmd.radio, other->device_num,
				&other->calibration, &other->calibration_state) == -EINPROGRESS);
			CHECK(transaction_count == 4);
			fake_time = 6660000000;
			CHECK(rift_touch_get_calibration(&ctx, &hmd.radio, other->device_num,
				&other->calibration, &other->calibration_state) == 0);
			CHECK(other->calibration_state.hash[0] == 0x93 && transaction_count == 4);
			CHECK(rift_touch_send_haptics(&ctx, &hmd.radio, other->device_num, false, 19) == -EINPROGRESS);
			fake_time = 6690000000;
			CHECK(rift_touch_send_haptics(&ctx, &hmd.radio, other->device_num, false, 19) == 0);
			CHECK(transaction_count == 5);
			clear_retry_fixture(&hmd);
		}
	}
}
static void optional_factory_fields_keep_the_upstream_defaults(void)
{
	char json[sizeof valid_json + 64];
	replace_fixture(json, "\"GyroCalibration\":[1,0,0,0,1,0,0,0,1,0,0,0]", "\"GyroCalibration\":[1,0,0,0,1,0,0,0,1]");
	const char *optional[] = {"JoyXDeadMin", "JoyXDeadMax", "JoyYDeadMin", "JoyYDeadMax"};
	for (size_t i = 0; i < sizeof optional / sizeof optional[0]; i++) {
		char *key = strstr(json, optional[i]); CHECK(key); key[0] = '!';
	}
	/* Ignored capacitive slots can contain any JSON type. */
	replace_fixture(json, "\"CapSenseMin\":[0,0,0,0,0,0,0,0]", "\"CapSenseMin\":[0,0,0,0,null,false,{},0]");
	rift_touch_calibration calibration = {0};
	CHECK(rift_touch_parse_calibration(json, &calibration, NULL) == 0);
	rift_touch_clear_calibration(&calibration);
	/* Both arrays ignore their unused channels; partial offsets retain numeric
	 * entries and default only the missing suffix to zero. */
	replace_fixture(json, "\"CapSenseTouch\":[100,100,100,100,0,0,0,100]", "\"CapSenseTouch\":[100,100,100,100,null,{},false,100]");
	CHECK(rift_touch_parse_calibration(json, &calibration, NULL) == 0);
	rift_touch_clear_calibration(&calibration);
	const char *matrices[] = {"GyroCalibration", "AccCalibration"};
	for (unsigned int k = 0; k < 2; k++) {
		char old[128], replacement[128];
		snprintf(old, sizeof old, "\"%s\":[1,0,0,0,1,0,0,0,1,0,0,0]", matrices[k]);
		for (unsigned int offsets = 0; offsets < 3; offsets++) {
			snprintf(replacement, sizeof replacement, "\"%s\":[1,0,0,0,1,0,0,0,1%s]", matrices[k], offsets == 0 ? "" : offsets == 1 ? ",3" : ",3,4");
			replace_fixture(json, old, replacement);
			rift_touch_calibration_info info;
			CHECK(rift_touch_parse_calibration(json, &calibration, &info) == 0);
			CHECK(info.defaults & (1u << k));
			vec3f offset = k ? calibration.accel_offset : calibration.gyro_offset;
			CHECK(offset.x == (offsets ? 3 : 0) && offset.y == (offsets == 2 ? 4 : 0) && offset.z == 0);
			rift_touch_clear_calibration(&calibration);
		}
	}
	/* Now exercise the warnings through the production loader. */
	replace_fixture(json, "\"GyroCalibration\":[1,0,0,0,1,0,0,0,1,0,0,0]", "\"GyroCalibration\":[1,0,0,0,1,0,0,0,1]");
	for (size_t i = 0; i < sizeof optional / sizeof optional[0]; i++) {
		char *key = strstr(json, optional[i]); CHECK(key); key[0] = '!';
	}
	ohmd_context ctx = {0}; rift_hmd_t hmd; retry_fixture(&hmd, &ctx);
	cached_json = radio_json = json;
	report_frame(&hmd, 0, 1000000000);
	CHECK(hmd.touch_dev[0].have_calibration && warning_logs == 1);
	CHECK(strstr(diagnostics, "Right") && strstr(diagnostics, "cache") && strstr(diagnostics, "default"));
	CHECK(hmd.touch_dev[0].calibration.gyro_offset.x == 0);
	CHECK(hmd.touch_dev[0].calibration.joy_x_dead_min > hmd.touch_dev[0].calibration.joy_x_dead_max);
	CHECK(hmd.touch_dev[0].calibration.joy_y_dead_min > hmd.touch_dev[0].calibration.joy_y_dead_max);
	for (uint64_t time = 1002000000; time < 1100000000; time += 2000000) report_frame(&hmd, 0, time);
	CHECK(warning_logs == 1);
	hmd.touch_dev[0].have_calibration = false;
	report_frame(&hmd, 0, 1200000000);
	CHECK(hmd.touch_dev[0].have_calibration && warning_logs == 1);
	clear_retry_fixture(&hmd);
}
static void failure_diagnostics_name_the_hand_source_field_and_next_step(void)
{
	char bad[sizeof valid_json + 64];
	replace_fixture(bad, "\"TriggerMidRange\":50", "\"TriggerMidRange\":0");
	ohmd_context ctx = {0}; rift_hmd_t hmd; retry_fixture(&hmd, &ctx);
	cached_json = radio_json = bad;
	report_frame(&hmd, 0, 1000000000);
	CHECK(!hmd.touch_dev[0].have_calibration);
	CHECK(strstr(diagnostics, "cache"));
	CHECK(!strstr(diagnostics, "cv1touch report"));
	report_frame(&hmd, 0, 2000000000);
	const char *message = diagnostics, *next;
	while ((next = strstr(message + 1, "[WW] ")) != NULL) message = next;
	CHECK(strstr(message, "Right") && strstr(message, "radio"));
	CHECK(strstr(message, "Trigger") && strstr(message, "range") && strstr(message, "2 s"));
	CHECK(strstr(message, "cv1touch report") && strstr(message, "attach"));
	CHECK(!strstr(diagnostics, "TrackedObject") && !strstr(diagnostics, "\""));
	int warnings = warning_logs;
	for (uint64_t time = 2002000000; time < 10000000000; time += 2000000) report_frame(&hmd, 0, time);
	CHECK(warning_logs == warnings);
	/* A different field with the same errno is a real failure transition. */
	replace_fixture(bad, "\"MiddleMidRange\":50", "\"MiddleMidRange\":0");
	diagnostics[0] = 0;
	report_frame(&hmd, 0, 16000000000);
	CHECK(warning_logs == warnings + 1 && strstr(diagnostics, "MiddleRange"));
	clear_retry_fixture(&hmd);
}
/* A haptics write whose status cannot be read may still complete later. The next command,
 * a haptics write or the other hand's hash read, waits for that completion and is sent itself:
 * it must never be skipped and given the old command's result. */
static void a_failed_haptics_status_leaves_no_reply_for_the_next_command(void)
{
	for (int other_hand = 0; other_hand <= 1; other_hand++) {
		ohmd_context ctx = {0}; rift_hmd_t hmd; retry_fixture(&hmd, &ctx);
		independent_radio = 2; /* every command completes 30 ms after it is sent */
		flash_hash[0] = 0x51; cached_json = valid_json;
		rift_haptic_state *hs = &hmd.touch_dev[0].haptic_state;
		hs->sent_amplitude = 20; /* the controller is vibrating */
		hs->haptics_on = true; hs->amplitude = 37; hs->duration = 0.1f; hs->end_time = UINT64_MAX;
		fail_status_reads = 1;
		engine_frame(&hmd, 1000000000);
		CHECK(transaction_count == 1 && transactions[0].data[7] == 37);
		CHECK(hs->failures == 1 && hs->sent_amplitude == 20 && hmd.radio.cur_read_cmd == RIFT_RADIO_CMD_NONE);
		if (!other_hand) hs->haptics_on = false; /* the vibration is stopped before the retry */
		/* The first write completes at 1.030 s; until its result is drained, send nothing. */
		if (other_hand) report_frame(&hmd, 1, 1012000000); else engine_frame(&hmd, 1012000000);
		CHECK(transaction_count == 1 && hs->sent_amplitude == 20);
		if (other_hand) report_frame(&hmd, 1, 1112000000); else engine_frame(&hmd, 1112000000);
		CHECK(transactions[0].status_read && transactions[0].data_read);
		CHECK(transaction_count == 2); /* the next command, sent by itself */
		CHECK(hs->sent_amplitude == 20 && !hmd.touch_dev[1].have_calibration);
		if (other_hand) {
			CHECK(transactions[1].data[7] == 0x51); /* its own hash read */
			report_frame(&hmd, 1, 1147000000);
			CHECK(hmd.touch_dev[1].have_calibration && hmd.touch_dev[1].calibration_state.hash[0] == 0x51);
			engine_frame(&hmd, 1180000000); /* now the interrupted write, sent again */
			CHECK(transaction_count == 3 && transactions[2].data[7] == 37);
			engine_frame(&hmd, 1220000000);
			CHECK(hs->sent_amplitude == 37);
		} else {
			CHECK(transactions[1].data[7] == 0); /* its own off write */
			engine_frame(&hmd, 1147000000);
			CHECK(hs->sent_amplitude == 0 && hs->failures == 0 && !hs->dirty);
		}
		CHECK(transactions[1].status_read && hmd.radio.cur_read_cmd == RIFT_RADIO_CMD_NONE);
		CHECK(!hmd.radio.command_result_pending && !hmd.radio.discard_reply);
		clear_retry_fixture(&hmd);
	}
}
/* The engine can stall (a blocked USB call, a suspend). A command that finished meanwhile is not
 * abandoned for having waited: it is read, and the next block gets its own 5 s. */
static void a_command_that_finished_during_a_stall_is_not_abandoned(void)
{
	ohmd_context ctx = {0}; rift_hmd_t hmd; retry_fixture(&hmd, &ctx);
	radio_json = valid_json; cached_json = "]"; independent_radio = 2;
	report_frame(&hmd, 0, 1000000000);
	CHECK(transaction_count == 1 && !hmd.touch_dev[0].have_calibration);
	engine_frame(&hmd, 7000000000);
	CHECK(hmd.touch_dev[0].calibration_state.error == 0 && transaction_count == 2);
	CHECK(hmd.touch_dev[0].calibration_state.hash[0] == flash_hash[0] && !hmd.radio.discard_reply);
	for (uint64_t time = 7002000000; time < 12000000000 && !hmd.touch_dev[0].have_calibration; time += 2000000)
		engine_frame(&hmd, time);
	CHECK(hmd.touch_dev[0].have_calibration && tracker_creations == 1);
	CHECK(hmd.touch_dev[0].calibration_state.error == 0 && warning_logs == 1 && !strstr(diagnostics, "within 5 s"));
	clear_retry_fixture(&hmd);
}
/* A read that gave up leaves a reply to drain. If draining fails, that is what is reported,
 * not the timeout that came before it. The messages are meant to be read by the user. */
static void a_failed_drain_is_reported_as_itself(void)
{
	ohmd_context ctx = {0}; rift_hmd_t hmd; retry_fixture(&hmd, &ctx);
	radio_json = valid_json; hash_timeouts = 1;
	report_frame(&hmd, 0, 1000000000);
	CHECK(warning_logs == 0);
	pending_header = 1000000;
	report_frame(&hmd, 0, 2000000000);
	CHECK(hmd.radio.command_result_pending && !hmd.touch_dev[0].have_calibration);
	engine_frame(&hmd, 7000000000);
	rift_touch_calibration_state *state = &hmd.touch_dev[0].calibration_state;
	CHECK(state->error == -ETIMEDOUT && state->retry_time == 9000000000);
	const char *message = diagnostics, *next;
	while ((next = strstr(message + 1, "[WW] ")) != NULL) message = next;
	CHECK(strstr(message, "Right") && strstr(message, "radio") && strstr(message, "no reply from the controller within 5 s"));
	CHECK(strstr(message, "cv1touch report") && strstr(message, "bug report"));
	CHECK(!strstr(message, "validated") && !strstr(message, "attach it"));
	short_response = 2; /* the radio cannot be asked whether the old command finished */
	int warnings = warning_logs;
	diagnostics[0] = 0;
	report_frame(&hmd, 0, 9000000000);
	CHECK(state->error == -EIO && warning_logs == warnings + 1 && hmd.radio.discard_reply);
	CHECK(strstr(diagnostics, "Right controller radio calibration: previous radio command") && !strstr(diagnostics, "5 s"));
	clear_retry_fixture(&hmd);
}
/* Saving the cache is optional: when it fails, the calibration just read stays in use and is not read again. */
static void a_failed_cache_save_keeps_the_calibration(void)
{
	ohmd_context ctx = {0}; rift_hmd_t hmd; retry_fixture(&hmd, &ctx);
	radio_json = valid_json; set_config_error = -ENOSPC;
	report_frame(&hmd, 0, 1000000000);
	CHECK(hmd.touch_dev[0].have_calibration && cache_writes == 1 && tracker_creations == 1);
	CHECK(hmd.touch_dev[0].calibration_state.error == 0 && warning_logs == 1); /* only the rejected cache */
	CHECK(hash_reads == 1 && flash_headers == 1);
	report_frame(&hmd, 0, 1002000000);
	CHECK(hash_reads == 1 && flash_headers == 1 && cache_writes == 1 && imu_updates == 2);
	clear_retry_fixture(&hmd);
}
/* Exercise the shared drain through both calibration and haptics, at report rate. */
static void stuck_drain_fixture(rift_hmd_t *hmd, ohmd_context *ctx)
{
	retry_fixture(hmd, ctx);
	radio_json = valid_json;
	pending_header = 1000000;
	report_frame(hmd, 0, 1000000000);
	engine_frame(hmd, 6000000000);
	CHECK(hmd->radio.discard_reply && !hmd->radio.command_result_pending);
	cached_json = valid_json;
	warning_logs = 0;
	diagnostics[0] = 0;
}
static void a_busy_drain_is_shared_and_spaced_between_reports(void)
{
	ohmd_context ctx = {0}; rift_hmd_t hmd; stuck_drain_fixture(&hmd, &ctx);
	int before = status_reads, sent = hid_sends;
	for (uint64_t time = 7000000000; time < 9000000000; time += 2000000) {
		for (int hand = 0; hand < 2; hand++) {
			report_frame(&hmd, hand, time);
			CHECK(rift_touch_send_haptics(&ctx, &hmd.radio, hmd.touch_dev[hand].device_num, false, 17) == -EBUSY);
		}
	}
	CHECK(status_reads - before == 20 && hid_sends == sent && warning_logs == 0);
	/* Completing just after a poll waits at most another 100 ms, then resumes safely. */
	pending_polls = 0;
	report_frame(&hmd, 1, 8999999999);
	CHECK(!hmd.touch_dev[1].have_calibration && status_reads - before == 20);
	report_frame(&hmd, 1, 9000000000);
	CHECK(hmd.touch_dev[1].have_calibration && !hmd.radio.discard_reply);
	for (int hand = 0; hand < 2; hand++)
		CHECK(rift_touch_send_haptics(&ctx, &hmd.radio, hmd.touch_dev[hand].device_num, false, 17) == 0);
	CHECK(haptic_writes == 2);
	clear_retry_fixture(&hmd);
}
static void slow_or_failed_drain_polls_wait_from_completion(void)
{
	for (int error = 0; error <= 1; error++) {
		ohmd_context ctx = {0}; rift_hmd_t hmd; stuck_drain_fixture(&hmd, &ctx);
		short_response = error ? 2 : 0;
		hid_delay_ns = 300000000;
		fake_time = 7000000000;
		int before = status_reads;
		CHECK(rift_touch_send_haptics(&ctx, &hmd.radio, RIFT_TOUCH_CONTROLLER_LEFT, false, 17) == (error ? -EIO : -EBUSY));
		uint64_t completed = fake_time;
		for (int poll = 0; poll < 100; poll++) {
			report_frame(&hmd, poll % 2, completed);
			CHECK(rift_touch_send_haptics(&ctx, &hmd.radio, RIFT_TOUCH_CONTROLLER_LEFT, false, 17) == -EBUSY);
		}
		CHECK(status_reads == before + 1 && fake_time == completed);
		fake_time = completed + 99999999;
		CHECK(rift_touch_send_haptics(&ctx, &hmd.radio, RIFT_TOUCH_CONTROLLER_RIGHT, false, 17) == -EBUSY);
		CHECK(status_reads == before + 1);
		fake_time++;
		CHECK(rift_touch_send_haptics(&ctx, &hmd.radio, RIFT_TOUCH_CONTROLLER_RIGHT, false, 17) == (error ? -EIO : -EBUSY));
		CHECK(status_reads == before + 2);
		clear_retry_fixture(&hmd);
	}
}
static void a_long_drain_warns_once_and_a_later_drain_can_warn_again(void)
{
	ohmd_context ctx = {0}; rift_hmd_t hmd; stuck_drain_fixture(&hmd, &ctx);
	for (int episode = 0; episode < 2; episode++) {
		uint64_t start = 7000000000 + (uint64_t)episode * 30000000000;
		for (uint64_t time = start; time < start + 10000000000; time += 2000000) {
			fake_time = time;
			CHECK(rift_touch_send_haptics(&ctx, &hmd.radio, RIFT_TOUCH_CONTROLLER_LEFT, false, 17) == -EBUSY);
		}
		CHECK(warning_logs == episode);
		for (uint64_t time = start + 10000000000; time < start + 20000000000; time += 2000000) {
			fake_time = time;
			CHECK(rift_touch_send_haptics(&ctx, &hmd.radio, RIFT_TOUCH_CONTROLLER_RIGHT, false, 17) == -EBUSY);
		}
		CHECK(warning_logs == episode + 1);
		CHECK(strstr(diagnostics, "radio is still finishing an earlier request"));
		CHECK(strstr(diagnostics, "controllers cannot load until it does"));
		CHECK(!strstr(diagnostics, "TrackedObject") && !strstr(diagnostics, "cv1touch report"));
		pending_polls = 0;
		fake_time = start + 20000000000;
		CHECK(rift_touch_send_haptics(&ctx, &hmd.radio, RIFT_TOUCH_CONTROLLER_RIGHT, false, 17) == 0);
		CHECK(!hmd.radio.discard_reply);
		/* Another actual write fails to read its status and leaves a new reply to drain. */
		fake_time = start + 29999999999;
		fail_status_reads = 1;
		CHECK(rift_touch_send_haptics(&ctx, &hmd.radio, RIFT_TOUCH_CONTROLLER_RIGHT, false, 0) == -EIO);
		rift_touch_cancel_in_progress(&hmd.radio, RIFT_TOUCH_CONTROLLER_RIGHT);
		pending_polls = 1000000;
	}
	clear_retry_fixture(&hmd);
}
static void one_wake_up_timeout_recovers_without_a_warning(void)
{
	ohmd_context ctx = {0}; rift_hmd_t hmd; retry_fixture(&hmd, &ctx);
	cached_json = radio_json = valid_json;
	hash_timeouts = 1;
	report_frame(&hmd, 0, 1000000000);
	CHECK(!hmd.touch_dev[0].have_calibration && hmd.touch_dev[0].calibration_state.retry_time == 2000000000);
	CHECK(warning_logs == 0 && !strstr(diagnostics, "cv1touch report"));
	report_frame(&hmd, 0, 1999999999);
	CHECK(hash_timeouts == 0 && hid_sends == 2);
	report_frame(&hmd, 0, 2000000000);
	CHECK(hmd.touch_dev[0].have_calibration && hash_reads == 1 && cache_reads == 1 && warning_logs == 0);
	clear_retry_fixture(&hmd);
}
static void repeated_timeouts_warn_after_the_second_failure_in_plain_words(void)
{
	ohmd_context ctx = {0}; rift_hmd_t hmd; retry_fixture(&hmd, &ctx);
	cached_json = radio_json = valid_json;
	hash_timeouts = 10;
	report_frame(&hmd, 1, 1000000000);
	report_frame(&hmd, 1, 2000000000);
	CHECK(!hmd.touch_dev[1].have_calibration && warning_logs == 1);
	CHECK(strstr(diagnostics, "Left controller radio calibration: calibration hash: the controller did not answer"));
	CHECK(strstr(diagnostics, "retrying in 2 s") && strstr(diagnostics, "cv1touch report"));
	CHECK(!strstr(diagnostics, strerror(ETIMEDOUT)));
	for (uint64_t time = 2002000000; time <= 32000000000; time += 2000000)
		report_frame(&hmd, 1, time);
	CHECK(warning_logs == 1 && hash_timeouts == 4);
	hash_timeouts = 0;
	report_frame(&hmd, 1, 64000000000);
	CHECK(hmd.touch_dev[1].have_calibration && warning_logs == 1);
	/* Success resets the count: a later isolated timeout is quiet again. */
	hmd.touch_dev[1].have_calibration = false;
	hash_timeouts = 1;
	report_frame(&hmd, 1, 65000000000);
	CHECK(warning_logs == 1 && !hmd.touch_dev[1].have_calibration);
	clear_retry_fixture(&hmd);
}
static void wake_recheck_same_hash_skips_download_and_preserves_tracking(void)
{
	ohmd_context ctx = {0};
	rift_hmd_t hmd;
	retry_fixture(&hmd, &ctx);
	flash_hash[0] = 0x51;
	cached_json = valid_json;
	report_frame(&hmd, 0, 1000000000);
	CHECK(hmd.touch_dev[0].have_calibration);
	CHECK(hmd.touch_dev[0].cv1touch_calibration_gen == 1);
	CHECK(hash_reads == 1 && cache_reads == 1 && flash_headers == 0 && tracker_creations == 1);

	/* An asleep spare's sleep beacon interleaved 2 ms between active packets must neither
	 * overwrite active buttons nor trigger a spurious hash recheck. */
	hmd.touch_dev[0].buttons = 0x5;
	pkt_rift_radio_message empty = {0};
	empty.valid = true;
	empty.device_type = RIFT_TOUCH_CONTROLLER_RIGHT;
	handle_touch_controller_message(&hmd, 1002000000, &hmd.touch_dev[0], &empty);
	CHECK(hmd.touch_dev[0].cv1touch_was_asleep);
	CHECK(hmd.touch_dev[0].buttons == 0x5);
	report_frame(&hmd, 0, 1004000000);
	CHECK(hmd.touch_dev[0].have_calibration);
	CHECK(!hmd.touch_dev[0].cv1touch_recheck_pending);
	CHECK(hmd.touch_dev[0].cv1touch_calibration_gen == 1);
	CHECK(hash_reads == 1 && cache_reads == 1 && flash_headers == 0 && tracker_creations == 1);

	/* Genuine sleep pause (>= 250 ms) with beacon, then wake with same hash: re-checks hash
	 * only, no download or reset. */
	handle_touch_controller_message(&hmd, 1006000000, &hmd.touch_dev[0], &empty);
	CHECK(hmd.touch_dev[0].cv1touch_was_asleep);
	report_frame(&hmd, 0, 1306000000);
	CHECK(hmd.touch_dev[0].have_calibration);
	CHECK(!hmd.touch_dev[0].cv1touch_recheck_pending);
	CHECK(hmd.touch_dev[0].cv1touch_calibration_gen == 1);
	CHECK(hash_reads == 2 && cache_reads == 1 && flash_headers == 0 && tracker_creations == 1);

	/* Inactivity gap >= 1 s with same hash: re-checks hash only. */
	report_frame(&hmd, 0, 2406000000);
	CHECK(hmd.touch_dev[0].have_calibration);
	CHECK(!hmd.touch_dev[0].cv1touch_recheck_pending);
	CHECK(hmd.touch_dev[0].cv1touch_calibration_gen == 1);
	CHECK(hash_reads == 3 && cache_reads == 1 && flash_headers == 0 && tracker_creations == 1);
	clear_retry_fixture(&hmd);
}
/* One right-hand message of a stream: its clock, rotation and battery reading at host time `t`. */
static void stream_frame(rift_hmd_t *hmd, uint64_t t, uint32_t ts, int16_t gyro_z, uint16_t battery)
{
	if (fake_time < t) fake_time = t;
	pkt_rift_radio_message m = {0};
	m.valid = true;
	m.device_type = RIFT_TOUCH_CONTROLLER_RIGHT;
	m.touch.timestamp = ts;
	m.touch.gyro[2] = gyro_z;
	m.touch.adc_channel = RIFT_TOUCH_CONTROLLER_ADC_BATTERY;
	m.touch.adc_value = battery;
	handle_touch_controller_message(hmd, t, &hmd->touch_dev[0], &m);
}
static void a_silent_selected_stream_times_out_to_the_other(void)
{
	ohmd_context ctx = {0};
	rift_hmd_t hmd;
	retry_fixture(&hmd, &ctx);
	rift_touch_controller_t *touch = &hmd.touch_dev[0];
	flash_hash[0] = 0x81;
	cached_json = valid_json;
	report_frame(&hmd, 0, 10000000000ull);
	CHECK(touch->have_calibration && touch->cv1touch_calibration_gen == 1 && hash_reads == 1);
	CHECK(touch->cv1touch_stream_gen == 1 && imu_updates == 1);

	/* Another clock, still: while the selected one may only be in a radio gap it is ignored,
	 * and the slot's calibration is not read. */
	flash_hash[0] = 0x82;
	uint32_t other = 12000000u;
	uint64_t t = 10002000000ull;
	for (; t < 25000000000ull; t += 500000000ull, other += 500000u) {
		stream_frame(&hmd, t, other, 0, 40);
		CHECK(touch->cv1touch_stream_gen == 1);
			CHECK(touch->cv1touch_overlap);
		CHECK(hash_reads == 1 && imu_updates == 1 && touch->cv1touch_calibration_gen == 1);
	}
	/* Silent for the stream timeout: the other stream is selected, and confirmed at once since
	 * the first one no longer sends. */
	stream_frame(&hmd, t, other, 0, 40);
	CHECK(touch->cv1touch_stream_gen == 2 && !touch->cv1touch_overlap);
	CHECK(hash_reads == 2 && touch->cv1touch_calibration_gen == 2 && touch->cv1touch_calibration_hash[0] == 0x82);
	CHECK(!touch->cv1touch_unverified && imu_updates == 2 && touch->cv1touch_battery == 40);
	CHECK(touch->time_valid && touch->last_timestamp == other);
	clear_retry_fixture(&hmd);
}
/* The set-down controller's (still) and the picked-up one's (turning) messages, interleaved. */
static void overlap_frames(rift_hmd_t *hmd, uint64_t from, uint64_t to)
{
	for (uint64_t t = from; t < to; t += 2000000ull) {
		stream_frame(hmd, t, (uint32_t)(t / 1000), 0, 80);
		stream_frame(hmd, t + 1000000ull, 7000000u + (uint32_t)(t / 1000), 4000, 30);
	}
}
/* Confirms the set-down controller (hash `parked`). */
static void confirm_parked(rift_hmd_t *hmd, uint8_t parked)
{
	flash_hash[0] = parked;
	cached_json = valid_json;
	report_frame(hmd, 0, 10000000000ull);
	CHECK(hmd->touch_dev[0].cv1touch_calibration_gen == 1 && hash_reads == 1 && imu_updates == 1);
}
/* Interleaves until the picked-up controller (hash `picked`) is selected; returns the next
 * frame time. */
static uint64_t take_over_while_overlapping(rift_hmd_t *hmd, uint8_t picked, const char *picked_cache)
{
	rift_touch_controller_t *touch = &hmd->touch_dev[0];
	flash_hash[0] = picked;
	cached_json = picked_cache;
	uint64_t t = 10002000000ull;
	for (; touch->cv1touch_stream_gen == 1; t += 2000000ull) {
		CHECK(t < 10410000000ull);
		overlap_frames(hmd, t, t + 1);
		CHECK(touch->cv1touch_overlap);
		CHECK(touch->cv1touch_stream_gen != 1 || (touch->cv1touch_battery == 80 && hash_reads == 1));
	}
	/* Sustained turning for 300 ms while the selected one is still. */
	CHECK(t >= 10300000000ull && touch->cv1touch_battery == 30);
	return t;
}
static void a_picked_up_controller_with_another_hash_is_confirmed_during_the_overlap(void)
{
	ohmd_context ctx = {0};
	rift_hmd_t hmd;
	retry_fixture(&hmd, &ctx);
	rift_touch_controller_t *touch = &hmd.touch_dev[0];
	/* A read of the slot in flight when the second controller wakes is abandoned. */
	flash_hash[0] = 0x84;
	cached_json = valid_json;
	report_frame(&hmd, 0, 10000000000ull);
	hmd.radio.cur_read_cmd = RIFT_FW_READ_CMD_CALIBRATION_HASH;
	hmd.radio.device_in_progress = RIFT_TOUCH_CONTROLLER_RIGHT;
	stream_frame(&hmd, 10001000000ull, 7000000u + 10001000u, 4000, 30);
	CHECK(hmd.radio.cur_read_cmd == RIFT_RADIO_CMD_NONE && hmd.radio.discard_reply);
	clear_retry_fixture(&hmd);

	retry_fixture(&hmd, &ctx);
	confirm_parked(&hmd, 0x84);
	uint64_t t = take_over_while_overlapping(&hmd, 0x85, valid_json);
	/* The slot answered with a hash unlike the parked controller's: only the picked-up one has
	 * it, and its cached calibration is confirmed while the other still sends. */
	CHECK(hash_reads == 2 && flash_headers == 0 && touch->cv1touch_overlap);
	CHECK(!touch->cv1touch_unverified && touch->cv1touch_calibration_gen == 2);
	CHECK(touch->cv1touch_calibration_hash[0] == 0x85 && tracker_creations == 2);
	int updates = imu_updates;
	overlap_frames(&hmd, t, t + 100000000ull);
	CHECK(imu_updates == updates + 50 && hash_reads == 2);
	clear_retry_fixture(&hmd);
}
static void the_parked_controllers_hash_stays_ambiguous_until_it_sleeps(void)
{
	for (int uncached = 0; uncached < 2; uncached++) {
		ohmd_context ctx = {0};
		rift_hmd_t hmd;
		retry_fixture(&hmd, &ctx);
		rift_touch_controller_t *touch = &hmd.touch_dev[0];
		/* The parked controller's own hash, or another without a cached calibration: never a
		 * flash read that either controller could answer. */
		confirm_parked(&hmd, 0x86);
		uint64_t t = take_over_while_overlapping(&hmd, uncached ? 0x87 : 0x86,
		        uncached ? "{\"bad\":true}" : valid_json);
		int updates = imu_updates;
		overlap_frames(&hmd, t, t + 2000000000ull);
		CHECK(touch->cv1touch_unverified && touch->cv1touch_calibration_gen == 1);
		CHECK(imu_updates == updates && flash_headers == 0);
		CHECK(hash_reads >= (uncached ? 3 : 9) && hash_reads <= (uncached ? 5 : 11));
		/* Once the parked one has been silent for the timeout, the slot answers for one. */
		radio_json = valid_json;
		t += 2000000000ull;
		for (uint64_t end = t + 5100000000ull; t < end; t += 2000000ull)
			stream_frame(&hmd, t, 7000000u + (uint32_t)(t / 1000), 4000, 30);
		CHECK(!touch->cv1touch_overlap && !touch->cv1touch_unverified);
		CHECK(touch->cv1touch_calibration_gen == 2 && imu_updates > updates);
		clear_retry_fixture(&hmd);
	}
}
static void overlapping_hand_does_not_disturb_other_radio_owner(void)
{
	ohmd_context ctx = {0}; rift_hmd_t hmd;
	retry_fixture(&hmd, &ctx);
	rift_touch_controller_t *left = &hmd.touch_dev[1];
	hmd.radio.device_in_progress = hmd.touch_dev[0].device_num;
	hmd.radio.cur_read_cmd = RIFT_FW_READ_CMD_CALIBRATION_HASH;
	hmd.radio.cv1touch_cache_only = false;
	left->cv1touch_overlap_read = true;
	CHECK(!update_touch_calibration(&hmd, left));
	CHECK(!hmd.radio.cv1touch_cache_only && hmd.radio.device_in_progress == hmd.touch_dev[0].device_num);
	clear_retry_fixture(&hmd);
}
static void unverified_stream_does_not_update_buttons(void)
{
	ohmd_context ctx = {0}; rift_hmd_t hmd;
	retry_fixture(&hmd, &ctx);
	confirm_parked(&hmd, 0x86);
	take_over_while_overlapping(&hmd, 0x86, valid_json);
	rift_touch_controller_t *touch = &hmd.touch_dev[0];
	CHECK(touch->cv1touch_unverified);
	touch->buttons = 1;
	pkt_rift_radio_message m = {0};
	m.valid = true;
	m.touch.timestamp = (uint32_t)(fake_time / 1000) + 1000 + 7000000u;
	m.touch.buttons = 2;
	handle_touch_controller_message(&hmd, fake_time + 1000000, touch, &m);
	CHECK(touch->buttons == 1);
	touch->calibration_state.retry_time = 0;
	clear_retry_fixture(&hmd);
}
static void a_third_stream_keeps_the_overlap_ambiguous(void)
{
	ohmd_context ctx = {0};
	rift_hmd_t hmd;
	retry_fixture(&hmd, &ctx);
	rift_touch_controller_t *touch = &hmd.touch_dev[0];
	flash_hash[0] = 0x88;
	cached_json = valid_json;
	report_frame(&hmd, 0, 10000000000ull);
	flash_hash[0] = 0x89;
	/* A third clock interrupts the picked-up one's stream once. */
	overlap_frames(&hmd, 10002000000ull, 10100000000ull);
	stream_frame(&hmd, 10100500000ull, 900000000u, 4000, 30);
	uint64_t t = 10102000000ull;
	for (; touch->cv1touch_stream_gen == 1; t += 2000000ull) {
		CHECK(t < 10600000000ull);
		overlap_frames(&hmd, t, t + 1);
	}
	overlap_frames(&hmd, t, t + 1000000000ull);
	CHECK(touch->cv1touch_unverified && hash_reads == 1 && touch->cv1touch_calibration_gen == 1);
	/* Five seconds after the third was last heard, the two-stream rule applies again. */
	overlap_frames(&hmd, t + 1000000000ull, 15200000000ull);
	CHECK(!touch->cv1touch_unverified && touch->cv1touch_overlap && touch->cv1touch_calibration_hash[0] == 0x89);
	clear_retry_fixture(&hmd);
}
static void a_switch_during_the_read_leaves_it_unconfirmed(void)
{
	ohmd_context ctx = {0};
	rift_hmd_t hmd;
	retry_fixture(&hmd, &ctx);
	rift_touch_controller_t *touch = &hmd.touch_dev[0];
	confirm_parked(&hmd, 0x8a);
	pending_polls = 1000000;
	uint64_t t = take_over_while_overlapping(&hmd, 0x8b, valid_json);
	CHECK(calibration_read_in_progress(&hmd.radio) && hmd.radio.cv1touch_cache_only);
	/* The other reader selects the set-down controller again while the read is in flight. */
	for (uint64_t u = t; touch->cv1touch_stream_gen == 2; u += 2000000ull) {
		CHECK(u < t + 2000000000ull);
		pkt_rift_radio_message m = {0};
		m.valid = true;
		m.touch.timestamp = (uint32_t)(u / 1000);
		m.touch.gyro[2] = 4000;
		touch_select(touch, 1, &m, u);
	}
	pending_polls = 0;
	update_pending_calibration(&hmd);
	CHECK(touch->cv1touch_calibration_hash[0] == 0x8a && touch->cv1touch_calibration_gen == 1);
	CHECK(touch->cv1touch_unverified && touch->cv1touch_recheck_pending);
	CHECK(!calibration_read_in_progress(&hmd.radio));
	clear_retry_fixture(&hmd);
}
static void a_third_stream_during_the_read_invalidates_and_rejects_it(void)
{
	ohmd_context ctx = {0};
	rift_hmd_t hmd;
	retry_fixture(&hmd, &ctx);
	rift_touch_controller_t *touch = &hmd.touch_dev[0];
	confirm_parked(&hmd, 0x8a);
	pending_polls = 1000000;
	/* Third controller's cached hash answers the in-flight overlap read. */
	uint64_t t = take_over_while_overlapping(&hmd, 0x8c, valid_json);
	CHECK(calibration_read_in_progress(&hmd.radio) && hmd.radio.cv1touch_cache_only);
	/* Radio decoder (reader 1) is caught up and hears a third same-hand controller before
	 * engine reports drain. */
	touch->cv1touch_reader_seq[1] = touch->cv1touch_seen_seq;
	pkt_rift_radio_message third = {0};
	third.valid = true;
	third.touch.timestamp = 900000000u;
	third.touch.gyro[2] = 4000;
	cv1touch_selection sel = touch_select(touch, 1, &third, t + 1000000ull);
	CHECK(sel.crowded && !sel.usable && touch->cv1touch_unverified);
	/* Pending calibration poll completes before handle_touch_controller_message sees crowded. */
	pending_polls = 0;
	fake_time = t + 2000000ull;
	update_pending_calibration(&hmd);
	CHECK(touch->cv1touch_calibration_hash[0] == 0x8a && touch->cv1touch_calibration_gen == 1);
	CHECK(touch->cv1touch_unverified && touch->cv1touch_recheck_pending);
	CHECK(!calibration_read_in_progress(&hmd.radio));
	/* Selected stream remains unverified/unusable while crowded. */
	pkt_rift_radio_message sel_msg = {0};
	sel_msg.valid = true;
	sel_msg.touch.timestamp = 7000000u + (uint32_t)((t + 2000000ull) / 1000);
	sel_msg.touch.gyro[2] = 4000;
	cv1touch_selection after = touch_select(touch, 1, &sel_msg, t + 2000000ull);
	CHECK(after.accept && after.crowded && after.unverified && !after.usable);
	/* Five seconds after the third stream was last heard, a clean overlap read verifies 0x8b. */
	flash_hash[0] = 0x8b;
	overlap_frames(&hmd, t + 5100000000ull, t + 5200000000ull);
	CHECK(!touch->cv1touch_unverified && touch->cv1touch_overlap);
	CHECK(touch->cv1touch_calibration_hash[0] == 0x8b && touch->cv1touch_calibration_gen == 2);
	clear_retry_fixture(&hmd);
}
static void unverified_switch_back_clears_parked_identity(void)
{
	ohmd_context ctx = {0};
	rift_hmd_t hmd;
	retry_fixture(&hmd, &ctx);
	rift_touch_controller_t *touch = &hmd.touch_dev[0];
	confirm_parked(&hmd, 0x8a);
	/* Switch A -> B while overlapping, but keep B unverified (parked controller A answers). */
	uint64_t t = take_over_while_overlapping(&hmd, 0x8a, valid_json);
	CHECK(touch->cv1touch_stream_gen == 2 && touch->cv1touch_unverified);
	CHECK(touch->cv1touch_parked_known && touch->cv1touch_parked_hash[0] == 0x8a);
	CHECK(touch->cv1touch_calibration_gen == 1);

	/* Switch back B -> A before B is verified: B is now parked and unverified, so A's hash
	 * must no longer be treated as the parked controller's identity, and B's cached hash must
	 * not be accepted for A during the overlap. */
	cached_json = valid_json;
	uint64_t u = t;
	for (; touch->cv1touch_stream_gen == 2; u += 2000000ull) {
		CHECK(u < t + 1000000000ull);
		stream_frame(&hmd, u, 7000000u + (uint32_t)(u / 1000), 0, 30);
		stream_frame(&hmd, u + 1000000ull, (uint32_t)((u + 1000000ull) / 1000), 4000, 80);
	}
	CHECK(touch->cv1touch_stream_gen == 3 && touch->cv1touch_overlap);
	CHECK(!touch->cv1touch_parked_known && !touch->cv1touch_overlap_read);
	CHECK(touch->cv1touch_unverified);
	CHECK(touch->cv1touch_calibration_hash[0] == 0x8a && touch->cv1touch_calibration_gen == 1);

	/* Further overlap frames past the retry interval with B's cached hash cannot mis-verify A. */
	flash_hash[0] = 0x8b;
	for (uint64_t v = u; v < u + 400000000ull; v += 2000000ull) {
		stream_frame(&hmd, v, 7000000u + (uint32_t)(v / 1000), 0, 30);
		stream_frame(&hmd, v + 1000000ull, (uint32_t)((v + 1000000ull) / 1000), 4000, 80);
	}
	CHECK(touch->cv1touch_unverified && touch->cv1touch_calibration_hash[0] == 0x8a);
	CHECK(touch->cv1touch_calibration_gen == 1);

	/* Once B goes silent for >5 s (overlap ends), A's own hash confirms cleanly. */
	flash_hash[0] = 0x8a;
	uint64_t solo = u + 5600000000ull;
	stream_frame(&hmd, solo, (uint32_t)(solo / 1000), 4000, 80);
	CHECK(!touch->cv1touch_overlap && !touch->cv1touch_unverified);
	CHECK(touch->cv1touch_calibration_hash[0] == 0x8a && touch->cv1touch_calibration_gen == 2);
	clear_retry_fixture(&hmd);
}
static void overlap_swap_zero_skew_is_caught_by_periodic_recheck(void)
{
	ohmd_context ctx = {0};
	rift_hmd_t hmd;
	retry_fixture(&hmd, &ctx);
	flash_hash[0] = 0x86;
	cached_json = valid_json;
	report_frame(&hmd, 0, 10000000000ull);
	CHECK(hmd.touch_dev[0].have_calibration && hmd.touch_dev[0].cv1touch_calibration_gen == 1);
	CHECK(hash_reads == 1);

	/* Replacement controller takes over with zero MCU-vs-host skew. */
	flash_hash[0] = 0x87;
	pkt_rift_radio_message other = {0};
	other.valid = true;
	other.device_type = RIFT_TOUCH_CONTROLLER_RIGHT;
	other.touch.timestamp = hmd.touch_dev[0].last_timestamp;
	for (uint64_t t = 10500000000ull; t < 40000000000ull; t += 500000000ull) {
		other.touch.timestamp += 500000u;
		fake_time = t;
		handle_touch_controller_message(&hmd, t, &hmd.touch_dev[0], &other);
		CHECK(hash_reads == 1);
		CHECK(hmd.touch_dev[0].cv1touch_calibration_gen == 1);
	}
	/* 30 s after last verification, periodic check catches the replacement and swaps. */
	other.touch.timestamp += 500000u;
	fake_time = 40000000000ull;
	handle_touch_controller_message(&hmd, 40000000000ull, &hmd.touch_dev[0], &other);
	CHECK(hash_reads == 2);
	CHECK(hmd.touch_dev[0].cv1touch_calibration_gen == 2);
	CHECK(hmd.touch_dev[0].cv1touch_calibration_hash[0] == 0x87);

	/* Quiet for another < 30 s, then verifies unchanged at +30 s without resetting generation. */
	for (uint64_t t = 40500000000ull; t < 70000000000ull; t += 500000000ull) {
		other.touch.timestamp += 500000u;
		fake_time = t;
		handle_touch_controller_message(&hmd, t, &hmd.touch_dev[0], &other);
		CHECK(hash_reads == 2);
		CHECK(hmd.touch_dev[0].cv1touch_calibration_gen == 2);
	}
	other.touch.timestamp += 500000u;
	fake_time = 70000000000ull;
	handle_touch_controller_message(&hmd, 70000000000ull, &hmd.touch_dev[0], &other);
	CHECK(hash_reads == 3);
	CHECK(hmd.touch_dev[0].cv1touch_calibration_gen == 2);
	clear_retry_fixture(&hmd);
}
static void wake_recheck_different_hash_swaps_calibration_and_resets_time(void)
{
	ohmd_context ctx = {0};
	rift_hmd_t hmd;
	retry_fixture(&hmd, &ctx);
	flash_hash[0] = 0x61;
	cached_json = valid_json;
	report_frame(&hmd, 0, 1000000000);
	CHECK(hmd.touch_dev[0].have_calibration && hmd.touch_dev[0].cv1touch_calibration_gen == 1);
	CHECK(hmd.touch_dev[0].cv1touch_calibration_hash[0] == 0x61);

	/* Repeated swaps across cached and flash-downloaded calibrations. */
	for (int swap = 1; swap <= 4; swap++) {
		flash_hash[0] = (uint8_t)(0x61 + swap);
		if (swap % 2 == 1) {
			cached_json = valid_json;
		} else {
			cached_json = "{\"bad\":true}";
			radio_json = valid_json;
		}
		report_frame(&hmd, 0, 1000000000ull + (uint64_t)swap * 2000000000ull);
		CHECK(hmd.touch_dev[0].have_calibration);
		CHECK(!hmd.touch_dev[0].cv1touch_recheck_pending);
		CHECK(hmd.touch_dev[0].cv1touch_calibration_gen == (uint32_t)(1 + swap));
		CHECK(hmd.touch_dev[0].cv1touch_calibration_hash[0] == (uint8_t)(0x61 + swap));
		CHECK(tracker_creations == 1 + swap);
	}
	clear_retry_fixture(&hmd);
}
static void wake_recheck_failure_preserves_active_calibration_and_backs_off(void)
{
	ohmd_context ctx = {0};
	rift_hmd_t hmd;
	retry_fixture(&hmd, &ctx);
	flash_hash[0] = 0x71;
	cached_json = valid_json;
	report_frame(&hmd, 0, 1000000000);
	CHECK(hmd.touch_dev[0].have_calibration && hmd.touch_dev[0].cv1touch_calibration_gen == 1);

	/* Wake with radio failure: active calibration and hash stay intact. */
	hash_timeouts = 1;
	report_frame(&hmd, 0, 3000000000);
	CHECK(hmd.touch_dev[0].have_calibration);
	CHECK(hmd.touch_dev[0].cv1touch_recheck_pending);
	CHECK(hmd.touch_dev[0].cv1touch_calibration_gen == 1);
	CHECK(hmd.touch_dev[0].cv1touch_calibration_hash[0] == 0x71);
	CHECK(hmd.radio.cur_read_cmd == RIFT_RADIO_CMD_NONE);

	/* Recover after backoff with new hash. */
	hash_timeouts = 0;
	flash_hash[0] = 0x72;
	report_frame(&hmd, 0, 5000000000);
	CHECK(hmd.touch_dev[0].have_calibration);
	CHECK(!hmd.touch_dev[0].cv1touch_recheck_pending);
	CHECK(hmd.touch_dev[0].cv1touch_calibration_gen == 2);
	CHECK(hmd.touch_dev[0].cv1touch_calibration_hash[0] == 0x72);
	clear_retry_fixture(&hmd);
}
/* Idle-timeout management: the right hand's selected stream (still) and optionally a second
 * one, 2 ms apart, with the engine's outputs updated after each. */
static void idle_fixture(rift_hmd_t *hmd, ohmd_context *ctx, bool on)
{
	retry_fixture(hmd, ctx);
	ctx->cv1touch_config.manage_idle_timeout = on;
	ctx->cv1touch_config.controller_idle_timeout_s = 60;
	hmd->radio.device_in_progress = -1;
	hmd->handle = (hid_device *)(uintptr_t)1;
	hmd->sensor_config.keep_alive_interval = 60000;
	update_fixture = 1;
	flash_hash[0] = 0x81;
	cached_json = valid_json;
	idle_model = 1;
}
static void idle_run(rift_hmd_t *hmd, uint64_t from, uint64_t to, uint64_t step, bool other)
{
	for (uint64_t t = from; t < to; t += step) {
		stream_frame(hmd, t, (uint32_t)(t / 1000), 0, 80);
		if (other) stream_frame(hmd, t + 1000000ull, 7000000u + (uint32_t)(t / 1000), 0, 30);
		update_hmd_outputs(hmd, fake_time);
		CHECK(hmd->touch_dev[0].cv1touch_stream_gen == 1);
	}
}
/* The commands logged from index `from`: 'r'/'w' and value per entry, as a string like "r60 w1". */
static const char *idle_trace(int from)
{
	static char out[4096];
	out[0] = 0;
	for (int i = from; i < idle_count; i++) {
		size_t used = strlen(out);
		CHECK(idle_log[i].device == RIFT_TOUCH_CONTROLLER_RIGHT);
		snprintf(out + used, sizeof out - used, "%s%c%u%s", used ? " " : "", idle_log[i].write ? 'w' : 'r',
		         (unsigned)idle_log[i].value, idle_log[i].ok ? "" : "!");
	}
	return out;
}
#define S 1000000000ull
#define MS 1000000ull
static void idle_switch_off_sends_nothing(void)
{
	ohmd_context ctx = {0}; rift_hmd_t hmd;
	idle_fixture(&hmd, &ctx, false);
	idle_run(&hmd, 10 * S, 11 * S, 2 * MS, false);
	idle_run(&hmd, 13 * S, 20 * S, 2 * MS, true);
	idle_run(&hmd, 22 * S, 30 * S, 2 * MS, false);
	CHECK(idle_count == 0 && hmd.touch_dev[0].idle.seq == 0);
	clear_retry_fixture(&hmd);
}
static void idle_wake_reads_twice_and_keeps_the_configured_value(void)
{
	ohmd_context ctx = {0}; rift_hmd_t hmd;
	idle_fixture(&hmd, &ctx, true);
	ctx.cv1touch_config.controller_idle_timeout_s = 90;
	idle_value = 90;
	idle_run(&hmd, 10 * S, 11 * S, 2 * MS, false);
	CHECK(strcmp(idle_trace(0), "r90 r90") == 0);
	CHECK(!hmd.touch_dev[0].idle.verify && hmd.touch_dev[0].idle.target == 90);
	clear_retry_fixture(&hmd);
}
/* A custom timeout replaces what the controller holds, and a change reaches the awake hand. */
static void idle_custom_timeout_is_delivered_and_follows_changes(void)
{
	ohmd_context ctx = {0}; rift_hmd_t hmd;
	idle_fixture(&hmd, &ctx, true);
	idle_applies = 1;
	__atomic_store_n(&ctx.cv1touch_config.controller_idle_timeout_s, 300, __ATOMIC_RELAXED);
	idle_run(&hmd, 10 * S, 11 * S, 2 * MS, false);
	CHECK(strcmp(idle_trace(0), "r60 r60 w300 w300 r300 r300") == 0 && idle_value == 300);
	CHECK(strstr(diagnostics, "stay awake for 300 s") == NULL); /* nothing to report: no overlap */
	idle_run(&hmd, 11 * S, 12 * S, 2 * MS, false);
	CHECK(idle_count == 6);
	__atomic_store_n(&ctx.cv1touch_config.controller_idle_timeout_s, 120, __ATOMIC_RELAXED);
	idle_run(&hmd, 12 * S, 13 * S, 2 * MS, false);
	CHECK(strcmp(idle_trace(6), "r300 r300 w120 w120 r120 r120") == 0 && idle_value == 120);
	/* back to the default: close leaves it alone */
	__atomic_store_n(&ctx.cv1touch_config.controller_idle_timeout_s, 60, __ATOMIC_RELAXED);
	idle_run(&hmd, 13 * S, 14 * S, 2 * MS, false);
	CHECK(idle_value == 60 && idle_count == 18);
	restore_idle_timeouts(&hmd);
	CHECK(idle_count == 18);
	clear_retry_fixture(&hmd);
}
/* "Never" gives the hand the longest timeout when it wakes, delivers it again every 30 minutes while the
 * controller stays awake alone, restores it after an overlap, and gives the hand the firmware
 * default back at close. */
static void idle_never_is_refreshed_and_restored_to_the_default_at_close(void)
{
	ohmd_context ctx = {0}; rift_hmd_t hmd;
	idle_fixture(&hmd, &ctx, true);
	idle_applies = 1;
	ctx.cv1touch_config.controller_idle_timeout_s = 0;
	idle_run(&hmd, 10 * S, 11 * S, 2 * MS, false);
	CHECK(strcmp(idle_trace(0), "r60 r60 w86400 w86400 r86400 r86400") == 0 && idle_value == 86400);
	const uint64_t delivered = idle_log[5].t;
	idle_run(&hmd, 11 * S, 1809 * S, 500 * MS, false);
	CHECK(idle_count == 6);
	idle_run(&hmd, 1809 * S, 1812 * S, 2 * MS, false);
	CHECK(strcmp(idle_trace(6), "w86400 w86400 r86400 r86400") == 0);
	CHECK(idle_log[6].t >= delivered + 1800 * S && idle_log[6].t < delivered + 1800 * S + 10 * MS);

	/* two awake: shortened, never refreshed meanwhile; alone again: the longest value back */
	idle_run(&hmd, 1812 * S, 1813 * S, 2 * MS, true);
	CHECK(strcmp(idle_trace(10), "w1 w1") == 0 && idle_value == 1);
	idle_run(&hmd, 1813 * S, 1817 * S, 2 * MS, false);
	CHECK(strcmp(idle_trace(10), "w1 w1 r1 r1 w86400 w86400 r86400 r86400") == 0 && idle_value == 86400);
	CHECK(strstr(diagnostics, "again stay awake for 86400 s") != NULL);

	/* close: one quick write of the default to the hand heard just now, none to the other */
	idle_run(&hmd, 1817 * S, 1818 * S, 2 * MS, false);
	const int before = idle_count;
	hmd.touch_dev[1].cv1touch_last_active_ns = fake_time - 5 * S;
	restore_idle_timeouts(&hmd);
	CHECK(strcmp(idle_trace(before), "w60") == 0 && idle_value == 60);
	/* a radio still draining an abandoned command costs the close at most the bound */
	hmd.touch_dev[0].cv1touch_last_active_ns = fake_time;
	hmd.radio.discard_reply = true;
	hmd.radio.drain_next_poll = fake_time + S;
	const uint64_t closing = fake_time;
	restore_idle_timeouts(&hmd);
	CHECK(fake_time - closing >= IDLE_CLOSE_NS && fake_time - closing <= IDLE_CLOSE_NS + 2 * MS);
	CHECK(idle_count == before + 1);
	hmd.radio.discard_reply = false;
	clear_retry_fixture(&hmd);
}
static void idle_overlap_shortens_twice_every_five_seconds(void)
{
	ohmd_context ctx = {0}; rift_hmd_t hmd;
	idle_fixture(&hmd, &ctx, true);
	idle_run(&hmd, 10 * S, 11 * S, 2 * MS, false);
	CHECK(strcmp(idle_trace(0), "r60 r60") == 0);
	idle_run(&hmd, 11 * S, 15 * S + 900 * MS, 2 * MS, true);
	/* ... once the second stream has lasted 50 ms */
	CHECK(strcmp(idle_trace(2), "w1 w1") == 0);
	CHECK(idle_log[2].t >= 11 * S + 50 * MS && idle_log[2].t < 11 * S + 60 * MS);
	CHECK(strstr(diagnostics, "Right controller: two are awake at once") != NULL);
	idle_run(&hmd, 15 * S + 900 * MS, 16 * S + 100 * MS, 2 * MS, true);
	CHECK(strcmp(idle_trace(2), "w1 w1 w1 w1") == 0 && idle_log[4].t >= idle_log[3].t + 5 * S);
	clear_retry_fixture(&hmd);
}
static void idle_a_lone_message_of_another_controller_changes_nothing(void)
{
	ohmd_context ctx = {0}; rift_hmd_t hmd;
	idle_fixture(&hmd, &ctx, true);
	idle_run(&hmd, 10 * S, 11 * S, 2 * MS, false);
	stream_frame(&hmd, 11 * S + MS, 7000000u, 0, 30);
	idle_run(&hmd, 11 * S + 2 * MS, 13 * S, 2 * MS, false);
	CHECK(strcmp(idle_trace(0), "r60 r60") == 0 && !hmd.touch_dev[0].idle.verify);
	clear_retry_fixture(&hmd);
}
static void idle_short_write_is_repeated_until_it_reaches_the_hand(void)
{
	ohmd_context ctx = {0}; rift_hmd_t hmd;
	idle_fixture(&hmd, &ctx, true);
	idle_run(&hmd, 10 * S, 11 * S, 2 * MS, false);
	idle_fail_next = 3;
	idle_run(&hmd, 11 * S, 12 * S, 2 * MS, true);
	CHECK(strcmp(idle_trace(2), "w1! w1! w1! w1 w1") == 0);
	CHECK(idle_log[3].t >= idle_log[2].t + 10 * MS);
	clear_retry_fixture(&hmd);
}
/* Overlap from 11 s to 12 s with a controller that applies the short value. */
static void idle_shorten_then_part(rift_hmd_t *hmd, ohmd_context *ctx)
{
	idle_fixture(hmd, ctx, true);
	idle_applies = 1;
	idle_run(hmd, 10 * S, 11 * S, 2 * MS, false);
	idle_run(hmd, 11 * S, 12 * S, 2 * MS, true);
	CHECK(strcmp(idle_trace(0), "r60 r60 w1 w1") == 0 && idle_value == 1);
}
static void idle_restore_waits_for_settle_and_a_clean_window(void)
{
	ohmd_context ctx = {0}; rift_hmd_t hmd;
	idle_shorten_then_part(&hmd, &ctx);
	const uint64_t shortened = idle_log[3].t;
	/* Sparse messages: no clean window, even after the settle time. */
	idle_run(&hmd, 12 * S, 16 * S, 5 * MS, false);
	CHECK(idle_count == 4);
	idle_run(&hmd, 16 * S, 17 * S, 2 * MS, false);
	CHECK(strcmp(idle_trace(4), "r1 r1 w60 w60 r60 r60") == 0 && idle_log[4].t >= shortened + 3200 * MS);
	CHECK(idle_value == 60 && !hmd.touch_dev[0].idle.verify);
	CHECK(strstr(diagnostics, "Right controller: controllers of this hand again stay awake for 60 s") != NULL);
	idle_run(&hmd, 17 * S, 30 * S, 2 * MS, false);
	CHECK(idle_count == 10);
	clear_retry_fixture(&hmd);
}
static void idle_restore_stops_when_the_other_wakes(void)
{
	ohmd_context ctx = {0}; rift_hmd_t hmd;
	idle_shorten_then_part(&hmd, &ctx);
	uint64_t t = 12 * S;
	for (; idle_count == 4; t += 2 * MS) idle_run(&hmd, t, t + 1, 2 * MS, false);
	CHECK(strcmp(idle_trace(4), "r1") == 0);
	idle_run(&hmd, t, 17 * S, 2 * MS, true);
	CHECK(strcmp(idle_trace(4), "r1 w1 w1") == 0 && hmd.touch_dev[0].idle.verify);
	clear_retry_fixture(&hmd);
}
static void idle_commands_wait_for_haptics_and_calibration(void)
{
	/* Haptics on the other hand in flight for 20 ms. */
	ohmd_context ctx = {0}; rift_hmd_t hmd;
	pulse_fixture(&hmd, &ctx);
	ctx.cv1touch_config.manage_idle_timeout = true;
	ctx.cv1touch_config.controller_idle_timeout_s = 60;
	idle_model = 1;
	rift_touch_controller_t *touch = &hmd.touch_dev[0];
	pulses[0].delay = 20 * MS;
	pulse_request(&hmd, 1, .1f, 160, .2f);
	pulse_frame(&hmd, 1000);
	CHECK(pulse_count == 1 && pulse_active == 0 && idle_count == 0);
	touch->idle.verify = true;
	for (unsigned ms = 1002; ms < 1030; ms += 2) {
		touch->cv1touch_streams[0].host_ns = (uint64_t)ms * MS;
		pulse_frame(&hmd, ms);
		CHECK(idle_count == 0 || pulses[0].ack != 0);
	}
	CHECK(pulses[0].ack == 1020 * MS && strcmp(idle_trace(0), "r60 r60") == 0);
	CHECK(!touch->idle.verify);

	/* A calibration read of the same hand waiting for its status. */
	idle_fixture(&hmd, &ctx, true);
	radio_json = valid_json;
	cached_json = "{";
	touch->idle.verify = true;
	pending_polls = 3;
	CHECK(rift_touch_get_calibration(&ctx, &hmd.radio, touch->device_num, &touch->calibration,
	      &touch->calibration_state) == -EINPROGRESS);
	touch->cv1touch_streams[0].host_ns = fake_time;
	check_idle_timeout(&hmd, fake_time, touch);
	CHECK(idle_count == 0 && hash_reads == 0);
	int ret;
	while ((ret = rift_touch_get_calibration(&ctx, &hmd.radio, touch->device_num, &touch->calibration,
	        &touch->calibration_state)) == -EINPROGRESS) {
		check_idle_timeout(&hmd, fake_time, touch);
		CHECK(idle_count == 0);
	}
	CHECK(ret == 0 && hash_reads == 1 && flash_headers == 1);
	for (int i = 0; i < 4; i++) {
		fake_time += 50 * MS;
		touch->cv1touch_streams[0].host_ns = fake_time;
		check_idle_timeout(&hmd, fake_time, touch);
	}
	CHECK(strcmp(idle_trace(0), "r60 r60") == 0 && !touch->idle.verify);
	cached_json = valid_json;
	clear_retry_fixture(&hmd);
}
static void idle_wake_with_the_short_value_restores_it(void)
{
	ohmd_context ctx = {0}; rift_hmd_t hmd;
	idle_fixture(&hmd, &ctx, true);
	idle_value = 1;
	idle_applies = 1;
	idle_run(&hmd, 10 * S, 11 * S, 2 * MS, false);
	CHECK(strcmp(idle_trace(0), "r1 r1 w60 w60 r60 r60") == 0 && !hmd.touch_dev[0].idle.verify);
	clear_retry_fixture(&hmd);
}
static void idle_other_values_are_replaced(void)
{
	ohmd_context ctx = {0}; rift_hmd_t hmd;
	idle_fixture(&hmd, &ctx, true);
	idle_applies = 1;
	idle_value = 0x00101bf0;
	idle_run(&hmd, 10 * S, 11 * S, 2 * MS, false);
	CHECK(strcmp(idle_trace(0), "r1055728 r1055728 w60 w60 r60 r60") == 0);
	CHECK(hmd.touch_dev[0].idle.target == 60 && !hmd.touch_dev[0].idle.verify);
	clear_retry_fixture(&hmd);
}
static void idle_without_the_ops_stays_quiet(void)
{
	ohmd_context ctx = {0}; rift_hmd_t hmd;
	idle_fixture(&hmd, &ctx, true);
	hmd.radio.ops = &fake_radio_ops;
	uint32_t v;
	CHECK(rift_touch_get_idle_timeout(&ctx, &hmd.radio, RIFT_TOUCH_CONTROLLER_RIGHT, &v) == -ENOSYS);
	CHECK(rift_touch_set_idle_timeout(&ctx, &hmd.radio, RIFT_TOUCH_CONTROLLER_RIGHT, 1) == -ENOSYS);
	rift_touch_controller_t *touch = &hmd.touch_dev[0];
	touch->idle.verify = true;
	for (int i = 0; i < 10; i++) {
		fake_time += 10 * MS;
		touch->cv1touch_streams[0].host_ns = fake_time;
		touch->cv1touch_streams[1].host_ns = i < 5 ? fake_time : 0;
		check_idle_timeout(&hmd, fake_time, touch);
	}
	CHECK(hid_sends == 0 && ops_drains == 0 && ops_abandons == 0 && hmd.radio.cur_read_cmd == RIFT_RADIO_CMD_NONE);
	clear_retry_fixture(&hmd);
}
static void idle_timeout_management(void)
{
	idle_switch_off_sends_nothing();
	idle_wake_reads_twice_and_keeps_the_configured_value();
	idle_custom_timeout_is_delivered_and_follows_changes();
	idle_never_is_refreshed_and_restored_to_the_default_at_close();
	idle_overlap_shortens_twice_every_five_seconds();
	idle_a_lone_message_of_another_controller_changes_nothing();
	idle_short_write_is_repeated_until_it_reaches_the_hand();
	idle_restore_waits_for_settle_and_a_clean_window();
	idle_restore_stops_when_the_other_wakes();
	idle_commands_wait_for_haptics_and_calibration();
	idle_wake_with_the_short_value_restores_it();
	idle_other_values_are_replaced();
	idle_without_the_ops_stays_quiet();
	idle_model = 0;
}
static void write_le16(unsigned char *p, uint16_t v)
{
	p[0] = (unsigned char)(v & 0xffu);
	p[1] = (unsigned char)((v >> 8) & 0xffu);
}
static void write_le32(unsigned char *p, uint32_t v)
{
	p[0] = (unsigned char)(v & 0xffu);
	p[1] = (unsigned char)((v >> 8) & 0xffu);
	p[2] = (unsigned char)((v >> 16) & 0xffu);
	p[3] = (unsigned char)((v >> 24) & 0xffu);
}
static void make_cv1_sensor_report(unsigned char buf[64], uint8_t num_samples, uint32_t timestamp,
    uint16_t exposure_count, uint32_t exposure_ts, uint8_t led_phase)
{
	memset(buf, 0, 64);
	buf[0] = 0x0b; /* CV1 sensor report ID */
	buf[3] = num_samples;
	write_le32(buf + 8, timestamp);
	buf[57] = led_phase;
	write_le16(buf + 58, exposure_count);
	write_le32(buf + 60, exposure_ts);
}
static int fake_wait_last_ms, fake_wait_calls;
static int fake_idle_wait_read_report(rift_hmd_radio_state *radio, unsigned char *data, int length, int timeout_ms)
{
	(void)radio; (void)data; (void)length;
	if (timeout_ms > 0) {
		fake_wait_last_ms = timeout_ms;
		fake_wait_calls++;
		fake_time += (uint64_t)timeout_ms * 1000000ull;
	}
	return 0;
}
static int fake_hmd_report_cb_count;
static uint32_t fake_hmd_report_cb_last_ts;
static void fake_hmd_report_cb(void *user, int source, uint64_t host_ns, const uint8_t *data, int len)
{
	(void)user; (void)host_ns;
	CHECK(source == OHMD_CV1TOUCH_REPORT_HMD && len == 64);
	fake_hmd_report_cb_count++;
	fake_hmd_report_cb_last_ts = (uint32_t)data[8] | ((uint32_t)data[9] << 8) | ((uint32_t)data[10] << 16) | ((uint32_t)data[11] << 24);
}
static void hmd_exposure_cache_and_adaptive_radio_wait(void)
{
	ohmd_context ctx = {0};
	rift_hmd_t hmd;
	retry_fixture(&hmd, &ctx);
	hmd.tracked_dev = NULL;
	allow_exposure_callbacks = 1;
	exposure_callbacks = 0;

	/* With tracked_dev == NULL, duplicate exposure_count values skip tracker lock calls. */
	unsigned char buf[64];
	make_cv1_sensor_report(buf, 2, 100000, 7, 99500, 3);
	handle_tracker_sensor_msg(&hmd, 1000000000ull, buf, 64);
	CHECK(exposure_callbacks == 1 && last_exposure_cb_count == 7 && last_exposure_ts == 99500);
	CHECK(last_exposure_phase == 3 && last_exposure_hmd_ts == 100000);

	for (uint32_t i = 1; i <= 18; i++) {
		make_cv1_sensor_report(buf, 2, 100000 + i * 2000, 7, 99500, 3);
		handle_tracker_sensor_msg(&hmd, 1000000000ull + i * 2000000ull, buf, 64);
	}
	CHECK(exposure_callbacks == 1);

	make_cv1_sensor_report(buf, 2, 140000, 8, 139000, 4);
	handle_tracker_sensor_msg(&hmd, 1040000000ull, buf, 64);
	CHECK(exposure_callbacks == 2 && last_exposure_cb_count == 8 && last_exposure_ts == 139000);
	CHECK(last_exposure_phase == 4 && last_exposure_hmd_ts == 139000);
	allow_exposure_callbacks = 0;

	/* Adaptive radio wait stays at base unless sensors, controllers, haptics, and radio ops are idle. */
	ctx.cv1touch_config.radio_wait_ms = 2;
	fake_images_unwanted = true;
	fake_time = 10 * S;
	CHECK(effective_radio_wait_ms(&hmd, fake_time) == CV1TOUCH_IDLE_RADIO_WAIT_MS);

	/* Images wanted keeps base wait for sub-2 ms exposure timestamp accuracy. */
	fake_images_unwanted = false;
	CHECK(effective_radio_wait_ms(&hmd, fake_time) == 2);
	fake_images_unwanted = true;

	/* Recently active controller keeps base wait until 1 s after last activity. */
	hmd.touch_dev[0].cv1touch_last_active_ns = fake_time - 500 * MS;
	CHECK(effective_radio_wait_ms(&hmd, fake_time) == 2);
	CHECK(effective_radio_wait_ms(&hmd, fake_time + 500 * MS) == CV1TOUCH_IDLE_RADIO_WAIT_MS);
	hmd.touch_dev[0].cv1touch_last_active_ns = 0;

	/* Haptics, calibration reads, idle-timeout ops, or HMD tracking keep base wait. */
	hmd.touch_dev[1].haptic_state.dirty = true;
	CHECK(effective_radio_wait_ms(&hmd, fake_time) == 2);
	hmd.touch_dev[1].haptic_state.dirty = false;

	hmd.touch_dev[0].cv1touch_recheck_pending = true;
	CHECK(effective_radio_wait_ms(&hmd, fake_time) == 2);
	hmd.touch_dev[0].cv1touch_recheck_pending = false;

	hmd.touch_dev[0].idle.pending = true;
	CHECK(effective_radio_wait_ms(&hmd, fake_time) == 2);
	hmd.touch_dev[0].idle.pending = false;

	hmd.tracked_dev = (rift_tracked_device *)(uintptr_t)1;
	CHECK(effective_radio_wait_ms(&hmd, fake_time) == 2);
	hmd.tracked_dev = NULL;

	ctx.cv1touch_config.radio_wait_ms = 0;
	CHECK(effective_radio_wait_ms(&hmd, fake_time) == 0);
	ctx.cv1touch_config.radio_wait_ms = 25;
	CHECK(effective_radio_wait_ms(&hmd, fake_time) == 25);

	/* After a 20 ms idle radio wait, update_hmd drains all 20 queued HMD reports in one pass
	 * instead of aborting after the oldest report because the 5 ms drain cap counted the wait. */
	static const rift_hmd_radio_ops idle_wait_ops = {
		.read_report = fake_idle_wait_read_report,
	};
	ctx.cv1touch_config.radio_wait_ms = 2;
	ctx.cv1touch_report_cb = fake_hmd_report_cb;
	fake_wait_last_ms = 0;
	fake_wait_calls = 0;
	fake_hmd_report_cb_count = 0;
	fake_hmd_report_cb_last_ts = 0;
	fake_hmd_queue_len = 20;
	fake_hmd_queue_idx = 0;
	for (int i = 0; i < 20; i++)
		make_cv1_sensor_report(fake_hmd_queue[i], 2, 200000u + (uint32_t)i * 1000u, 8, 139000, 4);
	hmd.handle = (hid_device *)(uintptr_t)1;
	hmd.radio_handle = (hid_device *)(uintptr_t)2;
	hmd.radio.ops = &idle_wait_ops;
	hmd.sensor_config.keep_alive_interval = 60000;
	update_fixture = 1;
	hmd.last_keep_alive = ohmd_get_tick();
	update_hmd(&hmd);
	update_fixture = 0;
	ctx.cv1touch_report_cb = NULL;
	fake_hmd_queue_len = 0;
	fake_hmd_queue_idx = 0;
	CHECK(fake_wait_calls == 1 && fake_wait_last_ms == CV1TOUCH_IDLE_RADIO_WAIT_MS);
	CHECK(fake_hmd_report_cb_count == 20);
	CHECK(fake_hmd_report_cb_last_ts == 219000u);
	fake_images_unwanted = false;
	clear_retry_fixture(&hmd);
}
#undef S
#undef MS
int main(int argc, char **argv)
{
	CHECK(argc <= 2);
	if (argc == 1 || strcmp(argv[1], "drain") == 0) a_busy_drain_is_shared_and_spaced_between_reports();
	if (argc == 1 || strcmp(argv[1], "drain_slow") == 0) slow_or_failed_drain_polls_wait_from_completion();
	if (argc == 1 || strcmp(argv[1], "drain_notice") == 0) a_long_drain_warns_once_and_a_later_drain_can_warn_again();
	if (argc == 1 || strcmp(argv[1], "wake") == 0) one_wake_up_timeout_recovers_without_a_warning();
	if (argc == 1 || strcmp(argv[1], "wake_reason") == 0) repeated_timeouts_warn_after_the_second_failure_in_plain_words();
	if (argc == 1 || strcmp(argv[1], "hotswap") == 0) {
		wake_recheck_same_hash_skips_download_and_preserves_tracking();
		wake_recheck_different_hash_swaps_calibration_and_resets_time();
		wake_recheck_failure_preserves_active_calibration_and_backs_off();
		a_silent_selected_stream_times_out_to_the_other();
		a_picked_up_controller_with_another_hash_is_confirmed_during_the_overlap();
		the_parked_controllers_hash_stays_ambiguous_until_it_sleeps();
		overlapping_hand_does_not_disturb_other_radio_owner();
		unverified_stream_does_not_update_buttons();
		a_third_stream_keeps_the_overlap_ambiguous();
		a_switch_during_the_read_leaves_it_unconfirmed();
		a_third_stream_during_the_read_invalidates_and_rejects_it();
		unverified_switch_back_clears_parked_identity();
		overlap_swap_zero_skew_is_caught_by_periodic_recheck();
	}
	if (argc == 1 || strcmp(argv[1], "parser") == 0)
		parser_failures_release_the_copy();
	if (argc == 1 || strcmp(argv[1], "cache") == 0) {
		rejected_cache_and_invalid_radio_release_buffers();
		cached_success_releases_both_buffers();
	}
	if (argc == 1 || strcmp(argv[1], "radio") == 0)
		radio_storage_is_borrowed_even_on_failure();
	if (argc == 1 || strcmp(argv[1], "leds") == 0) {
		late_failures_leave_the_previous_calibration_unchanged();
		test_led_count_limit();
	}
	if (argc == 1 || strcmp(argv[1], "fallback") == 0)
		corrupt_cache_falls_back_to_the_radio();
	if (argc == 1 || strcmp(argv[1], "retry") == 0) {
		flash_allocation_failure_keeps_the_previous_buffer();
		terminal_failures_back_off_and_recover();
		transport_failures_report_each_change_once();
		the_other_hand_can_load_while_a_failed_hand_waits();
		pending_and_busy_commands_continue_on_the_next_report();
	}
	if (argc == 1 || strcmp(argv[1], "slow") == 0) slow_failures_wait_from_completion();
	if (argc == 1 || strcmp(argv[1], "naps") == 0) naps_do_not_reset_failure_history();
	if (argc == 1 || strcmp(argv[1], "identity") == 0) {
		another_hash_can_use_its_valid_cache();
		a_truncated_hash_reply_does_not_confirm_an_identity_change();
		a_new_hash_is_observed_at_the_capped_retry();
	}
	if (argc == 1 || strcmp(argv[1], "cache_alloc") == 0) a_cache_allocation_failure_is_not_quarantined();
	if (argc == 1 || strcmp(argv[1], "pending") == 0) pending_reads_finish_or_expire_without_reports(0);
	if (argc == 1 || strcmp(argv[1], "deadline") == 0) {
		pending_reads_finish_or_expire_without_reports(1);
		a_command_that_finished_during_a_stall_is_not_abandoned();
		a_failed_drain_is_reported_as_itself();
	}
	if (argc == 1 || strcmp(argv[1], "status") == 0) {
		short_status_does_not_fetch_stale_data_or_confirm_haptics();
		a_failed_haptics_status_leaves_no_reply_for_the_next_command();
	}
	if (argc == 1 || strcmp(argv[1], "errno") == 0) stale_numeric_errno_does_not_poison_valid_calibration();
	if (argc == 1 || strcmp(argv[1], "reader_oom") == 0) cache_reader_oom_uses_the_backoff();
	if (argc == 1 || strcmp(argv[1], "hid_error") == 0) hid_failures_report_io_instead_of_permissions();
	if (argc == 1 || strcmp(argv[1], "nodes") == 0) node_allocation_failures_unwind_and_retry_the_cache();
	if (argc == 1 || strcmp(argv[1], "roots") == 0) a_missing_root_is_not_a_successful_parse();
	if (argc == 1 || strcmp(argv[1], "schema") == 0) required_decoder_fields_are_validated();
	if (argc == 1 || strcmp(argv[1], "root_cache") == 0) an_empty_cached_root_preserves_the_model_and_falls_back();
	if (argc == 1 || strcmp(argv[1], "root_radio") == 0) an_empty_radio_root_uses_the_backoff();
	if (argc == 1 || strcmp(argv[1], "download") == 0) a_long_download_keeps_making_validated_progress();
	if (argc == 1 || strcmp(argv[1], "resync") == 0) recovery_drains_before_sending_and_leaves_no_extra_reply();
	if (argc == 1 || strcmp(argv[1], "optional") == 0) optional_factory_fields_keep_the_upstream_defaults();
	if (argc == 1 || strcmp(argv[1], "diagnostics") == 0) {
		failure_diagnostics_name_the_hand_source_field_and_next_step();
		a_failed_cache_save_keeps_the_calibration();
	}
	CHECK(argc == 1 || strcmp(argv[1], "haptics") == 0 || strcmp(argv[1], "leds") == 0 || strcmp(argv[1], "parser") == 0 ||
	      strcmp(argv[1], "cache") == 0 || strcmp(argv[1], "radio") == 0 ||
	      strcmp(argv[1], "fallback") == 0 || strcmp(argv[1], "retry") == 0 ||
	      strcmp(argv[1], "slow") == 0 || strcmp(argv[1], "naps") == 0 ||
	      strcmp(argv[1], "identity") == 0 || strcmp(argv[1], "cache_alloc") == 0 ||
	      strcmp(argv[1], "pending") == 0 || strcmp(argv[1], "deadline") == 0 ||
	      strcmp(argv[1], "status") == 0 ||
	      strcmp(argv[1], "errno") == 0 ||
	      strcmp(argv[1], "reader_oom") == 0 ||
	      strcmp(argv[1], "hid_error") == 0 ||
	      strcmp(argv[1], "nodes") == 0 ||
	      strcmp(argv[1], "roots") == 0 ||
	      strcmp(argv[1], "schema") == 0 ||
	      strcmp(argv[1], "root_cache") == 0 ||
	      strcmp(argv[1], "root_radio") == 0 ||
	      strcmp(argv[1], "download") == 0 ||
	      strcmp(argv[1], "resync") == 0 ||
	      strcmp(argv[1], "optional") == 0 ||
	      strcmp(argv[1], "diagnostics") == 0 ||
	      strcmp(argv[1], "drain") == 0 || strcmp(argv[1], "drain_slow") == 0 || strcmp(argv[1], "drain_notice") == 0 ||
	      strcmp(argv[1], "wake") == 0 || strcmp(argv[1], "wake_reason") == 0 ||
	      strcmp(argv[1], "hotswap") == 0 ||
	      strcmp(argv[1], "ops") == 0 || strcmp(argv[1], "idle") == 0 ||
	      strcmp(argv[1], "external") == 0);
	if (argc == 1 || strcmp(argv[1], "haptics") == 0) haptics_confirm_only_the_wanted_state();
	if (argc == 1 || strcmp(argv[1], "ops") == 0) {
		another_radio_carries_calibration_and_haptics();
		hmd_exposure_cache_and_adaptive_radio_wait();
	}
	if (argc == 1 || strcmp(argv[1], "idle") == 0) idle_timeout_management();
	if (argc == 1 || strcmp(argv[1], "external") == 0) a_radio_the_caller_serves_replaces_the_headset();
	puts("test_touch_calibration: ok");
	return 0;
}
