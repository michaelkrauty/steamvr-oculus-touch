// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 michaelkrauty
/* Touch activity reaches the daemon from both production readers: the engine's radio report
 * handler (reader 0) and the radio thread's decoder (reader 1), empty sleep beacons included.
 * A unity build of the engine with its tracker, radio commands and HID stubbed; no devices. */
#include "rift.c"
#include "test_util.h"
#include "omath.c"
#include "packet.c"
#include "openhmd.c"

double ohmd_get_tick(void) { return 0; }
uint64_t ohmd_monotonic_get(ohmd_context *ctx) { (void)ctx; return 0; }
ohmd_mutex *ohmd_create_mutex(ohmd_context *ctx) { (void)ctx; return (ohmd_mutex *)(uintptr_t)1; }
void ohmd_destroy_mutex(ohmd_mutex *mutex) { (void)mutex; }
void ohmd_lock_mutex(ohmd_mutex *mutex) { (void)mutex; }
void ohmd_unlock_mutex(ohmd_mutex *mutex) { (void)mutex; }
rift_tracked_device *rift_tracker_add_device(rift_tracker_ctx *tracker, int id,
    posef *imu, posef *model, rift_leds *leds, rift_tracked_device_imu_calibration *calibration)
{
	(void)tracker; (void)id; (void)imu; (void)model; (void)leds; (void)calibration;
	CHECK(false);
	return NULL;
}
int rift_touch_get_calibration(ohmd_context *ctx, rift_hmd_radio_state *radio, int device_num,
    rift_touch_calibration *calibration, rift_touch_calibration_state *state)
{
	(void)ctx; (void)radio; (void)device_num; (void)calibration; (void)state;
	return -1; /* no answer from the controller: nothing decoded but the beacon */
}
int rift_touch_get_calibration_if_changed(ohmd_context *ctx, rift_hmd_radio_state *radio, int device_num,
    const uint8_t *current_hash, rift_touch_calibration *calibration, rift_touch_calibration_state *state)
{
	(void)current_hash;
	return rift_touch_get_calibration(ctx, radio, device_num, calibration, state);
}
static int imu_updates;
void rift_tracked_device_imu_update(rift_tracked_device *dev, uint64_t local_ts, uint32_t device_ts,
    float dt, const vec3f *ang_vel, const vec3f *accel, const vec3f *mag_field)
{
	(void)dev; (void)local_ts; (void)device_ts; (void)dt; (void)ang_vel; (void)accel; (void)mag_field;
	imu_updates++;
}

static struct {
	int n, reader[8], device[8];
	uint64_t host[8];
	bool asleep[8];
	float gyro_squared[8];
} seen;

static void record(void *user, int reader, int device, uint64_t device_ns, uint64_t host, bool asleep,
    float gyro_squared)
{
	(void)device_ns;
	CHECK(user == &seen && seen.n < 8);
	int n = seen.n++;
	seen.reader[n] = reader;
	seen.device[n] = device;
	seen.host[n] = host;
	seen.asleep[n] = asleep;
	seen.gyro_squared[n] = gyro_squared;
}

/* A radio report holding one Touch message: empty (a sleep beacon) or an IMU sample turning
 * about z. */
static void report(unsigned char out[RIFT_RADIO_REPORT_SIZE], int device_type, bool sample)
{
	memset(out, 0, RIFT_RADIO_REPORT_SIZE);
	out[0] = RIFT_RADIO_REPORT_ID;
	out[3] = 0x1c;
	out[5] = device_type;
	if (sample) {
		out[7] = 0x10;  /* timestamp 4096 µs */
		out[15] = 0x08; /* accel[2] 2048: 1 g */
		out[21] = 0x40; /* gyro[2] 16384: about 17 rad/s */
	}
}

static void calibrate(rift_touch_controller_t *t)
{
	for (int i = 0; i < 3; i++) {
		t->calibration.accel_matrix[i][i] = 1.0f;
		t->calibration.gyro_matrix[i][i] = 1.0f;
	}
	uint8_t hash[16] = {1};
	touch_publish_calibration(t, NULL, hash, NULL);
}

static void engine_reader_reports_beacons_and_samples(void)
{
	ohmd_context ctx = {0};
	ohmd_cv1touch_set_activity_callback(&ctx, record, &seen);
	rift_hmd_t hmd = {0};
	hmd.ctx = &ctx;
	hmd.touch_dev[0].base.id = 1;
	hmd.touch_dev[1].base.id = 2;
	memset(&seen, 0, sizeof seen);
	unsigned char buf[RIFT_RADIO_REPORT_SIZE];
	report(buf, RIFT_TOUCH_CONTROLLER_LEFT, false);
	handle_rift_radio_report(&hmd, 100, buf, sizeof buf);
	CHECK(seen.n == 1 && seen.reader[0] == 0 && seen.device[0] == 2 && seen.asleep[0]);
	CHECK(seen.host[0] == 100);
	/* Without its calibration a sample is not decoded: no activity. */
	report(buf, RIFT_TOUCH_CONTROLLER_RIGHT, true);
	handle_rift_radio_report(&hmd, 102, buf, sizeof buf);
	CHECK(seen.n == 1);
	calibrate(&hmd.touch_dev[0]);
	handle_rift_radio_report(&hmd, 104, buf, sizeof buf);
	CHECK(seen.n == 2 && seen.reader[1] == 0 && seen.device[1] == 1 && !seen.asleep[1]);
	CHECK(seen.host[1] == 104 && seen.gyro_squared[1] > 0.0f && imu_updates == 1);
}

static void radio_decoder_reports_beacons_before_the_calibration(void)
{
	ohmd_context ctx = {0};
	ohmd_cv1touch_set_activity_callback(&ctx, record, &seen);
	rift_hmd_t hmd = {0};
	hmd.ctx = &ctx;
	struct ohmd_cv1touch_radio_decoder dec = {.hmd = &hmd};
	dec.touch[0].base.id = 1;
	dec.touch[1].base.id = 2;
	memset(&seen, 0, sizeof seen);
	unsigned char buf[RIFT_RADIO_REPORT_SIZE];
	ohmd_cv1touch_controller out[2];
	/* A beacon is activity even before the engine has the controller's calibration. */
	report(buf, RIFT_TOUCH_CONTROLLER_RIGHT, false);
	CHECK(ohmd_cv1touch_radio_decode(&dec, buf, sizeof buf, 200, out) == 0);
	CHECK(seen.n == 1 && seen.reader[0] == 1 && seen.device[0] == 1 && seen.asleep[0]);
	CHECK(seen.host[0] == 200);
	report(buf, RIFT_TOUCH_CONTROLLER_LEFT, true);
	CHECK(ohmd_cv1touch_radio_decode(&dec, buf, sizeof buf, 202, out) == 0);
	CHECK(seen.n == 1);
	calibrate(&hmd.touch_dev[1]);
	CHECK(ohmd_cv1touch_radio_decode(&dec, buf, sizeof buf, 204, out) == 1);
	CHECK(seen.n == 2 && seen.reader[1] == 1 && seen.device[1] == 2 && !seen.asleep[1]);
	CHECK(seen.host[1] == 204 && seen.gyro_squared[1] > 0.0f);
	CHECK(out[0].received_host_ns == 204 && out[0].device_id == 2);
}

/* A right-hand sample on clock `ts` turning at `gyro_z` raw, with a battery reading. */
static void stream_report(unsigned char out[RIFT_RADIO_REPORT_SIZE], uint32_t ts, int16_t gyro_z, uint8_t battery)
{
	report(out, RIFT_TOUCH_CONTROLLER_RIGHT, true);
	memcpy(out + 6, &ts, 4);
	memcpy(out + 20, &gyro_z, 2);
	out[28] = RIFT_TOUCH_CONTROLLER_ADC_BATTERY;
	out[29] = battery;
}

/* Both readers see every report of two interleaved controllers in one slot; they take one
 * selection from the engine's controller, and a new generation restarts the decoder's clock. */
static void both_readers_follow_one_selection(void)
{
	ohmd_context ctx = {0};
	rift_hmd_t hmd = {0};
	hmd.ctx = &ctx;
	hmd.touch_dev[0].base.id = 1;
	hmd.touch_dev[1].base.id = 2;
	calibrate(&hmd.touch_dev[0]);
	struct ohmd_cv1touch_radio_decoder dec = {.hmd = &hmd};
	dec.touch[0].base.id = 1;
	dec.touch[1].base.id = 2;
	rift_touch_controller_t *engine = &hmd.touch_dev[0];
	unsigned char buf[RIFT_RADIO_REPORT_SIZE];
	ohmd_cv1touch_controller out[2];
	imu_updates = 0;
	int selected = 0, switched = 0;
	for (int k = 0; k < 300; k++) {
		uint64_t t = 1000000000ull + (uint64_t)k * 2000000ull;
		/* the selected controller, still; the decoder's copy lands a little later */
		stream_report(buf, 1000000u + (uint32_t)k * 2000u, 0, 77);
		handle_rift_radio_report(&hmd, t, buf, sizeof buf);
		int n = ohmd_cv1touch_radio_decode(&dec, buf, sizeof buf, t + 50000, out);
		CHECK(n == (switched ? 0 : 1));
		selected += n;
		if (n)
			CHECK(out[0].received_host_ns == t + 50000);
		/* the other, turning */
		stream_report(buf, 5000000u + (uint32_t)k * 2000u, 8000, 33);
		handle_rift_radio_report(&hmd, t + 1000000ull, buf, sizeof buf);
		CHECK(ohmd_cv1touch_radio_decode(&dec, buf, sizeof buf, t + 1050000, out) == 0);
		CHECK(engine->cv1touch_overlap);
		if (!switched && engine->cv1touch_stream_gen == 2)
			switched = k;
		CHECK(dec.touch[0].cv1touch_reader_gen == engine->cv1touch_stream_gen);
	}
	CHECK(switched >= 149 && switched <= 152 && engine->cv1touch_unverified);
	CHECK(selected == switched + 1 && imu_updates == selected);
	CHECK(engine->cv1touch_battery == 33);
	CHECK(!dec.touch[0].time_valid);

	/* Once the engine confirms the new controller, the decoder's first sample of it starts a
	 * new clock: no interval across the two controllers' timestamps. */
	engine->cv1touch_verify_seq = engine->cv1touch_select_seq;
	calibrate(engine);
	CHECK(!engine->cv1touch_unverified);
	uint32_t ts = 5000000u + 300u * 2000u;
	stream_report(buf, ts, 8000, 33);
	CHECK(ohmd_cv1touch_radio_decode(&dec, buf, sizeof buf, 1601050000ull, out) == 1);
	CHECK(out[0].device_time_ns == rift_device_time_next(0, 0, ts - 2000));
	CHECK(dec.touch[0].last_timestamp == ts);
}

/* The engine reader trails the radio thread by 50-200 ms: its late copies are the same
 * stream, never another controller. */
static void a_lagging_reader_sees_one_stream(void)
{
	ohmd_context ctx = {0};
	rift_hmd_t hmd = {0};
	hmd.ctx = &ctx;
	hmd.touch_dev[0].base.id = 1;
	hmd.touch_dev[1].base.id = 2;
	calibrate(&hmd.touch_dev[0]);
	struct ohmd_cv1touch_radio_decoder dec = {.hmd = &hmd};
	dec.touch[0].base.id = 1;
	dec.touch[1].base.id = 2;
	rift_touch_controller_t *engine = &hmd.touch_dev[0];
	unsigned char buf[RIFT_RADIO_REPORT_SIZE];
	ohmd_cv1touch_controller out[2];
	imu_updates = 0;
	int engine_next = 0;
	for (int k = 0; k < 1000; k++) {
		uint64_t t = 1000000000ull + (uint64_t)k * 2000000ull;
		stream_report(buf, 1000000u + (uint32_t)k * 2000u, k % 50 < 25 ? 8000 : 0, 77);
		CHECK(ohmd_cv1touch_radio_decode(&dec, buf, sizeof buf, t, out) == 1);
		/* the engine's copy of a message 25 to 100 messages old, stamped now */
		int lag = 25 + (k / 100) % 4 * 25;
		for (; engine_next <= k - lag; engine_next++) {
			stream_report(buf, 1000000u + (uint32_t)engine_next * 2000u,
			        engine_next % 50 < 25 ? 8000 : 0, 77);
			handle_rift_radio_report(&hmd, t, buf, sizeof buf);
		}
		CHECK(engine->cv1touch_stream_gen == 1 && !engine->cv1touch_overlap);
		CHECK(engine->cv1touch_crowded_ns == 0 && !engine->cv1touch_unverified);
	}
	CHECK(imu_updates == engine_next);
}

/* Two awake same-hand controllers whose MCU clocks are only 100 ms apart must never be merged
 * as trailing reader copies: the trailing controller splits into a second overlapping stream
 * with zero negative sample intervals, and takes over cleanly when it turns. */
static void trailing_clock_controller_is_never_merged_as_copy(void)
{
	ohmd_context ctx = {0};
	rift_hmd_t hmd = {0};
	hmd.ctx = &ctx;
	hmd.touch_dev[0].base.id = 1;
	hmd.touch_dev[1].base.id = 2;
	calibrate(&hmd.touch_dev[0]);
	struct ohmd_cv1touch_radio_decoder dec = {.hmd = &hmd};
	dec.touch[0].base.id = 1;
	dec.touch[1].base.id = 2;
	rift_touch_controller_t *engine = &hmd.touch_dev[0];
	unsigned char buf[RIFT_RADIO_REPORT_SIZE];
	ohmd_cv1touch_controller out[2];
	imu_updates = 0;
	uint64_t prev_dev_ns = 0;
	int switched = 0;
	for (int k = 0; k < 300; k++) {
		uint64_t t = 1000000000ull + (uint64_t)k * 2000000ull;
		/* Controller A (selected, still) at 10,000,000 us */
		stream_report(buf, 10000000u + (uint32_t)k * 2000u, 0, 80);
		int n = ohmd_cv1touch_radio_decode(&dec, buf, sizeof buf, t, out);
		handle_rift_radio_report(&hmd, t + 50000, buf, sizeof buf);
		CHECK(n == (switched ? 0 : 1));
		if (n) {
			CHECK(out[0].device_time_ns > prev_dev_ns);
			prev_dev_ns = out[0].device_time_ns;
		}
		/* Controller B (turning) trailing A by only 100 ms at 9,900,000 us, 1 ms later */
		stream_report(buf, 9900000u + (uint32_t)k * 2000u, 8000, 40);
		CHECK(ohmd_cv1touch_radio_decode(&dec, buf, sizeof buf, t + 1000000ull, out) == 0);
		handle_rift_radio_report(&hmd, t + 1050000ull, buf, sizeof buf);
		CHECK(engine->cv1touch_overlap);
		if (!switched && engine->cv1touch_stream_gen == 2)
			switched = k;
	}
	CHECK(switched >= 149 && switched <= 152 && engine->cv1touch_unverified);
	CHECK(imu_updates == switched + 1);
	CHECK(engine->cv1touch_battery == 40);
}

/* Independent MCU clocks with timestamps advancing at host rate. */
static cv1touch_selection select_sample(rift_touch_controller_t *t, int stream, uint64_t ns,
        int gyro, int buttons, int reader)
{
	pkt_rift_radio_message m = {0};
	m.touch.timestamp = (uint32_t)(ns / 1000) + (stream ? 10000000u : 1000000u);
	m.touch.gyro[0] = gyro;
	m.touch.buttons = buttons;
	return touch_select(t, reader, &m, ns);
}

static void selector_takeovers_and_liveness(void)
{
	const uint64_t sec = 1000000000ull;
	rift_touch_controller_t t = {0};
	select_sample(&t, 0, sec, 0, 0, 0);
	select_sample(&t, 1, sec + 1000000, 0, 0, 0);
	CHECK(select_sample(&t, 0, 6 * sec - 1, 0, 0, 0).overlap);
	CHECK(!select_sample(&t, 0, 6 * sec + 1000000, 0, 0, 0).overlap);
	CHECK(t.cv1touch_stream_gen == 1);

	/* A new button edge on the parked controller takes over, but a held button does not
	 * cause a switch back after the other controller moves. */
	CHECK(select_sample(&t, 1, 7 * sec, 500, 1, 0).accept);
	CHECK(t.cv1touch_stream_gen == 2 && t.cv1touch_unverified);
	CHECK(!select_sample(&t, 0, 7 * sec + 1, 0, 0, 0).accept);
	CHECK(t.cv1touch_stream_gen == 2);

	memset(&t, 0, sizeof t);
	select_sample(&t, 0, sec, 0, 0, 0);
	select_sample(&t, 1, sec + 1000000, 0, 0, 0);
	CHECK(!select_sample(&t, 1, 4 * sec - 1000, 300, 0, 0).accept);
	CHECK(select_sample(&t, 1, 4 * sec, 300, 0, 0).accept);

	/* A moving selected stream resists bouncing to a still parked stream for 15 s. */
	memset(&t, 0, sizeof t);
	select_sample(&t, 0, sec, 300, 0, 0);
	select_sample(&t, 1, 2 * sec, 0, 0, 0);
	CHECK(!select_sample(&t, 1, 16 * sec - 1000, 0, 0, 0).accept);
	CHECK(select_sample(&t, 1, 16 * sec, 0, 0, 0).accept);

	/* A still selected stream that goes to sleep hands off to a still survivor after 3 s. */
	memset(&t, 0, sizeof t);
	select_sample(&t, 0, sec, 0, 0, 0);
	select_sample(&t, 0, 2 * sec, 0, 0, 0);
	select_sample(&t, 1, 2 * sec + 1000000, 0, 0, 0);
	CHECK(!select_sample(&t, 1, 5 * sec - 1000, 0, 0, 0).accept);
	CHECK(select_sample(&t, 1, 5 * sec, 0, 0, 0).accept);
}

static void selector_rocking_and_button_edges(void)
{
	const uint64_t sec = 1000000000ull;
	rift_touch_controller_t t = {0};
	select_sample(&t, 0, sec, 300, 0, 0);
	select_sample(&t, 1, sec + 1000000, 300, 0, 0);
	/* A reversal can have a full second without above-threshold gyro samples. */
	select_sample(&t, 1, 2 * sec + 1000000, -300, 0, 0);
	CHECK(t.cv1touch_stream_gen == 2);
	CHECK(t.cv1touch_unverified);

	memset(&t, 0, sizeof t);
	select_sample(&t, 0, sec, 300, 0, 0);
	select_sample(&t, 1, sec + 1000000, 300, 1, 0);
	select_sample(&t, 1, 2 * sec + 1001000, 300, 1, 0);
	CHECK(t.cv1touch_stream_gen == 1); /* gap exceeded; held button is not an edge */
	select_sample(&t, 1, 2 * sec + 2000000, 0, 0, 0);
	CHECK(select_sample(&t, 1, 2 * sec + 3000000, 500, 1, 0).accept);
	CHECK(t.cv1touch_stream_gen == 2);
	/* The second reader's copy cannot cause another selection. */
	CHECK(select_sample(&t, 1, 2 * sec + 3000000, 500, 1, 1).accept);
	CHECK(t.cv1touch_stream_gen == 2);
}

static void selector_regressions(void)
{
	const uint64_t sec = 1000000000ull, ms = 1000000ull;
	rift_touch_controller_t t = {0};
	/* Two MCU samples per host timestamp must not add twice without decay. */
	for (int k = 0; k < 500; k++) {
		for (int j = 0; j < 2; j++) {
			pkt_rift_radio_message msg = {0};
			msg.touch.timestamp = 1000000u + (uint32_t)(2 * k + j) * 2000u;
			msg.touch.gyro[0] = 1000;
			touch_select(&t, 0, &msg, sec + (uint64_t)k * 4 * ms);
		}
	}
	CHECK(t.cv1touch_streams[0].gyro_ema > 990.0);
	CHECK(t.cv1touch_streams[0].gyro_ema < 1001.0);

	/* A selected stream cannot carry an old dominance timer into a later contest. */
	memset(&t, 0, sizeof t);
	t.have_calibration = true;
	memset(t.cv1touch_calibration_hash, 0x42, 16);
	select_sample(&t, 0, sec, 0, 0, 0);
	select_sample(&t, 1, sec + ms, 0, 0, 0);
	t.cv1touch_streams[1].dominant_since_ns = sec;
	CHECK(select_sample(&t, 1, sec + 400 * ms, 500, 1, 0).accept);
	CHECK(t.cv1touch_streams[1].dominant_since_ns == 0);
	CHECK(t.cv1touch_parked_known && t.cv1touch_parked_hash[0] == 0x42);
	select_sample(&t, 1, sec + 401 * ms, 0, 0, 0);
	CHECK(select_sample(&t, 0, sec + 402 * ms, 500, 1, 0).accept);
	CHECK(t.cv1touch_parked_known && t.cv1touch_parked_hash[0] == 0x42);
	t.cv1touch_streams[1].gyro_ema = 2000;
	CHECK(!select_sample(&t, 1, sec + 403 * ms, 4000, 0, 0).accept);
	CHECK(t.cv1touch_stream_gen == 3);
	CHECK(t.cv1touch_streams[1].dominant_since_ns == sec + 403 * ms);
}

static void selector_thresholds(void)
{
	const uint64_t sec = 1000000000ull, ms = 1000000ull;
	rift_touch_controller_t t = {0};
	/* A first held button is not an edge; neither is a subsequent stationary press. */
	select_sample(&t, 0, sec, 0, 0, 0);
	select_sample(&t, 1, sec + ms, 400, 1, 0);
	select_sample(&t, 1, sec + 2 * ms, 0, 0, 0);
	select_sample(&t, 1, sec + 3 * ms, 470, 1, 0);
	CHECK(t.cv1touch_stream_gen == 1);
	select_sample(&t, 1, sec + 4 * ms, 0, 0, 0);
	select_sample(&t, 0, sec + 5 * ms, 0, 1, 0);
	select_sample(&t, 1, sec + 6 * ms, 500, 1, 0);
	CHECK(t.cv1touch_stream_gen == 1);
	select_sample(&t, 0, sec + 7 * ms, 0, 0, 0);
	select_sample(&t, 1, sec + 8 * ms, 0, 0, 0);
	CHECK(select_sample(&t, 1, sec + 9 * ms, 500, 1, 0).accept);

	/* A button click during a momentary wrist pause right after pickup still takes over. */
	memset(&t, 0, sizeof t);
	select_sample(&t, 0, sec, 400, 0, 0);
	select_sample(&t, 1, sec + 10 * ms, 3000, 0, 0);
	CHECK(select_sample(&t, 1, sec + 100 * ms, 120, 1, 0).accept);

	/* A still packet interrupts classic motion even when the RF gap is short. */
	memset(&t, 0, sizeof t);
	select_sample(&t, 0, sec, 0, 0, 0);
	select_sample(&t, 1, 2 * sec, 300, 0, 0);
	select_sample(&t, 1, 2 * sec + 200 * ms, 0, 0, 0);
	select_sample(&t, 1, 2 * sec + 300 * ms, 300, 0, 0);
	CHECK(!select_sample(&t, 1, 2 * sec + 599 * ms, 300, 0, 0).accept);
	CHECK(select_sample(&t, 1, 2 * sec + 600 * ms, 300, 0, 0).accept);

	/* Dominance switches even though the selected stream is continually moving. */
	memset(&t, 0, sizeof t);
	select_sample(&t, 0, sec, 300, 0, 0);
	for (int k = 0; k < 200 && t.cv1touch_stream_gen == 1; k++) {
		uint64_t now = sec + (uint64_t)(k + 1) * 10 * ms;
		select_sample(&t, 0, now, 300, 0, 0);
		select_sample(&t, 1, now + ms, 4000, 0, 0);
		if (t.cv1touch_streams[1].dominant_since_ns &&
		        now + ms < t.cv1touch_streams[1].dominant_since_ns + 350 * ms)
			CHECK(t.cv1touch_stream_gen == 1);
	}
	CHECK(t.cv1touch_stream_gen == 2);

	/* EMA is evaluated at host time and decays through silence. */
	rift_cv1touch_stream *m = &t.cv1touch_streams[t.cv1touch_selected];
	CHECK(m->gyro_ema > 1400.0);
	CHECK(touch_gyro_at(m, m->host_ns + 3 * sec) < 2.0);
}

/* Silence cannot distinguish a moving controller behind an RF dropout from one
 * put down out of range. These fast takeovers are intentional, but the same
 * packets also describe the false-switch risk in that dropout scenario. */
static void selector_silence_ambiguity(void)
{
	const uint64_t sec = 1000000000ull, ms = 1000000ull;
	rift_touch_controller_t t = {0};
	for (int k = 0; k < 100; k++) {
		uint64_t now = sec + (uint64_t)k * 10 * ms;
		select_sample(&t, 0, now, 2000, 0, 0);
		select_sample(&t, 1, now + ms, 0, 0, 0);
	}
	CHECK(t.cv1touch_streams[0].gyro_ema > 1900.0);
	CHECK(select_sample(&t, 1, 2 * sec + 500 * ms, 500, 1, 0).accept);
	CHECK(t.cv1touch_stream_gen == 2);

	memset(&t, 0, sizeof t);
	for (int k = 0; k < 100; k++) {
		uint64_t now = sec + (uint64_t)k * 10 * ms;
		select_sample(&t, 0, now, 2000, 0, 0);
		select_sample(&t, 1, now + ms, 0, 0, 0);
	}
	for (int k = 0; k < 150 && t.cv1touch_stream_gen == 1; k++)
		select_sample(&t, 1, 2 * sec + (uint64_t)k * 10 * ms, 4000, 0, 0);
	CHECK(t.cv1touch_stream_gen == 2);
	CHECK(t.cv1touch_streams[1].host_ns < t.cv1touch_streams[0].host_ns + CV1TOUCH_SILENT_MOVING_NS);
}

/* A reader delayed past CV1TOUCH_COPY_RING (> 512 ms at 500 Hz) sees evicted copies on wake-up:
 * those historical reports must not create a phantom second stream, trigger button takeovers, or
 * unverify calibration, and the reader must rejoin cleanly once its backlog reaches the ring. */
static void evicted_reader_copies_do_not_create_phantom_stream_or_takeover(void)
{
	ohmd_context ctx = {0};
	rift_hmd_t hmd = {0};
	hmd.ctx = &ctx;
	hmd.touch_dev[0].base.id = 1;
	hmd.touch_dev[1].base.id = 2;
	calibrate(&hmd.touch_dev[0]);
	struct ohmd_cv1touch_radio_decoder dec = {.hmd = &hmd};
	dec.touch[0].base.id = 1;
	dec.touch[1].base.id = 2;
	rift_touch_controller_t *engine = &hmd.touch_dev[0];
	unsigned char buf[RIFT_RADIO_REPORT_SIZE];
	ohmd_cv1touch_controller out[2];
	imu_updates = 0;

	/* Leading radio reader processes 350 messages (700 ms > 256-slot ring), including a button
	 * rising edge in the evicted prefix. */
	for (int k = 0; k < 350; k++) {
		uint64_t t = 1000000000ull + (uint64_t)k * 2000000ull;
		stream_report(buf, 1000000u + (uint32_t)k * 2000u, k >= 20 && k <= 40 ? 1200 : 0, 77);
		if (k >= 25 && k <= 35)
			buf[6] = 1; /* button A pressed inside evicted prefix */
		CHECK(ohmd_cv1touch_radio_decode(&dec, buf, sizeof buf, t, out) == 1);
	}
	CHECK(engine->cv1touch_stream_gen == 1 && !engine->cv1touch_overlap && !engine->cv1touch_unverified);

	/* Engine reader wakes up after 700 ms stall and drains all 350 queued reports stamped now. */
	uint64_t wake_ns = 1000000000ull + 350ull * 2000000ull;
	for (int k = 0; k < 350; k++) {
		stream_report(buf, 1000000u + (uint32_t)k * 2000u, k >= 20 && k <= 40 ? 1200 : 0, 77);
		if (k >= 25 && k <= 35)
			buf[6] = 1;
		handle_rift_radio_report(&hmd, wake_ns, buf, sizeof buf);
		CHECK(engine->cv1touch_stream_gen == 1);
		CHECK(!engine->cv1touch_overlap);
		CHECK(!engine->cv1touch_unverified);
		CHECK(engine->cv1touch_crowded_ns == 0);
	}
	/* Evicted messages (0..93) were ignored; the 256 ring copies (94..349) were accepted. */
	CHECK(imu_updates == CV1TOUCH_COPY_RING);

	/* Both readers are caught up: live samples continue normally on both readers, and a second
	 * mid-stream stall (> 256 messages) also recovers cleanly without false overlap. */
	for (int k = 350; k < 700; k++) {
		uint64_t t = 1000000000ull + (uint64_t)k * 2000000ull;
		stream_report(buf, 1000000u + (uint32_t)k * 2000u, k == 400 ? 1500 : 0, 77);
		if (k == 400)
			buf[6] = 2;
		CHECK(ohmd_cv1touch_radio_decode(&dec, buf, sizeof buf, t, out) == 1);
	}
	uint64_t wake2_ns = 1000000000ull + 700ull * 2000000ull;
	for (int k = 350; k < 700; k++) {
		stream_report(buf, 1000000u + (uint32_t)k * 2000u, k == 400 ? 1500 : 0, 77);
		if (k == 400)
			buf[6] = 2;
		handle_rift_radio_report(&hmd, wake2_ns, buf, sizeof buf);
		CHECK(engine->cv1touch_stream_gen == 1 && !engine->cv1touch_overlap && !engine->cv1touch_unverified);
	}
	CHECK(imu_updates == 2 * CV1TOUCH_COPY_RING);

	/* After catching up, a live sample ahead of both readers works normally. */
	stream_report(buf, 1000000u + 700u * 2000u, 0, 77);
	handle_rift_radio_report(&hmd, wake2_ns + 2000000ull, buf, sizeof buf);
	CHECK(ohmd_cv1touch_radio_decode(&dec, buf, sizeof buf, wake2_ns + 2000000ull, out) == 1);
	CHECK(imu_updates == 2 * CV1TOUCH_COPY_RING + 1 && !engine->cv1touch_overlap);

	/* A > 5 s stall (longer than CV1TOUCH_STREAM_LIVE_NS) while the radio decoder stays open
	 * must still treat evicted engine copies as evicted rather than creating phantom overlap. */
	for (int k = 701; k < 1051; k++) {
		uint64_t t = 1000000000ull + (uint64_t)k * 2000000ull;
		stream_report(buf, 1000000u + (uint32_t)k * 2000u, k == 720 ? 1500 : 0, 77);
		if (k == 720)
			buf[6] = 4;
		CHECK(ohmd_cv1touch_radio_decode(&dec, buf, sizeof buf, t, out) == 1);
	}
	uint64_t wake_late_ns = 1000000000ull + 1051ull * 2000000ull + 6000000000ull;
	/* Simulate kernel hidraw overflow keeping only the oldest 63 evicted reports, then jumping
	 * straight to a fresh live sample ahead of the radio reader. */
	for (int k = 701; k < 764; k++) {
		stream_report(buf, 1000000u + (uint32_t)k * 2000u, k == 720 ? 1500 : 0, 77);
		if (k == 720)
			buf[6] = 4;
		handle_rift_radio_report(&hmd, wake_late_ns, buf, sizeof buf);
		CHECK(engine->cv1touch_stream_gen == 1 && !engine->cv1touch_overlap && !engine->cv1touch_unverified);
	}
	CHECK(imu_updates == 2 * CV1TOUCH_COPY_RING + 1);
	/* Engine receives live report 1051 ahead of radio reader: continues selected stream and rejoins. */
	uint32_t live_ts = 1000000u + 1051u * 2000u + 6000000u;
	stream_report(buf, live_ts, 0, 77);
	handle_rift_radio_report(&hmd, wake_late_ns, buf, sizeof buf);
	CHECK(imu_updates == 2 * CV1TOUCH_COPY_RING + 2 && !engine->cv1touch_overlap);
	CHECK(ohmd_cv1touch_radio_decode(&dec, buf, sizeof buf, wake_late_ns + 50000ull, out) == 1);

	/* If the radio decoder closes after advancing > CV1TOUCH_COPY_RING ahead of the engine,
	 * once CV1TOUCH_STREAM_LIVE_NS passes the engine alone accepts a fresh controller clock. */
	for (int k = 0; k < 300; k++) {
		uint64_t t = wake_late_ns + (uint64_t)(k + 1) * 2000000ull;
		stream_report(buf, live_ts + (uint32_t)(k + 1) * 2000u, 0, 77);
		CHECK(ohmd_cv1touch_radio_decode(&dec, buf, sizeof buf, t, out) == 1);
	}
	engine->cv1touch_decoder_closed = true;
	uint64_t solo_ns = wake_late_ns + 300ull * 2000000ull + CV1TOUCH_SILENT_STILL_NS + 1000000000ull;
	pkt_rift_radio_message fresh_msg = {0};
	fresh_msg.touch.timestamp = 900000000u;
	cv1touch_selection solo = touch_select(engine, 0, &fresh_msg, solo_ns);
	CHECK(solo.accept && engine->cv1touch_stream_gen == 2 && !solo.overlap);
}

/* A third live stream on the same hand slot must invalidate an in-flight read token so
 * touch_publish_calibration cannot mark a crowded slot verified/usable. */
static void third_stream_during_read_invalidates_publication(void)
{
	rift_touch_controller_t engine = {0};
	engine.base.id = 1;
	uint8_t parked_hash[16] = {0x11};
	uint8_t third_hash[16] = {0x33};
	CHECK(touch_publish_calibration(&engine, NULL, parked_hash, NULL));
	CHECK(engine.cv1touch_calibration_gen == 1 && !engine.cv1touch_unverified);

	/* Stream A (still) and Stream B (moving) overlap until Stream B takes over. */
	uint64_t t = 1000000000ull;
	int k = 0;
	for (; k < 250 && engine.cv1touch_stream_gen < 2; k++, t += 2000000ull) {
		pkt_rift_radio_message a = {0}, b = {0};
		a.touch.timestamp = 1000000u + (uint32_t)k * 2000u;
		b.touch.timestamp = 8000000u + (uint32_t)k * 2000u;
		b.touch.gyro[2] = 8000;
		touch_select(&engine, 0, &a, t);
		touch_select(&engine, 1, &a, t + 100000ull);
		touch_select(&engine, 0, &b, t + 500000ull);
		touch_select(&engine, 1, &b, t + 600000ull);
	}
	CHECK(engine.cv1touch_stream_gen == 2 && engine.cv1touch_unverified);
	/* Overlap read starts and snapshots verify_seq. */
	engine.cv1touch_verify_seq = engine.cv1touch_select_seq;

	/* Third controller sends while the read is in flight: slot becomes crowded and select_seq advances. */
	pkt_rift_radio_message c = {0};
	c.touch.timestamp = 500000000u;
	c.touch.gyro[2] = 4000;
	cv1touch_selection s_third = touch_select(&engine, 1, &c, t + 1000000ull);
	CHECK(s_third.crowded && !s_third.usable);
	CHECK(engine.cv1touch_select_seq != engine.cv1touch_verify_seq);

	/* Publication from the invalidated read is rejected; calibration and generation stay unchanged. */
	CHECK(!touch_publish_calibration(&engine, NULL, third_hash, NULL));
	CHECK(engine.cv1touch_unverified);
	CHECK(engine.cv1touch_calibration_hash[0] == 0x11 && engine.cv1touch_calibration_gen == 1);

	/* Selected stream B remains crowded and unusable. */
	pkt_rift_radio_message b_next = {0};
	b_next.touch.timestamp = 8000000u + (uint32_t)(k + 1) * 2000u;
	b_next.touch.gyro[2] = 8000;
	cv1touch_selection s_after = touch_select(&engine, 1, &b_next, t + 2000000ull);
	CHECK(s_after.accept && s_after.crowded && s_after.unverified && !s_after.usable);
}

int main(void)
{
	engine_reader_reports_beacons_and_samples();
	radio_decoder_reports_beacons_before_the_calibration();
	both_readers_follow_one_selection();
	a_lagging_reader_sees_one_stream();
	trailing_clock_controller_is_never_merged_as_copy();
	evicted_reader_copies_do_not_create_phantom_stream_or_takeover();
	third_stream_during_read_invalidates_publication();
	selector_takeovers_and_liveness();
	selector_rocking_and_button_edges();
	selector_regressions();
	selector_thresholds();
	selector_silence_ambiguity();
	puts("test_radio_activity: ok");
	return 0;
}
