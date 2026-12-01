/* cv1touch: decoding a Touch controller's radio message, shared by the engine
 * (handle_touch_controller_message) and the daemon's radio thread (ohmd_cv1touch_radio_decode),
 * which decodes the same messages on its own copy of the controller's state. */
#ifndef RIFT_CV1TOUCH_TOUCH_H
#define RIFT_CV1TOUCH_TOUCH_H

#include <math.h>
#include <string.h>

#include "rift.h"
#include "rift-imu-calib.h"
#include "rift-cv1touch-clock.h"
#include "openhmd_cv1touch.h"

#ifndef OHMD_GRAVITY_EARTH
#define OHMD_GRAVITY_EARTH 9.80665 // m/s²
#endif

/* Publish a calibrated Touch configuration from the engine thread to the radio decoder.
 * When `staged` is non-NULL, replaces `touch->calibration` in place and returns its previous
 * LED buffer in `*old_leds_out` so the caller frees it outside the lock. Returns false and
 * leaves the existing calibration untouched when selection or slot ambiguity changed since
 * the read started. */
static bool touch_publish_calibration(rift_touch_controller_t *touch,
        const rift_touch_calibration *staged, const uint8_t hash[16], rift_leds *old_leds_out)
{
	if (old_leds_out)
		memset(old_leds_out, 0, sizeof *old_leds_out);
	if (touch->cv1touch_calibration_lock)
		ohmd_lock_mutex(touch->cv1touch_calibration_lock);
	if (__atomic_load_n(&touch->cv1touch_select_seq, __ATOMIC_ACQUIRE) != touch->cv1touch_verify_seq) {
		if (touch->cv1touch_calibration_lock)
			ohmd_unlock_mutex(touch->cv1touch_calibration_lock);
		return false;
	}
	if (staged) {
		if (old_leds_out)
			*old_leds_out = touch->calibration.leds;
		touch->calibration = *staged;
	}
	memmove(touch->cv1touch_calibration_hash, hash, 16);
	__atomic_store_n(&touch->have_calibration, true, __ATOMIC_RELEASE);
	__atomic_store_n(&touch->cv1touch_unverified, false, __ATOMIC_RELEASE);
	uint32_t next_gen = touch->cv1touch_calibration_gen + 1u;
	if (next_gen == 0u)
		next_gen = 1u;
	__atomic_store_n(&touch->cv1touch_calibration_gen, next_gen, __ATOMIC_RELEASE);
	if (touch->cv1touch_calibration_lock)
		ohmd_unlock_mutex(touch->cv1touch_calibration_lock);
	return true;
}

/* Forget a reader's sample timing: the next sample starts a new clock, never a dt across it. */
static void touch_reset_timing(rift_touch_controller_t *touch)
{
	touch->time_valid = false;
	touch->last_timestamp = 0;
	touch->cv1touch_clock_ns = 0;
	touch->cv1touch_clock_ts = 0;
}

/* Synchronize the radio decoder's private Touch calibration copy with the engine's.
 * Lock-free on steady state; acquires the blocking mutex only on initial load or live swap. */
static bool touch_sync_decoder_calibration(rift_touch_controller_t *dec_touch,
        rift_touch_controller_t *engine_touch)
{
	uint32_t gen = __atomic_load_n(&engine_touch->cv1touch_calibration_gen, __ATOMIC_ACQUIRE);
	if (gen == 0u)
		return false;
	if (dec_touch->have_calibration && gen == dec_touch->cv1touch_calibration_gen)
		return true;
	if (engine_touch->cv1touch_calibration_lock)
		ohmd_lock_mutex(engine_touch->cv1touch_calibration_lock);
	dec_touch->calibration = engine_touch->calibration;
	dec_touch->calibration.leds.points = NULL;
	dec_touch->calibration.leds.num_points = 0;
	gen = __atomic_load_n(&engine_touch->cv1touch_calibration_gen, __ATOMIC_ACQUIRE);
	if (engine_touch->cv1touch_calibration_lock)
		ohmd_unlock_mutex(engine_touch->cv1touch_calibration_lock);
	if (dec_touch->have_calibration)
		touch_reset_timing(dec_touch);
	dec_touch->have_calibration = true;
	dec_touch->cv1touch_calibration_gen = gen;
	return true;
}

static bool touch_message_empty(const pkt_rift_radio_message *msg)
{
	return !(msg->touch.timestamp ||
	      msg->touch.accel[0] || msg->touch.accel[1] || msg->touch.accel[2] ||
	      msg->touch.gyro[0] || msg->touch.gyro[1] || msg->touch.gyro[2]);
}

/* A hand's slot can carry two awake controllers at once: one set down, one picked up. Each MCU
 * clock is a stream, continued by a message whose timestamp advanced as host time did (within
 * 25 ms or 0.3%). Both readers ask this one selector, kept in the engine's controller, which
 * stream a non-empty message continues and whether that stream is the selected one. Each reader
 * receives its own copy of every HID report, so the leading reader records each newly classified
 * message's timestamp and payload signature in a small ring; a trailing reader matches only an
 * exact copy from the other reader without advancing stream state, and never merges a distinct
 * controller whose MCU clock trails the selected one. Selection
 * moves to another stream on sustained movement or a button press while the selected one is
 * still, or after selected-stream silence (3 s for a moving candidate, 15 s otherwise).
 * Each move is a new generation, whose
 * samples wait until its controller confirms the calibration. A clock is not an identity: while
 * both streams are live (overlap), a slot reply can come from either controller, so the only
 * read allowed is a hash unlike the parked controller's, with that hash's cached calibration,
 * and only with exactly two streams heard (update_touch_calibration). Host times are ns. */
#define CV1TOUCH_STREAM_LIVE_NS 5000000000ull /* overlap and crowded liveness */
#define CV1TOUCH_SILENT_MOVING_NS 3000000000ull
#define CV1TOUCH_SILENT_STILL_NS 15000000000ull
#define CV1TOUCH_MOVING_GYRO 235              /* raw gyro counts: 0.25 rad/s */
#define CV1TOUCH_MOTION_GAP_NS 1000000000ull  /* a longer pause restarts the motion */
#define CV1TOUCH_SUSTAINED_NS 300000000ull
#define CV1TOUCH_STILL_NS 1000000000ull
#define CV1TOUCH_DOMINANT_NS 350000000ull

/* A silent stream decays toward zero, rather than holding its last rotation indefinitely. */
static double touch_gyro_at(const rift_cv1touch_stream *s, uint64_t ns)
{
	return s->gyro_ema * exp(-(double)(ns > s->host_ns ? ns - s->host_ns : 0) / 350000000.0);
}

typedef struct {
	bool accept;   /* the selected stream's ... */
	bool usable;   /* ... and its controller confirmed the calibration in use */
	bool overlap;
	bool crowded;  /* a third stream heard within CV1TOUCH_STREAM_LIVE_NS */
	bool parked_known, unverified;
	uint32_t gen, calibration_gen;
} cv1touch_selection;

static uint32_t touch_msg_sig(const pkt_rift_radio_message *msg)
{
	uint32_t h = 2166136261u;
	const uint32_t words[7] = {
		msg->touch.timestamp,
		((uint32_t)(uint16_t)msg->touch.accel[0]) | ((uint32_t)(uint16_t)msg->touch.accel[1] << 16),
		((uint32_t)(uint16_t)msg->touch.accel[2]) | ((uint32_t)(uint16_t)msg->touch.gyro[0] << 16),
		((uint32_t)(uint16_t)msg->touch.gyro[1]) | ((uint32_t)(uint16_t)msg->touch.gyro[2] << 16),
		((uint32_t)msg->touch.buttons) | ((uint32_t)msg->touch.adc_channel << 8) |
		        ((uint32_t)msg->touch.adc_value << 16),
		((uint32_t)msg->touch.trigger) | ((uint32_t)msg->touch.grip << 16),
		((uint32_t)msg->touch.stick[0]) | ((uint32_t)msg->touch.stick[1] << 16),
	};
	for (size_t k = 0; k < 7; k++) {
		h ^= words[k];
		h *= 16777619u;
	}
	return h;
}

static bool touch_stream_continues(const rift_cv1touch_stream *s, uint32_t ts, uint32_t sig, uint64_t host_ns)
{
	if (s->host_ns == 0)
		return false;
	int32_t dt_us = (int32_t)(ts - s->ts);
	if (dt_us == 0)
		return sig == s->sig && host_ns >= s->host_ns && host_ns - s->host_ns <= 25000000ull;
	if (dt_us < 0)
		return false;
	int64_t host_us = host_ns >= s->host_ns ? (int64_t)((host_ns - s->host_ns) / 1000)
	                                        : -(int64_t)((s->host_ns - host_ns) / 1000);
	int64_t skew = (int64_t)dt_us - host_us;
	int64_t tolerance = OHMD_MAX(25000, (host_us < 0 ? -host_us : host_us) * 3 / 1000);
	return skew <= tolerance && skew >= -tolerance;
}

static bool touch_slot_overlap(const rift_touch_controller_t *engine, uint64_t ref_ns)
{
	const rift_cv1touch_stream *s = engine->cv1touch_streams;
	const int sel = engine->cv1touch_selected & 1;
	const rift_cv1touch_stream *other = &s[1 - sel];
	return other->host_ns != 0 &&
	        (ref_ns <= other->host_ns || ref_ns - other->host_ns < CV1TOUCH_STREAM_LIVE_NS) &&
	        (ref_ns <= s[sel].host_ns || ref_ns - s[sel].host_ns < CV1TOUCH_SILENT_STILL_NS);
}

static bool touch_slot_crowded(const rift_touch_controller_t *engine, uint64_t ref_ns)
{
	return engine->cv1touch_crowded_ns != 0 &&
	        (ref_ns <= engine->cv1touch_crowded_ns ||
	         ref_ns - engine->cv1touch_crowded_ns < CV1TOUCH_STREAM_LIVE_NS);
}

static cv1touch_selection touch_select(rift_touch_controller_t *engine, int reader,
        const pkt_rift_radio_message *msg, uint64_t host_ns)
{
	const int16_t *g = msg->touch.gyro;
	const bool moving = (int64_t)g[0] * g[0] + (int64_t)g[1] * g[1] + (int64_t)g[2] * g[2] >
	        (int64_t)CV1TOUCH_MOVING_GYRO * CV1TOUCH_MOVING_GYRO;
	const double magnitude = sqrt((double)g[0] * g[0] + (double)g[1] * g[1] + (double)g[2] * g[2]);
	const uint32_t ts = msg->touch.timestamp;
	const uint32_t sig = touch_msg_sig(msg);
	const int r = reader & 1;
	const int other_r = 1 - r;
	const uint8_t rbit = (uint8_t)(1u << r);
	if (engine->cv1touch_calibration_lock)
		ohmd_lock_mutex(engine->cv1touch_calibration_lock);
	rift_cv1touch_stream *s = engine->cv1touch_streams;
	int sel = engine->cv1touch_selected, i = sel;
	bool copy_hit = false;
	bool evicted_copy = false;
	uint32_t copy_gen = 0;
	for (uint16_t step = 0; step < CV1TOUCH_COPY_RING; step++) {
		uint16_t idx = (uint16_t)((engine->cv1touch_seen_head - 1u - step) & (CV1TOUCH_COPY_RING - 1u));
		rift_cv1touch_seen *e = &engine->cv1touch_seen[idx];
		if (e->readers == 0)
			break;
		if (e->ts == ts && e->sig == sig && (e->readers & rbit) == 0) {
			e->readers |= rbit;
			if (e->seq > engine->cv1touch_reader_seq[r])
				engine->cv1touch_reader_seq[r] = e->seq;
			i = e->stream;
			copy_gen = e->gen;
			copy_hit = true;
			break;
		}
	}
	if (!copy_hit) {
		const uint64_t oldest_seq = engine->cv1touch_seen_seq > CV1TOUCH_COPY_RING
		        ? engine->cv1touch_seen_seq - CV1TOUCH_COPY_RING + 1u : 1u;
		const bool reader_behind = engine->cv1touch_reader_seq[r] + 1u < oldest_seq;
		const bool other_closed = r == 0 && engine->cv1touch_decoder_closed &&
		        engine->cv1touch_reader_host_ns[other_r] != 0 &&
		        host_ns > engine->cv1touch_reader_host_ns[other_r] &&
		        host_ns - engine->cv1touch_reader_host_ns[other_r] >= CV1TOUCH_STREAM_LIVE_NS;
		const bool other_active = engine->cv1touch_reader_host_ns[other_r] != 0 && !other_closed;
		const bool continues_sel = touch_stream_continues(&s[sel], ts, sig, host_ns);
		const bool continues_other = !continues_sel && s[1 - sel].host_ns != 0 &&
		        touch_stream_continues(&s[1 - sel], ts, sig, host_ns);
		evicted_copy = reader_behind && other_active && !continues_sel && !continues_other;
	}
	if (!evicted_copy && host_ns > engine->cv1touch_reader_host_ns[r])
		engine->cv1touch_reader_host_ns[r] = host_ns;
	if (!copy_hit && !evicted_copy) {
		if (!touch_stream_continues(&s[sel], ts, sig, host_ns)) {
			i = 1 - sel;
			if (!touch_stream_continues(&s[i], ts, sig, host_ns)) {
				if (engine->cv1touch_stream_gen == 0) {
					i = sel;
				} else {
					if (s[i].host_ns != 0 &&
					    (host_ns <= s[i].host_ns || host_ns - s[i].host_ns < CV1TOUCH_STREAM_LIVE_NS))
						engine->cv1touch_crowded_ns = host_ns;
					__atomic_store_n(&engine->cv1touch_select_seq, engine->cv1touch_select_seq + 1, __ATOMIC_RELEASE);
				}
				memset(&s[i], 0, sizeof s[i]);
			}
		}
		rift_cv1touch_stream *m = &s[i];
		const bool fresh = m->host_ns == 0 || (int32_t)(ts - m->ts) > 0;
			const bool motion_gap = m->host_ns && host_ns > m->host_ns &&
			        host_ns - m->host_ns > CV1TOUCH_MOTION_GAP_NS;
		bool pressed = false;
		if (fresh) {
			pressed = m->have_buttons && (msg->touch.buttons & 0xf & ~m->buttons) != 0;
			m->buttons = msg->touch.buttons & 0xf;
			m->have_buttons = true;
				if (!m->host_ns) {
					m->gyro_ema = magnitude;
					m->since_ns = host_ns;
				} else if (host_ns > m->host_ns) {
					double decay = exp(-(double)(host_ns - m->host_ns) / 250000000.0);
					m->gyro_ema = m->gyro_ema * decay + magnitude * (1.0 - decay);
				}
			m->ts = ts;
			m->sig = sig;
			if (host_ns > m->host_ns)
				m->host_ns = host_ns;
			if (moving) {
					if (m->moving_since_ns == 0 ||
					    (host_ns > m->moved_ns && host_ns - m->moved_ns > CV1TOUCH_MOTION_GAP_NS))
					m->moving_since_ns = host_ns;
				m->moved_ns = host_ns;
					m->still_since_ns = 0;
				} else {
				m->moving_since_ns = 0;
					if (m->still_since_ns == 0 || motion_gap)
						m->still_since_ns = host_ns;
				}
		}
		const rift_cv1touch_stream *cur = &s[sel];
		const double selected_ema = touch_gyro_at(cur, host_ns);
		const bool dominant = i != sel && fresh && m->gyro_ema >= 1400.0 &&
		        m->gyro_ema >= 4.0 * selected_ema && selected_ema < 940.0;
		if (fresh && i != sel) {
			if (!dominant)
				m->dominant_since_ns = 0;
			else if (!m->dominant_since_ns || motion_gap)
				m->dominant_since_ns = host_ns;
		}
		const bool sustained = moving && fresh && m->moving_since_ns != 0 &&
			        host_ns >= m->moving_since_ns &&
			        host_ns - m->moving_since_ns >= CV1TOUCH_SUSTAINED_NS;
			const bool cur_was_still = cur->still_since_ns != 0 &&
			        cur->host_ns >= cur->still_since_ns &&
			        cur->host_ns - cur->still_since_ns >= CV1TOUCH_STILL_NS;
			const bool cand_moving = m->moved_ns && host_ns >= m->moved_ns &&
			        host_ns - m->moved_ns <= CV1TOUCH_MOTION_GAP_NS;
			const uint64_t silent_ns =
			        (cand_moving || cur_was_still) ? CV1TOUCH_SILENT_MOVING_NS : CV1TOUCH_SILENT_STILL_NS;
		const bool takeover = i != sel && fresh &&
			        ((host_ns >= cur->host_ns && host_ns - cur->host_ns >= silent_ns) ||
			         (sustained && host_ns >= cur->moved_ns && host_ns - cur->moved_ns >= CV1TOUCH_STILL_NS) ||
			         (dominant && host_ns >= m->dominant_since_ns && host_ns - m->dominant_since_ns >= CV1TOUCH_DOMINANT_NS) ||
			         (pressed && (magnitude > 470.0 || m->gyro_ema > 470.0) && cur->buttons == 0 && selected_ema < 940.0));
		if (engine->cv1touch_stream_gen == 0 || takeover) {
			/* The first stream is the controller the slot's calibration will be read from. */
			if (engine->cv1touch_stream_gen != 0) {
				if (!engine->cv1touch_unverified) {
					engine->cv1touch_parked_known = engine->have_calibration;
					memcpy(engine->cv1touch_parked_hash, engine->cv1touch_calibration_hash, 16);
				} else {
					engine->cv1touch_parked_known = false;
					memset(engine->cv1touch_parked_hash, 0, sizeof engine->cv1touch_parked_hash);
				}
				__atomic_store_n(&engine->cv1touch_unverified, true, __ATOMIC_RELEASE);
				__atomic_store_n(&engine->cv1touch_select_seq, engine->cv1touch_select_seq + 1, __ATOMIC_RELEASE);
			}
			s[sel].dominant_since_ns = 0;
			s[i].dominant_since_ns = 0;
			engine->cv1touch_selected = (uint8_t)i;
			if (++engine->cv1touch_stream_gen == 0)
				engine->cv1touch_stream_gen = 1;
			sel = i;
		}
		if (fresh) {
			uint64_t seq = ++engine->cv1touch_seen_seq;
			if (seq > engine->cv1touch_reader_seq[r])
				engine->cv1touch_reader_seq[r] = seq;
			uint16_t slot = engine->cv1touch_seen_head++ & (CV1TOUCH_COPY_RING - 1u);
			engine->cv1touch_seen[slot] = (rift_cv1touch_seen){
				.seq = seq,
				.ts = ts,
				.sig = sig,
				.gen = engine->cv1touch_stream_gen,
				.stream = (uint8_t)i,
				.readers = rbit,
			};
		}
	}
	const uint64_t ref_ns = host_ns > s[sel].host_ns ? host_ns : s[sel].host_ns;
	cv1touch_selection out = {
		.accept = !evicted_copy && i == sel && (!copy_hit || copy_gen == engine->cv1touch_stream_gen),
		.overlap = touch_slot_overlap(engine, ref_ns),
		.crowded = touch_slot_crowded(engine, ref_ns),
		.gen = engine->cv1touch_stream_gen,
		.calibration_gen = engine->cv1touch_calibration_gen,
		.parked_known = engine->cv1touch_parked_known,
		.unverified = engine->cv1touch_unverified,
	};
	out.usable = out.accept && !engine->cv1touch_unverified;
	if (engine->cv1touch_calibration_lock)
		ohmd_unlock_mutex(engine->cv1touch_calibration_lock);
	return out;
}

/* Both readers notify in decoded message order, using only that reader's clock. */
static void touch_activity(ohmd_context *ctx, int reader, const rift_touch_controller_t *touch,
        uint64_t received_ns, bool asleep, float gyro_squared)
{
	if (ctx && ctx->cv1touch_activity_cb)
		ctx->cv1touch_activity_cb(ctx->cv1touch_activity_user, reader, touch->base.id,
		        touch->cv1touch_clock_ns, received_ns, asleep, gyro_squared);
}

static bool touch_empty_activity(ohmd_context *ctx, int reader, const rift_touch_controller_t *touch,
        const pkt_rift_radio_message *msg, uint64_t received_ns)
{
	if (!touch_message_empty(msg))
		return false;
	touch_activity(ctx, reader, touch, received_ns, true, 0.0f);
	return true;
}

/* The message's IMU sample with the factory calibration applied: rad/s and m/s^2, IMU frame. */
static void touch_decode_imu(const rift_touch_calibration *c, const pkt_rift_radio_message *msg, vec3f *gyro_out, vec3f *accel_out)
{
	vec3f raw_accel = {{
		OHMD_GRAVITY_EARTH / 2048 * msg->touch.accel[0],
		OHMD_GRAVITY_EARTH / 2048 * msg->touch.accel[1],
		OHMD_GRAVITY_EARTH / 2048 * msg->touch.accel[2],
	}};

	/* Gyro is MPU 6500, configured for 2000°/s,
	 * The datasheet has 16.4 LSB/°/s, but I'm using
	 * 32768 / 2000 = 16.384 here because that actually
	 * yields a 2000°/s full range, then converting to
	 * radians for the fusion. */
	vec3f raw_gyro = {{
		msg->touch.gyro[0] / (16.384 * 180.0) * M_PI,
		msg->touch.gyro[1] / (16.384 * 180.0) * M_PI,
		msg->touch.gyro[2] / (16.384 * 180.0) * M_PI,
	}};

	/* Factory calibration: subtract the offsets, then apply the rotation / cross-axis matrix */
	rift_imu_apply_calibration(&raw_gyro, &c->gyro_offset, c->gyro_matrix, gyro_out);
	rift_imu_apply_calibration(&raw_accel, &c->accel_offset, c->accel_matrix, accel_out);
}

/* The message's trigger, grip, stick and the one capacitive channel it carries. */
static void touch_decode_inputs(rift_touch_controller_t *touch, const pkt_rift_radio_message *msg)
{
	rift_touch_calibration *c = &touch->calibration;

	float t;
	if (msg->touch.trigger < c->trigger_mid_range) {
		t = 1.0f - ((float)msg->touch.trigger - c->trigger_min_range) /
		    (c->trigger_mid_range - c->trigger_min_range) * 0.5f;
	} else {
		t = 0.5f - ((float)msg->touch.trigger - c->trigger_mid_range) /
		    (c->trigger_max_range - c->trigger_mid_range) * 0.5f;
	}
	touch->trigger = t;

	float gr;
	if (msg->touch.grip < c->middle_mid_range) {
		gr = 1.0f - ((float)msg->touch.grip - c->middle_min_range) /
		     (c->middle_mid_range - c->middle_min_range) * 0.5f;
	} else {
		gr = 0.5f - ((float)msg->touch.grip - c->middle_mid_range) /
		     (c->middle_max_range - c->middle_mid_range) * 0.5f;
	}
	touch->grip = gr;

	float joy[2];
	if (msg->touch.stick[0] >= c->joy_x_dead_min && msg->touch.stick[0] <= c->joy_x_dead_max &&
	    msg->touch.stick[1] >= c->joy_y_dead_min && msg->touch.stick[1] <= c->joy_y_dead_max) {
		joy[0] = 0.0f;
		joy[1] = 0.0f;
	} else {
		joy[0] = ((float)msg->touch.stick[0] - c->joy_x_range_min) /
			 (c->joy_x_range_max - c->joy_x_range_min) * 2.0f - 1.0f;
		joy[1] = ((float)msg->touch.stick[1] - c->joy_y_range_min) /
			 (c->joy_y_range_max - c->joy_y_range_min) * 2.0f - 1.0f;
	}
	touch->stick[0] = joy[0];
	touch->stick[1] = joy[1];

	switch (msg->touch.adc_channel) {
	case RIFT_TOUCH_CONTROLLER_HAPTIC_COUNTER:
		/*
		 * The haptic counter seems to be used as read pointer into a
		 * 256-byte ringbuffer. It is incremented 320 times per second:
		 *
		 * https://developer.oculus.com/documentation/pcsdk/latest/concepts/dg-input-touch-haptic/
		 */
		touch->haptic_counter = msg->touch.adc_value;
		break;
	case RIFT_TOUCH_CONTROLLER_ADC_STICK:
		touch->cap_stick = ((float)msg->touch.adc_value - c->cap_sense_min[0]) /
				   (c->cap_sense_touch[0] - c->cap_sense_min[0]);
		break;
	case RIFT_TOUCH_CONTROLLER_ADC_B_Y:
		touch->cap_b_y = ((float)msg->touch.adc_value - c->cap_sense_min[1]) /
				 (c->cap_sense_touch[1] - c->cap_sense_min[1]);
		break;
	case RIFT_TOUCH_CONTROLLER_ADC_TRIGGER:
		touch->cap_trigger = ((float)msg->touch.adc_value - c->cap_sense_min[2]) /
				     (c->cap_sense_touch[2] - c->cap_sense_min[2]);
		break;
	case RIFT_TOUCH_CONTROLLER_ADC_A_X:
		touch->cap_a_x = ((float)msg->touch.adc_value - c->cap_sense_min[3]) /
				 (c->cap_sense_touch[3] - c->cap_sense_min[3]);
		break;
	case RIFT_TOUCH_CONTROLLER_ADC_REST:
		touch->cap_rest = ((float)msg->touch.adc_value - c->cap_sense_min[7]) /
				  (c->cap_sense_touch[7] - c->cap_sense_min[7]);
		break;
	}
}

/* A message's sample time as the engine keeps it. */
typedef struct {
	int32_t dt;         /* µs since the previous message (2000 for the first) */
	uint32_t device_ts; /* the sample's own MCU timestamp */
	uint64_t device_ns; /* on the controller's device clock (rift-cv1touch-clock.h) */
} cv1touch_sample_time;

/* Times a non-empty message's sample and advances `touch`'s timing state past it.
 * Each Touch radio message carries the IMU sample measured at `msg->touch.timestamp`; stamping
 * with `timestamp - dt` (the previous report) shifts post-gap samples back by the whole gap. */
static cv1touch_sample_time touch_sample_time(rift_touch_controller_t *touch, const pkt_rift_radio_message *msg)
{
	cv1touch_sample_time t;
	t.dt = touch->time_valid ? (int32_t)(msg->touch.timestamp - touch->last_timestamp) : 2000; /* 500Hz updates = 2000µS spacing */
	t.device_ts = msg->touch.timestamp;
	t.device_ns = rift_device_time_next(touch->cv1touch_clock_ns, touch->cv1touch_clock_ts, t.device_ts);
	touch->cv1touch_clock_ns = t.device_ns;
	touch->cv1touch_clock_ts = t.device_ts;
	touch->last_timestamp = msg->touch.timestamp;
	touch->time_valid = true;
	return t;
}

/* Notify after factory calibration, before a later sample can replace this motion evidence. */
static cv1touch_sample_time touch_sample_imu(ohmd_context *ctx, int reader,
        rift_touch_controller_t *touch, const pkt_rift_radio_message *msg, uint64_t received_ns,
        vec3f *gyro, vec3f *accel)
{
	cv1touch_sample_time t = touch_sample_time(touch, msg);
	touch_decode_imu(&touch->calibration, msg, gyro, accel);
	touch_activity(ctx, reader, touch, received_ns, false,
	        gyro->x * gyro->x + gyro->y * gyro->y + gyro->z * gyro->z);
	return t;
}

/* A calibrated controller's message decoded on `touch`'s own state into `out` (IMU sample,
 * inputs, times), received at host time `received_ns`; false for an empty message, which only
 * carries the buttons. */
static bool touch_decode_sample(ohmd_context *ctx, rift_touch_controller_t *touch, const pkt_rift_radio_message *msg, uint64_t received_ns, ohmd_cv1touch_controller *out)
{
	touch->buttons = msg->touch.buttons & 0xf;
	if (touch_empty_activity(ctx, 1, touch, msg, received_ns))
		return false;
	vec3f gyro, accel;
	cv1touch_sample_time t = touch_sample_imu(ctx, 1, touch, msg, received_ns, &gyro, &accel);
	touch_decode_inputs(touch, msg);

	memset(out, 0, sizeof *out);
	out->calibrated = true;
	out->device_id = touch->base.id;
	out->device_time_ns = t.device_ns;
	out->received_host_ns = received_ns;
	out->buttons = touch->buttons;
	out->trigger = touch->trigger;
	out->grip = touch->grip;
	out->stick[0] = touch->stick[0];
	out->stick[1] = touch->stick[1];
	out->cap[0] = touch->cap_stick;
	out->cap[1] = touch->cap_b_y;
	out->cap[2] = touch->cap_trigger;
	out->cap[3] = touch->cap_a_x;
	out->cap[4] = touch->cap_rest;
	out->imu_accel[0] = accel.x;
	out->imu_accel[1] = accel.y;
	out->imu_accel[2] = accel.z;
	out->imu_gyro[0] = gyro.x;
	out->imu_gyro[1] = gyro.y;
	out->imu_gyro[2] = gyro.z;
	return true;
}

#endif
