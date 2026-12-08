#ifndef __RIFT_SENSOR_STARTUP_WAIT_H__
#define __RIFT_SENSOR_STARTUP_WAIT_H__

/* Bounded retry loops used while a sensor comes up after stream start.
 * Transport, sleep and clock are injected so the loops can be unit-tested. */

#include <stddef.h>
#include <stdint.h>

typedef void (*rift_sensor_sleep_ms_fn)(void *ctx, unsigned ms);
/* Monotonic milliseconds; timeouts are measured against it, transfers included. */
typedef uint64_t (*rift_sensor_now_ms_fn)(void *ctx);

/* One radio command round trip: send buf, fill the 127-byte reply. */
typedef int (*rift_sensor_radio_xfer_fn)(void *ctx, const uint8_t *buf, size_t len,
		uint8_t out[127]);

/* True if out echoes the command bytes and sums to zero (mod 256). */
int rift_sensor_esp770u_radio_ack_ok(const uint8_t *buf, const uint8_t out[127]);

/* Sends buf until the reply validates. Negative transport errors are returned
 * at once; -EIO when no valid reply arrives within timeout_ms, retrying every
 * interval_ms. */
int rift_sensor_esp770u_radio_retry(rift_sensor_radio_xfer_fn xfer,
		rift_sensor_sleep_ms_fn sleep_ms, rift_sensor_now_ms_fn now_ms, void *ctx,
		const uint8_t *buf, size_t len,
		unsigned timeout_ms, unsigned interval_ms);

typedef int (*rift_sensor_reg_read_fn)(void *ctx, uint16_t reg, uint16_t *val);

/* Polls AR0134 reset register 0x301a until the streaming bit (0x0004) is set.
 * Transient read errors are retried; fatal errors return immediately. On timeout,
 * return the last transient error or -ETIMEDOUT after an idle read. */
int rift_sensor_ar0134_wait_streaming(rift_sensor_reg_read_fn read,
		rift_sensor_sleep_ms_fn sleep_ms, rift_sensor_now_ms_fn now_ms, void *ctx,
		unsigned timeout_ms, unsigned interval_ms, uint16_t *val);

#endif /* __RIFT_SENSOR_STARTUP_WAIT_H__ */
