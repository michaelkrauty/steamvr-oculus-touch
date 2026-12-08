#include <errno.h>
#include <libusb.h>

#include "../../log-output.h"
#include "startup-wait.h"

int rift_sensor_esp770u_radio_ack_ok(const uint8_t *buf, const uint8_t out[127])
{
	uint8_t sum = 0;

	if (out[0] != buf[0] || out[1] != buf[1])
		return 0;
	for (int i = 0; i < 127; i++)
		sum += out[i];
	return sum == 0;
}

/* The next sleep before retrying, or 0 once the deadline has passed. Elapsed
 * time includes the transfers themselves, which may block for their own timeout. */
static unsigned next_step(rift_sensor_now_ms_fn now_ms, void *ctx, uint64_t start,
		unsigned timeout_ms, unsigned interval_ms)
{
	uint64_t elapsed = now_ms(ctx) - start;
	if (interval_ms == 0 || elapsed >= timeout_ms)
		return 0;
	return interval_ms < timeout_ms - elapsed ? interval_ms : (unsigned)(timeout_ms - elapsed);
}

int rift_sensor_esp770u_radio_retry(rift_sensor_radio_xfer_fn xfer,
		rift_sensor_sleep_ms_fn sleep_ms, rift_sensor_now_ms_fn now_ms, void *ctx,
		const uint8_t *buf, size_t len,
		unsigned timeout_ms, unsigned interval_ms)
{
	uint8_t out[127];
	unsigned attempts = 0;

	if (len < 2 || len > 126)
		return -EINVAL;
	uint64_t start = now_ms(ctx);

	for (;;) {
		int ret = xfer(ctx, buf, len, out);
		if (ret < 0)
			return ret;
		attempts++;
		if (rift_sensor_esp770u_radio_ack_ok(buf, out))
			return 0;
		if (attempts == 1)
			ohmd_log_printf("eSP770U: radio %02x %02x: unexpected reply %02x %02x, retrying\n",
				buf[0], buf[1], out[0], out[1]);
		unsigned step = next_step(now_ms, ctx, start, timeout_ms, interval_ms);
		if (step == 0) {
			ohmd_log_printf("eSP770U: radio %02x %02x: no valid reply after %u attempts (%llu ms), last %02x %02x\n",
				buf[0], buf[1], attempts, (unsigned long long)(now_ms(ctx) - start), out[0], out[1]);
			return -EIO;
		}
		sleep_ms(ctx, step);
	}
}

int rift_sensor_ar0134_wait_streaming(rift_sensor_reg_read_fn read,
		rift_sensor_sleep_ms_fn sleep_ms, rift_sensor_now_ms_fn now_ms, void *ctx,
		unsigned timeout_ms, unsigned interval_ms, uint16_t *val)
{
	uint64_t start = now_ms(ctx);
	int last_error = -ETIMEDOUT;
	*val = 0;

	for (;;) {
		int ret = read(ctx, 0x301a, val);
		if (ret < 0) {
			if (ret != -EIO && ret != -ETIMEDOUT && ret != LIBUSB_ERROR_TIMEOUT)
				return ret;
			last_error = ret;
		} else {
			if (*val & 0x0004) return 0;
			last_error = -ETIMEDOUT;
		}
		unsigned step = next_step(now_ms, ctx, start, timeout_ms, interval_ms);
		if (step == 0)
			return last_error;
		sleep_ms(ctx, step);
	}
}
