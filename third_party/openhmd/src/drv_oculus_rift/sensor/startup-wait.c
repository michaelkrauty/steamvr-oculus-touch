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

int rift_sensor_esp770u_radio_retry(rift_sensor_radio_xfer_fn xfer,
		rift_sensor_sleep_ms_fn sleep_ms, void *ctx,
		const uint8_t *buf, size_t len,
		unsigned timeout_ms, unsigned interval_ms)
{
	uint8_t out[127];
	unsigned waited = 0;
	unsigned attempts = 0;

	if (len < 2 || len > 126)
		return -EINVAL;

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
		if (waited >= timeout_ms || interval_ms == 0) {
			ohmd_log_printf("eSP770U: radio %02x %02x: no valid reply after %u attempts (%u ms), last %02x %02x\n",
				buf[0], buf[1], attempts, waited, out[0], out[1]);
			return -EIO;
		}
		unsigned step = interval_ms > timeout_ms - waited ? timeout_ms - waited : interval_ms;
		sleep_ms(ctx, step);
		waited += step;
	}
}

int rift_sensor_ar0134_wait_streaming(rift_sensor_reg_read_fn read,
		rift_sensor_sleep_ms_fn sleep_ms, void *ctx,
		unsigned timeout_ms, unsigned interval_ms, uint16_t *val)
{
	unsigned waited = 0;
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
		if (waited >= timeout_ms || interval_ms == 0)
			return last_error;
		unsigned step = interval_ms > timeout_ms - waited ? timeout_ms - waited : interval_ms;
		sleep_ms(ctx, step);
		waited += step;
	}
}
