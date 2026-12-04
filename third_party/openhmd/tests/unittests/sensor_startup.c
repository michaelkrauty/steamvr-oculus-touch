/* Unit Tests - sensor startup retry loops */

#include <errno.h>
#include <libusb.h>
#include <string.h>
#include "tests.h"
#include "drv_oculus_rift/sensor/startup-wait.h"

typedef struct {
	int calls;
	int sleeps;
	int bad_ff;       /* replies of all 0xff before the ack */
	int bad_sum;      /* then replies with a wrong checksum */
	int never_ack;
	int error;        /* transport error to return, 0 for none */
	uint16_t idle_val;
	int idle_reads;   /* reads returning idle_val before streaming */
	int transient_reads;
} fake;

static void fake_sleep(void *ctx, unsigned ms)
{
	(void)ms;
	((fake *)ctx)->sleeps++;
}

static int fake_xfer(void *ctx, const uint8_t *buf, size_t len, uint8_t out[127])
{
	fake *f = ctx;
	(void)len;
	f->calls++;
	if (f->error)
		return f->error;
	if (f->never_ack || f->calls <= f->bad_ff) {
		memset(out, 0xff, 127);
		return 0;
	}
	/* status reply with a nonzero payload and a zero checksum */
	memset(out, 0, 127);
	out[0] = buf[0];
	out[1] = buf[1];
	out[2] = 0x5a;
	out[40] = 0x13;
	uint8_t sum = 0;
	for (int i = 0; i < 126; i++)
		sum += out[i];
	out[126] = (uint8_t)-sum;
	if (f->calls <= f->bad_ff + f->bad_sum)
		out[126]++;
	return 0;
}

static const uint8_t cmd[2] = { 0x61, 0x12 };

void test_esp770u_radio_retry_until_ack()
{
	fake f = { .bad_ff = 5, .bad_sum = 1 };
	TAssert(rift_sensor_esp770u_radio_retry(fake_xfer, fake_sleep, &f, cmd, 2, 1000, 20) == 0);
	TAssert(f.calls == 7);
	TAssert(f.sleeps == 6);
}

void test_esp770u_radio_retry_timeout()
{
	fake f = { .never_ack = 1 };
	TAssert(rift_sensor_esp770u_radio_retry(fake_xfer, fake_sleep, &f, cmd, 2, 1000, 20) == -EIO);
	TAssert(f.calls == 51);
	/* Short commands and zero intervals fail cleanly without reading OOB or looping. */
	TAssert(rift_sensor_esp770u_radio_retry(fake_xfer, fake_sleep, &f, cmd, 1, 1000, 20) == -EINVAL);
	fake f0 = { .never_ack = 1 };
	TAssert(rift_sensor_esp770u_radio_retry(fake_xfer, fake_sleep, &f0, cmd, 2, 1000, 0) == -EIO);
	TAssert(f0.calls == 1 && f0.sleeps == 0);
}

void test_esp770u_radio_retry_usb_error()
{
	fake f = { .error = -4 };
	TAssert(rift_sensor_esp770u_radio_retry(fake_xfer, fake_sleep, &f, cmd, 2, 1000, 20) == -4);
	TAssert(f.calls == 1 && f.sleeps == 0);
}

static int fake_read(void *ctx, uint16_t reg, uint16_t *val)
{
	fake *f = ctx;
	TAssert(reg == 0x301a);
	f->calls++;
	if (f->transient_reads && f->calls <= f->transient_reads)
		return f->calls == 1 ? -EIO : LIBUSB_ERROR_TIMEOUT;
	if (f->error)
		return f->error;
	*val = f->calls <= f->idle_reads ? f->idle_val : 0x10dc;
	return 0;
}

void test_ar0134_wait_streaming()
{
	fake f = { .idle_val = 0x10d8, .idle_reads = 100 };
	uint16_t val = 0;
	TAssert(rift_sensor_ar0134_wait_streaming(fake_read, fake_sleep, &f, 2500, 10, &val) == 0);
	TAssert(val == 0x10dc && f.calls == 101);
}

void test_ar0134_wait_streaming_timeout()
{
	fake f = { .idle_val = 0x10d8, .idle_reads = 1000000 };
	uint16_t val = 0;
	TAssert(rift_sensor_ar0134_wait_streaming(fake_read, fake_sleep, &f, 2500, 10, &val) == -ETIMEDOUT);
	TAssert(val == 0x10d8 && f.calls == 251);
	fake f0 = { .idle_val = 0x10d8, .idle_reads = 10 };
	TAssert(rift_sensor_ar0134_wait_streaming(fake_read, fake_sleep, &f0, 2500, 0, &val) == -ETIMEDOUT);
	TAssert(f0.calls == 1 && f0.sleeps == 0);
}

void test_ar0134_wait_streaming_read_error()
{
	fake f = { .error = -1 };
	uint16_t val = 0x2406;
	TAssert(rift_sensor_ar0134_wait_streaming(fake_read, fake_sleep, &f, 2500, 10, &val) == -1);
	TAssert(val == 0 && f.calls == 1 && f.sleeps == 0);
}

void test_ar0134_wait_streaming_transient()
{
	uint16_t val;
	fake f = { .transient_reads = 2 };
	TAssert(rift_sensor_ar0134_wait_streaming(fake_read, fake_sleep, &f, 20, 10, &val) == 0);
	TAssert(f.calls == 3 && f.sleeps == 2);
	fake persistent = { .error = -EIO };
	TAssert(rift_sensor_ar0134_wait_streaming(fake_read, fake_sleep, &persistent, 20, 10, &val) == -EIO);
	TAssert(persistent.calls == 3 && persistent.sleeps == 2);
}
