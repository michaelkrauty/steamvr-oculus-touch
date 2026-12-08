// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 michaelkrauty

/* Sensor startup retry loops, against a virtual clock that sleeps and slow
 * transfers both advance. */
#undef NDEBUG
#include <assert.h>
#include <errno.h>
#include <libusb.h>
#include <stdio.h>
#include <string.h>
#include "sensor/startup-wait.c"

typedef struct {
	uint64_t now;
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
	fake *f = ctx;
	f->now += ms;
	f->sleeps++;
}

static uint64_t fake_now(void *ctx)
{
	return ((fake *)ctx)->now;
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

static void radio_retry_until_ack(void)
{
	fake f = { .bad_ff = 5, .bad_sum = 1 };
	assert(rift_sensor_esp770u_radio_retry(fake_xfer, fake_sleep, fake_now, &f, cmd, 2, 1000, 20) == 0);
	assert(f.calls == 7 && f.sleeps == 6);
}

static void radio_retry_timeout(void)
{
	fake f = { .never_ack = 1 };
	assert(rift_sensor_esp770u_radio_retry(fake_xfer, fake_sleep, fake_now, &f, cmd, 2, 1000, 20) == -EIO);
	assert(f.calls == 51 && f.now == 1000);
	/* Short commands and zero intervals fail cleanly without reading OOB or looping. */
	assert(rift_sensor_esp770u_radio_retry(fake_xfer, fake_sleep, fake_now, &f, cmd, 1, 1000, 20) == -EINVAL);
	fake f0 = { .never_ack = 1 };
	assert(rift_sensor_esp770u_radio_retry(fake_xfer, fake_sleep, fake_now, &f0, cmd, 2, 1000, 0) == -EIO);
	assert(f0.calls == 1 && f0.sleeps == 0);
}

static void radio_retry_usb_error(void)
{
	fake f = { .error = -4 };
	assert(rift_sensor_esp770u_radio_retry(fake_xfer, fake_sleep, fake_now, &f, cmd, 2, 1000, 20) == -4);
	assert(f.calls == 1 && f.sleeps == 0);
}

static int fake_read(void *ctx, uint16_t reg, uint16_t *val)
{
	fake *f = ctx;
	assert(reg == 0x301a);
	f->calls++;
	if (f->transient_reads && f->calls <= f->transient_reads)
		return f->calls == 1 ? -EIO : LIBUSB_ERROR_TIMEOUT;
	if (f->error == LIBUSB_ERROR_TIMEOUT)
		f->now += 1000; /* a control transfer that hits its 1 s timeout */
	if (f->error)
		return f->error;
	*val = f->calls <= f->idle_reads ? f->idle_val : 0x10dc;
	return 0;
}

static void wait_streaming(void)
{
	fake f = { .idle_val = 0x10d8, .idle_reads = 100 };
	uint16_t val = 0;
	assert(rift_sensor_ar0134_wait_streaming(fake_read, fake_sleep, fake_now, &f, 2500, 10, &val) == 0);
	assert(val == 0x10dc && f.calls == 101);
}

static void wait_streaming_timeout(void)
{
	fake f = { .idle_val = 0x10d8, .idle_reads = 1000000 };
	uint16_t val = 0;
	assert(rift_sensor_ar0134_wait_streaming(fake_read, fake_sleep, fake_now, &f, 2500, 10, &val) == -ETIMEDOUT);
	assert(val == 0x10d8 && f.calls == 251 && f.now == 2500);
	fake f0 = { .idle_val = 0x10d8, .idle_reads = 10 };
	assert(rift_sensor_ar0134_wait_streaming(fake_read, fake_sleep, fake_now, &f0, 2500, 0, &val) == -ETIMEDOUT);
	assert(f0.calls == 1 && f0.sleeps == 0);
}

static void wait_streaming_read_error(void)
{
	fake f = { .error = -1 };
	uint16_t val = 0x2406;
	assert(rift_sensor_ar0134_wait_streaming(fake_read, fake_sleep, fake_now, &f, 2500, 10, &val) == -1);
	assert(val == 0 && f.calls == 1 && f.sleeps == 0);
}

static void wait_streaming_transient(void)
{
	uint16_t val;
	fake f = { .transient_reads = 2 };
	assert(rift_sensor_ar0134_wait_streaming(fake_read, fake_sleep, fake_now, &f, 20, 10, &val) == 0);
	assert(f.calls == 3 && f.sleeps == 2);
	fake persistent = { .error = -EIO };
	assert(rift_sensor_ar0134_wait_streaming(fake_read, fake_sleep, fake_now, &persistent, 20, 10, &val) == -EIO);
	assert(persistent.calls == 3 && persistent.sleeps == 2);
}

/* A wedged sensor whose reads each block for the 1 s transfer timeout must not
 * stretch the 2.5 s deadline to 250 transfers. */
static void wait_streaming_wedged_counts_transfer_time(void)
{
	fake f = { .error = LIBUSB_ERROR_TIMEOUT };
	uint16_t val;
	assert(rift_sensor_ar0134_wait_streaming(fake_read, fake_sleep, fake_now, &f, 2500, 10, &val) == LIBUSB_ERROR_TIMEOUT);
	assert(f.calls == 3 && f.now == 3020);
}

int main(void)
{
	radio_retry_until_ack();
	radio_retry_timeout();
	radio_retry_usb_error();
	wait_streaming();
	wait_streaming_timeout();
	wait_streaming_read_error();
	wait_streaming_transient();
	wait_streaming_wedged_counts_transfer_time();
	puts("startup_wait: ok");
	return 0;
}
