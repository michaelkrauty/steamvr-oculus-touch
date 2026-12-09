#include "../../log-output.h"
#include <errno.h>
#include <libusb.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "../../platform.h"
#include "startup-wait.h"
#include "uvc.h"

#define XU_ENTITY	4
#define SENSOR_REG_SEL	2

static int ar0134_read_reg(libusb_device_handle *dev, uint16_t reg, uint16_t *val)
{
	unsigned char buf[6] = { 0x86, 0x20, reg >> 8, reg & 0xff, 0x00, 0x00 };
	int ret;

	ret = rift_sensor_uvc_set_cur(dev, 0, XU_ENTITY, SENSOR_REG_SEL, buf, sizeof buf);
	if (ret < 0)
		return ret;
	ret = rift_sensor_uvc_get_cur(dev, 0, XU_ENTITY, SENSOR_REG_SEL, buf, 3);
	if (ret < 0)
		return ret;
	if (ret < 3 || buf[0] != 0x86) {
		ohmd_log_fprintf(stderr, "%s(0x%x): invalid reply (%d bytes)\n", __func__, reg, ret);
		return -EIO;
	}
	*val = (buf[2] << 8) | buf[1];
	return ret;
}

static int ar0134_write_reg(libusb_device_handle *dev, uint16_t reg, uint16_t val)
{
	unsigned char buf[64] = { 0x06, 0x20, reg >> 8, reg & 0xff, val >> 8, val & 0xff };
	int ret;

	ret = rift_sensor_uvc_set_cur(dev, 0, XU_ENTITY, SENSOR_REG_SEL, buf, 6);
	if (ret < 0)
		return ret;
	ret = rift_sensor_uvc_get_cur(dev, 0, XU_ENTITY, SENSOR_REG_SEL, buf, sizeof buf);
	if (ret < 0)
		return ret;
	if (ret < 6 || buf[0] != 0x06 || buf[1] != 0x20 ||
	    buf[2] != (reg >> 8) || buf[3] != (reg & 0xff) ||
	    buf[4] != (val >> 8) || buf[5] != (val & 0xff)) {
		ohmd_log_fprintf(stderr, "%s(0x%04x, 0x%04x): invalid reply (%d bytes)\n",
			__func__, reg, val, ret);
		return -EIO;
	}
	return ret;
}

static int ar0134_read_cb(void *ctx, uint16_t reg, uint16_t *val)
{
	return ar0134_read_reg(ctx, reg, val);
}

static void ar0134_sleep_ms(void *ctx, unsigned ms)
{
	(void)ctx;
	ohmd_sleep(ms / 1000.0);
}

static uint64_t ar0134_now_ms(void *ctx)
{
	(void)ctx;
	return (uint64_t)(ohmd_get_tick() * 1000.0);
}

/* Sensor setup after stream start */
int rift_sensor_ar0134_init(libusb_device_handle *devh, bool usb2_mode)
{
	uint16_t val = 0;
	int ret;

#if 0
	for (int i = 0x3000; i < 0x3100; i += 2) {
		if (i % 16 == 0)
			ohmd_log_printf("%04x: ", i);
		ret = ar0134_read_reg(devh, i, &val);
		if (ret < 0) return ret;
		ohmd_log_printf("%04x ", val);
		if (i % 16 == 14)
			ohmd_log_printf("\n");
	}
#endif

	/* Read chip version and revision number registers */
	for (int i = 0; i < 10; i++) {
		ret = ar0134_read_reg(devh, 0x3000, &val);
		if (ret == LIBUSB_ERROR_NO_DEVICE || ret == LIBUSB_ERROR_ACCESS)
			break;
		if (ret < 0 || val != 0x2406) {
			ohmd_sleep(0.005); /* 5ms sleep between retries */
			continue;
		}
		break;
	}
	if (ret < 0) return ret;
	if (val != 0x2406) {
		ohmd_log_fprintf(stderr, "This is not an AR0134 sensor: 0x%04x\n", val);
		return -EIO;
	}

	/* The eSP770U firmware rewrites the sensor timing and exposure registers
	 * while it enables streaming after stream start. Wait for that before
	 * configuring anything, or it overwrites our settings. */
	ret = rift_sensor_ar0134_wait_streaming(ar0134_read_cb, ar0134_sleep_ms, ar0134_now_ms,
			devh, 2500, 10, &val);
	if (ret < 0) {
		ohmd_log_fprintf(stderr, "AR0134 did not start streaming: %d (0x301a = 0x%04x)\n",
			ret, val);
		return ret;
	}

	ret = ar0134_read_reg(devh, 0x300e, &val);
	if (ret < 0) return ret;
	if (val != 0x1300)
		ohmd_log_fprintf(stderr, "Unexpected revision number: 0x%04x\n", val);

	ret = ar0134_read_reg(devh, 0x30b0, &val);
	if (ret < 0) return ret;
	if (val != 0x0080)
		ohmd_log_fprintf(stderr, "Expected monochrome mode instead of 0x%04x\n", val);

	/* Disable embedded register data and statistics. For now we can't use
	 * this anyway. */
	ret = ar0134_read_reg(devh, 0x3064, &val);
	if (ret < 0) return ret;
	if (val != 0x1882 && val != 0x1982)
		ohmd_log_printf("Unexpected embedded data control: %04x\n", val);
	ret = ar0134_write_reg(devh, 0x3064, val & ~0x0180);
	if (ret < 0) return ret;

	/* Set data pedestal (black level) to zero */
	ret = ar0134_write_reg(devh, 0x301e, 0);
	if (ret < 0) return ret;

	/* Disable binning */
	ret = ar0134_write_reg(devh, 0x3032, 0x0000);
	if (ret < 0) return ret;

	/* Set all gain values to the default, in USB2 mode 0x0007 is used
 	 * instead. */
	if (usb2_mode)
		ret = ar0134_write_reg(devh, 0x305e, 0x0007);
	else
		ret = ar0134_write_reg(devh, 0x305e, 0x0020);
	if (ret < 0) return ret;

	/* This changes nothing, probably clear some already cleared bits. */
	ret = ar0134_read_reg(devh, 0x30b0, &val);
	if (ret < 0) return ret;
	val = 0x0080; /* val &= ~(?); */
	ret = ar0134_write_reg(devh, 0x30b0, val);
	if (ret < 0) return ret;

	/* Set vertical and horizontal capture ranges to maximum (0-959,
	 * 0-1279). */
	ret = ar0134_write_reg(devh, 0x3002, 0);
	if (ret < 0) return ret;
	ret = ar0134_write_reg(devh, 0x3006, 959);
	if (ret < 0) return ret;
	ret = ar0134_write_reg(devh, 0x3004, 0);
	if (ret < 0) return ret;
	ret = ar0134_write_reg(devh, 0x3008, 1279);
	if (ret < 0) return ret;

	/* Set minimum supported pixel clocks per line */
	ret = ar0134_write_reg(devh, 0x300c, 1388);
	if (ret < 0) return ret;

	/* Set a short line bit, needed for the 1388 pclk line length above. */
	ret = ar0134_read_reg(devh, 0x30b0, &val);
	if (ret < 0) return ret;
	val |= (1 << 10);
	ret = ar0134_write_reg(devh, 0x30b0, val);
	if (ret < 0) return ret;

	/* Set total number of lines, 37 lines vertical blanking */
	ret = ar0134_write_reg(devh, 0x300a, 997);
	if (ret < 0) return ret;

	/* Read number of pixel clocks per line, should be changed above. */
	ret = ar0134_read_reg(devh, 0x300c, &val);
	if (ret < 0) return ret;
	if (val != 1388)
		ohmd_log_fprintf(stderr, "Too many pixel clocks per line: %u\n", val);

	/* Set coarse integration time (in multiples of lines) and
	 * fine integration time (in multiples of the pixel clock). */
	ret = ar0134_write_reg(devh, 0x3012, 26); /* 26 lines */
	if (ret < 0) return ret;
	ret = ar0134_write_reg(devh, 0x3014, 646);
	if (ret < 0) return ret;
	ret = ar0134_read_reg(devh, 0x3012, &val);
	if (ret < 0) return ret;
	if (val != 26)
		ohmd_log_fprintf(stderr, "Failed to set coarse integration time: %u\n", val);
	ret = ar0134_read_reg(devh, 0x3014, &val);
	if (ret < 0) return ret;
	if (val != 646)
		ohmd_log_fprintf(stderr, "Failed to set fine integration time: %u\n", val);

	/* Stop streaming, trigger external exposure from nRF51288 */
	ret = ar0134_read_reg(devh, 0x301a, &val);
	if (ret < 0) return ret;
	if (val != 0x10dc)
		ohmd_log_fprintf(stderr, "Unexpected reset register value: 0x%04x\n", val);
	/* Force PLL always enabled */
	val |= 1 << 11;
	/* Enable trigger input pin */
	val |= 1 << 8;
	/* Disable streaming (switch to externally triggered mode) */
	val &= ~(1 << 2);
	ret = ar0134_write_reg(devh, 0x301a, val);
	if (ret < 0) return ret;

	/* Enable junction temperature sensor */
	ret = ar0134_read_reg(devh, 0x30b4, &val);
	if (ret < 0) return ret;
	/* Temperature sensor power */
	val |= 1 << 0;
	/* Start conversion */
	val |= 1 << 4;
	ret = ar0134_write_reg(devh, 0x30b4, val);
	if (ret < 0) return ret;

	/* Read 70 °C calibration point */
	uint16_t calib_70c;
	ret = ar0134_read_reg(devh, 0x30c6, &calib_70c);
	if (ret < 0) return ret;

	/* Read 50 °C calibration point */
	uint16_t calib_50c;
	ret = ar0134_read_reg(devh, 0x30c8, &calib_50c);
	if (ret < 0) return ret;

	/* Read temperature sensor */
	ret = ar0134_read_reg(devh, 0x30b2, &val);
	if (ret < 0) return ret;
	ohmd_log_printf("Temperature: %.1f °C\n", 50.0 + 20.0 * (val - calib_50c) /
	       (calib_70c - calib_50c));

	return 0;
}

int rift_sensor_ar0134_set_standby(libusb_device_handle *devh, bool standby)
{
	/* Reset register: bit 11 forces the PLL on, bit 8 enables the trigger input, bit 2 (stream)
	 * stays clear; init leaves 0x19d8. */
	return ar0134_write_reg(devh, 0x301a, standby ? 0x10d8 : 0x19d8);
}

int rift_sensor_ar0134_free_run(libusb_device_handle *devh)
{
	/* Power-on default: streaming on, external trigger off. Used before clearing alt 0 from
	 * standby so the eSP770U bridge sees a frame boundary and finishes SET_INTERFACE in ~40 ms
	 * instead of stalling for ~1 s waiting for one. */
	return ar0134_write_reg(devh, 0x301a, 0x10dc);
}
