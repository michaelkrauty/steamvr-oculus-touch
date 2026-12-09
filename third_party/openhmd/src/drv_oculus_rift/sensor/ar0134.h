#ifndef __AR0134_H__
#define __AR0134_H__

#include <libusb.h>
#include <stdbool.h>

int rift_sensor_ar0134_init(libusb_device_handle *devh, bool usb2_mode);
/* Soft standby with the PLL and trigger input off, or back to externally triggered exposure. */
int rift_sensor_ar0134_set_standby(libusb_device_handle *devh, bool standby);
/* Free-running stream mode (power-on default 0x10dc) so the bridge clears alt 0 without waiting. */
int rift_sensor_ar0134_free_run(libusb_device_handle *devh);

#endif /* __AR0134_H__ */
