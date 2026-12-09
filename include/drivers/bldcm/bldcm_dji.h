#ifndef __BREEZE_DRIVERS_BLDCM_DJI_H__
#define __BREEZE_DRIVERS_BLDCM_DJI_H__

#include <stdint.h>
#include <zephyr/device.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Cache a raw DJI ESC current command in protocol units; the caller must apply protocol limits. */
int motor_dji_set_current_raw(const struct device *dev, int16_t current);

#ifdef __cplusplus
}
#endif

#endif
