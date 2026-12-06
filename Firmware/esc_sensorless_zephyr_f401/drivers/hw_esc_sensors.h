#ifndef HW_ESC_SENSORS_H
#define HW_ESC_SENSORS_H

#include <stdbool.h>
#include <stdint.h>
#include "esc_types.h"

int     hw_esc_sensors_init(void);
void    hw_esc_sensors_trigger_isr(void);
int     hw_esc_sensors_sample(esc_raw_sample_t *out, bool refresh_vdda);
uint8_t hw_esc_zcd_read_fast(void);
void    hw_esc_led_set(uint8_t on);

#endif /* HW_ESC_SENSORS_H */
