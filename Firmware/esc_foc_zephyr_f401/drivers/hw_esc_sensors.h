#ifndef HW_ESC_SENSORS_H
#define HW_ESC_SENSORS_H

#include <stdbool.h>
#include <stdint.h>

#include "esc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 20 kHz DMA2_Stream0 TC callback invoked immediately after all 8 ADC channels finish
 * (~10.3 us after TIM1_CC4 valley trigger) to execute the fast FOC control loop. */
typedef void (*hw_esc_foc_isr_cb_t)(const uint16_t raw8[ESC_ADC_NUM_CH], uint16_t vdda_mv);

int     hw_esc_sensors_init(hw_esc_foc_isr_cb_t foc_cb);
void    hw_esc_sensors_trigger_isr(void);
int     hw_esc_sensors_sample(esc_raw_sample_t *out);
uint8_t hw_esc_zcd_read_fast(void);
void    hw_esc_led_set(uint8_t on);

#ifdef __cplusplus
}
#endif

#endif /* HW_ESC_SENSORS_H */
