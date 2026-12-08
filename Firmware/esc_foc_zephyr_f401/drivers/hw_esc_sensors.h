#ifndef HW_ESC_SENSORS_H
#define HW_ESC_SENSORS_H

#include <stdbool.h>
#include <stdint.h>

#include "esc_protocol.h"
#include "esc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 16 kHz DMA2_Stream0 TC callback (NVIC prio 0) invoked immediately after hardware-triggered
 * 8-rank ADC1 scan finishes (~10.29 us after TIM1_OC4REF->TIM2_TRGO valley pulse). */
typedef void (*hw_esc_foc_isr_cb_t)(const uint16_t raw8[ESC_ADC_NUM_CH], uint16_t vdda_mv);

int      hw_esc_sensors_init(hw_esc_foc_isr_cb_t foc_cb);
void     hw_esc_sensors_set_hw_trigger(bool enable);
void     hw_esc_sensors_trigger_isr(void);
int      hw_esc_sensors_sample(esc_raw_sample_t *out);
void     hw_esc_sensors_get_perf(bool reset, esc_perf_stats_t *out);
bool     hw_esc_sensors_consume_hard_overrun(void);
uint32_t hw_esc_sensors_get_cycles(void);
uint32_t hw_esc_sensors_get_flash_acr(void);
uint8_t  hw_esc_zcd_read_fast(void);
void     hw_esc_led_set(uint8_t on);

#ifdef __cplusplus
}
#endif

#endif /* HW_ESC_SENSORS_H */
