#ifndef HW_ESC_POWER_H
#define HW_ESC_POWER_H

#include <stdbool.h>
#include <stdint.h>
#include "esc_types.h"

typedef void (*hw_esc_zcd_isr_cb_t)(uint8_t zcd_mask, uint32_t now_us);
typedef void (*hw_esc_comm_isr_cb_t)(uint32_t now_us);

int      hw_esc_power_init(hw_esc_zcd_isr_cb_t zcd_cb, hw_esc_comm_isr_cb_t comm_cb);
void     hw_esc_power_all_off(void);
void     hw_esc_power_apply(const esc_hw_cmd_t *cmd);

/* Free-running 32-bit 1 MHz (1 us/tick) hardware clock from TIM2->CNT */
uint32_t hw_esc_time_us(void);

/* Sensorless 6-Step microsecond ISR hardware control */
bool     hw_esc_power_is_sensorless_active(void);
void     hw_esc_power_sensorless_start(uint8_t hi_ph, uint8_t lo_ph,
                                       uint16_t duty_pm, uint32_t first_alarm_us);
void     hw_esc_power_sensorless_set_duty(uint16_t duty_pm);
void     hw_esc_power_commutate_isr(uint8_t hi_ph, uint8_t lo_ph, uint16_t duty_pm);
void     hw_esc_power_set_comm_alarm_isr(uint32_t alarm_us);

#endif /* HW_ESC_POWER_H */
