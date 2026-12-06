#ifndef ESC_SENSORS_MATH_H
#define ESC_SENSORS_MATH_H

#include "esc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Trimmed mean of 4 samples: drop min & max, average middle 2 (rounded). */
uint16_t esc_adc_trimmed_mean4(const uint16_t samples[4]);

/* Initialize default zero-current offsets (VDDA / 2 = 1650 mV). */
void esc_cal_init_default(esc_cal_t *cal, uint16_t vdda_mv);

/* Running zero-current offset calibration accumulator (must run at ALL_OFF). */
typedef struct {
    uint32_t sum_mv[4];
    uint16_t count;
    uint16_t target;
    bool     active;
} esc_cal_accum_t;

void esc_cal_accum_start(esc_cal_accum_t *acc, uint16_t target_samples);
/* Returns 0 while still collecting, 1 when completed & valid, -1 if out of valid range. */
int  esc_cal_accum_feed(esc_cal_accum_t *acc, const esc_raw_sample_t *raw, esc_cal_t *out_cal);

/* Convert raw 12-bit ADC sample + actual VDDA(mV) + calibration into physical mV / mA. */
void esc_sensors_convert(const esc_raw_sample_t *raw, const esc_cal_t *cal, esc_meas_t *out);

/* Encode dead-time (ns) into STM32 TIM1 BDTR.DTG[7:0] register value (RM0368 Table 83).
 * Writes the actual achieved dead-time in nanoseconds to *out_actual_ns if non-NULL. */
uint8_t esc_tim1_encode_dtg(uint32_t dt_ns, uint32_t tim_clk_hz, uint32_t *out_actual_ns);

#ifdef __cplusplus
}
#endif

#endif /* ESC_SENSORS_MATH_H */
