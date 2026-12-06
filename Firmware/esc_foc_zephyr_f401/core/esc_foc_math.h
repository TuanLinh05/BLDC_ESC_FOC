#ifndef ESC_FOC_MATH_H
#define ESC_FOC_MATH_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ESC_FOC_PI              3.14159265358979323846f
#define ESC_FOC_TWO_PI          6.28318530717958647692f
#define ESC_FOC_HALF_PI         1.57079632679489661923f
#define ESC_FOC_SQRT3           1.73205080756887729352f
#define ESC_FOC_INV_SQRT3       0.57735026918962576451f
#define ESC_FOC_SQRT3_OVER_2    0.86602540378443864676f
#define ESC_FOC_TWO_THIRDS      0.66666666666666666667f

/* Clamp x into [lo, hi] (returns lo if NaN). */
float esc_foc_clampf(float x, float lo, float hi);

/* Wrap angle into [0, 2*pi). */
float esc_foc_wrap_2pi(float angle_rad);

/* Wrap angle error into [-pi, +pi). */
float esc_foc_wrap_pi(float angle_rad);

/* Fast Cortex-M4F LUT + linear-interpolated sin/cos (< 5e-5 max absolute error). */
void esc_foc_sincos(float angle_rad, float *out_sin, float *out_cos);

/* Amplitude-invariant 3-shunt Clarke transform (cancels common-mode ADC offset). */
void esc_foc_clarke(float ia, float ib, float ic, float *i_alpha, float *i_beta);

/* Park transform: stationary (alpha, beta) -> synchronous rotating (d, q). */
void esc_foc_park(float i_alpha, float i_beta, float sin_t, float cos_t,
                  float *i_d, float *i_q);

/* Inverse Park transform: synchronous (d, q) -> stationary (alpha, beta). */
void esc_foc_inv_park(float v_d, float v_q, float sin_t, float cos_t,
                      float *v_alpha, float *v_beta);

/* Circular voltage vector limiter: scales (v_d, v_q) proportionally if magnitude > v_max.
 * Returns true if saturation occurred (used for anti-windup). */
bool esc_foc_limit_voltage(float *v_d, float *v_q, float v_max);

/* 7-segment Center-Aligned Space Vector PWM via Min-Max zero-sequence injection.
 * Linearly utilizes up to V_bus / sqrt(3) (+15.47% vs sinusoidal PWM).
 * Output duties da, db, dc are bounded strictly within [duty_min, duty_max]. */
void esc_foc_svpwm(float v_alpha, float v_beta, float v_bus,
                   float duty_min, float duty_max,
                   float *da, float *db, float *dc);

/* Smooth linear-ramp dead-time voltage error compensation for a single phase.
 * dt_frac = t_dead / T_pwm (e.g., 1000 ns / 50 us = 0.02f). */
float esc_foc_deadtime_comp(float i_phase_a, float v_bus_v, float dt_frac, float i_thresh_a);

#ifdef __cplusplus
}
#endif

#endif /* ESC_FOC_MATH_H */
