#ifndef ESC_FOC_MATH_H
#define ESC_FOC_MATH_H

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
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

/* Slow fallback for angle wrap outside [-2*pi, 4*pi) or non-finite inputs. */
float esc_foc_wrap_2pi_slow(float angle_rad);

/* Clamp x into [lo, hi] (returns lo if NaN). Inlined to eliminate cross-TU call overhead in 16 kHz ISR. */
static inline float esc_foc_clampf(float x, float lo, float hi)
{
    if (!(x >= lo)) { /* Also traps NaN cleanly */
        return lo;
    }
    if (x > hi) {
        return hi;
    }
    return x;
}

/* Wrap angle into [0, 2*pi). Compact 2-branch inline fast path covers [-2*pi, 4*pi). */
static inline float esc_foc_wrap_2pi(float angle_rad)
{
    if (angle_rad >= 0.0f) {
        if (angle_rad < ESC_FOC_TWO_PI) {
            return angle_rad;
        }
        float w = angle_rad - ESC_FOC_TWO_PI;
        if (w < ESC_FOC_TWO_PI) {
            return w;
        }
    } else if (angle_rad >= -ESC_FOC_TWO_PI) {
        float w = angle_rad + ESC_FOC_TWO_PI;
        return (w < ESC_FOC_TWO_PI) ? w : 0.0f;
    }
    return esc_foc_wrap_2pi_slow(angle_rad);
}

/* Wrap angle error into [-pi, +pi). Compact fast path covers [-3*pi, +3*pi). */
static inline float esc_foc_wrap_pi(float angle_rad)
{
    if (angle_rad >= -ESC_FOC_PI) {
        if (angle_rad < ESC_FOC_PI) {
            return angle_rad;
        }
        float w = angle_rad - ESC_FOC_TWO_PI;
        if (w < ESC_FOC_PI) {
            return w;
        }
    } else if (angle_rad >= -3.0f * ESC_FOC_PI) {
        return angle_rad + ESC_FOC_TWO_PI;
    }
    return esc_foc_wrap_2pi_slow(angle_rad + ESC_FOC_PI) - ESC_FOC_PI;
}

/* Fast Cortex-M4F LUT + linear-interpolated sin/cos (< 5e-5 max absolute error). */
void esc_foc_sincos(float angle_rad, float *out_sin, float *out_cos);

/* Fast single-precision atan2f in [-pi, +pi] (< 2e-5 rad error, 1 vdiv on Cortex-M4F). */
float esc_foc_fast_atan2f(float y, float x);

/* Amplitude-invariant 3-shunt Clarke transform (cancels common-mode ADC offset). */
static inline void esc_foc_clarke(float ia, float ib, float ic, float *i_alpha, float *i_beta)
{
    if (i_alpha != NULL) {
        *i_alpha = (2.0f * ia - ib - ic) * (1.0f / 3.0f);
    }
    if (i_beta != NULL) {
        *i_beta = (ib - ic) * ESC_FOC_INV_SQRT3;
    }
}

/* Park transform: stationary (alpha, beta) -> synchronous rotating (d, q). */
static inline void esc_foc_park(float i_alpha, float i_beta, float sin_t, float cos_t,
                                float *i_d, float *i_q)
{
    if (i_d != NULL) {
        *i_d = i_alpha * cos_t + i_beta * sin_t;
    }
    if (i_q != NULL) {
        *i_q = -i_alpha * sin_t + i_beta * cos_t;
    }
}

/* Inverse Park transform: synchronous (d, q) -> stationary (alpha, beta). */
static inline void esc_foc_inv_park(float v_d, float v_q, float sin_t, float cos_t,
                                    float *v_alpha, float *v_beta)
{
    if (v_alpha != NULL) {
        *v_alpha = v_d * cos_t - v_q * sin_t;
    }
    if (v_beta != NULL) {
        *v_beta = v_d * sin_t + v_q * cos_t;
    }
}

/* Circular voltage vector limiter: scales (v_d, v_q) proportionally if magnitude > v_max.
 * Returns true if saturation occurred (used for anti-windup). */
static inline bool esc_foc_limit_voltage(float *v_d, float *v_q, float v_max)
{
    if (v_d == NULL || v_q == NULL || v_max <= 0.0f) {
        if (v_d != NULL) {
            *v_d = 0.0f;
        }
        if (v_q != NULL) {
            *v_q = 0.0f;
        }
        return true;
    }
    float vd = *v_d;
    float vq = *v_q;
    if (!isfinite(vd + vq + v_max)) {
        *v_d = 0.0f;
        *v_q = 0.0f;
        return true;
    }
    float mag2  = vd * vd + vq * vq;
    float vmax2 = v_max * v_max;
    if (mag2 > vmax2 && mag2 > 1e-12f) {
        float scale = v_max / sqrtf(mag2);
        *v_d        = vd * scale;
        *v_q        = vq * scale;
        return true;
    }
    return false;
}

/* 7-segment Center-Aligned Space Vector PWM via Min-Max zero-sequence injection.
 * Linearly utilizes up to V_bus / sqrt(3) (+15.47% vs sinusoidal PWM).
 * Output duties da, db, dc are bounded strictly within [duty_min, duty_max]. */
void esc_foc_svpwm(float v_alpha, float v_beta, float v_bus,
                   float duty_min, float duty_max,
                   float *da, float *db, float *dc);

/* Zero-division inline dead-time ramp when caller precomputes v_dt = dt_frac * v_bus and inv_thresh. */
static inline float esc_foc_deadtime_comp_fast(float i_phase_a, float v_dt, float inv_thresh)
{
    float ratio = esc_foc_clampf(i_phase_a * inv_thresh, -1.0f, 1.0f);
    return ratio * v_dt;
}

/* Smooth linear-ramp dead-time voltage error compensation for a single phase.
 * dt_frac = t_dead / T_pwm (e.g., 1200 ns / 62.5 us = 0.0192f). */
static inline float esc_foc_deadtime_comp(float i_phase_a, float v_bus_v,
                                          float dt_frac, float i_thresh_a)
{
    if (v_bus_v <= 0.0f || dt_frac <= 0.0f) {
        return 0.0f;
    }
    float v_dt = dt_frac * v_bus_v;
    if (i_thresh_a <= 1e-4f) {
        return (i_phase_a >= 0.0f) ? v_dt : -v_dt;
    }
    float ratio = esc_foc_clampf(i_phase_a / i_thresh_a, -1.0f, 1.0f);
    return ratio * v_dt;
}

#ifdef __cplusplus
}
#endif

#endif /* ESC_FOC_MATH_H */
