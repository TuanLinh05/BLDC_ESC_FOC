#ifndef ESC_FOC_OBSERVER_H
#define ESC_FOC_OBSERVER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 2nd-order critically damped Angle-Tracking Phase-Locked Loop (shared by Observer & MT6701) */
typedef struct {
    float kp;            /* 2 * zeta * wn (rad/s) */
    float ki;            /* wn^2 (rad/s^2) */
    float theta_rad;     /* Filtered electrical angle [0, 2*pi) */
    float omega_e_rads;  /* Filtered electrical angular velocity (rad/s) */
    float omega_max_rads;
} esc_foc_pll_t;

/* Nonlinear Flux-Linkage Observer (Ortega / VESC-style) in stationary alpha-beta frame */
typedef struct {
    float rs_ohm;        /* Stator phase resistance (Ohm) */
    float ls_h;          /* Stator phase inductance (H) */
    float flux_wb;       /* Permanent-magnet flux linkage psi_f (Wb, phase peak) */
    float obs_bw_rads;   /* Dimensionless radial convergence rate (rad/s) */
    uint8_t pole_pairs;

    /* Observer states: total stator flux linkage x = Ls * i_s + psi_f * [cos, sin]^T */
    float x_alpha;
    float x_beta;
    float eta_alpha;     /* Estimated rotor flux vector alpha (Wb) */
    float eta_beta;      /* Estimated rotor flux vector beta (Wb) */
    float flux_ratio;    /* Smoothed ||eta|| / psi_f (ideal = 1.0) */

    esc_foc_pll_t pll;
    uint16_t      lock_ticks;
    bool          locked;
} esc_foc_obs_t;

void  esc_foc_pll_init(esc_foc_pll_t *pll, float bw_rads, float omega_max_rads);
void  esc_foc_pll_reset(esc_foc_pll_t *pll, float theta_rad, float omega_e_rads);
void  esc_foc_pll_update(esc_foc_pll_t *pll, float theta_meas_rad, float dt_s);

void  esc_foc_obs_init(esc_foc_obs_t *obs, float rs_ohm, float ls_h, float flux_wb,
                       float obs_bw_rads, float pll_bw_rads, uint8_t pole_pairs);
void  esc_foc_obs_reset(esc_foc_obs_t *obs, float theta_e_rad, float omega_e_rads,
                        float i_alpha, float i_beta);

/* Update flux observer at 20 kHz with previously applied (v_alpha, v_beta) and measured (i_alpha, i_beta). */
void  esc_foc_obs_update(esc_foc_obs_t *obs, float v_alpha, float v_beta,
                         float i_alpha, float i_beta, float dt_s);

float esc_foc_obs_get_rpm(const esc_foc_obs_t *obs);

#ifdef __cplusplus
}
#endif

#endif /* ESC_FOC_OBSERVER_H */
