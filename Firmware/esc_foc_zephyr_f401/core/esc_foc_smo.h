#ifndef ESC_FOC_SMO_H
#define ESC_FOC_SMO_H

#include <stdbool.h>
#include <stdint.h>

#include "esc_foc_observer.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Continuous-boundary Sliding-Mode Observer (SMO) with adaptive BEMF LPF & phase-lag compensation.
 * Runs in stationary alpha-beta frame at 16 kHz alongside or in place of the Ortega flux observer. */
typedef struct {
    float rs_ohm;        /* Stator phase resistance (Ohm) */
    float ls_h;          /* Stator phase inductance (H) */
    float flux_wb;       /* Permanent-magnet flux linkage psi_f (Wb, phase peak) */
    uint8_t pole_pairs;

    /* Current observer & filtered equivalent BEMF states */
    float i_hat_alpha;
    float i_hat_beta;
    float e_hat_alpha;
    float e_hat_beta;
    float bemf_prev_rad;
    float bemf_omega_lpf;
    float bemf_ratio;    /* Smoothed |E_est| / (|omega_e| * psi_f), ideal = 1.0 */
    bool  bemf_angle_init;

    esc_foc_pll_t pll;
    uint16_t      lock_ticks;
    bool          locked;
} esc_foc_smo_t;

void  esc_foc_smo_init(esc_foc_smo_t *smo, float rs_ohm, float ls_h, float flux_wb,
                       float pll_bw_rads, uint8_t pole_pairs);
void  esc_foc_smo_reset(esc_foc_smo_t *smo, float theta_e_rad, float omega_e_rads,
                        float i_alpha, float i_beta);
void  esc_foc_smo_update(esc_foc_smo_t *smo, float v_alpha, float v_beta,
                         float i_alpha, float i_beta, float dt_s);
float esc_foc_smo_get_rpm(const esc_foc_smo_t *smo);

#ifdef __cplusplus
}
#endif

#endif /* ESC_FOC_SMO_H */
