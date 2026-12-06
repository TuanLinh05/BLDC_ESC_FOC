#include "esc_foc_ctrl.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "esc_foc_math.h"

#define FOC_IDENT_CURR1_A       0.8f    /* 2-point differential Rs + dead-time ID */
#define FOC_IDENT_CURR2_A       1.8f
#define FOC_IDENT_P1_SETTLE_S   0.12f
#define FOC_IDENT_P1_END_S      0.24f
#define FOC_IDENT_P2_SETTLE_S   0.36f
#define FOC_IDENT_P2_END_S      0.48f
#define FOC_IDENT_LS_SETTLE_S   0.52f   /* Phase 3: 2 kHz single-bin DFT Ls ID around 1.6 A DC */
#define FOC_IDENT_LS_END_S      0.64f
#define FOC_IDENT_LS_VHF_V      0.22f
#define FOC_IDENT_LS_BIAS_A     1.6f

#define FOC_FLUX_ALIGN_S        0.25f   /* Dynamic psi_f ID: align -> gentle I-f ramp -> steady BEMF */
#define FOC_FLUX_RAMP_END_S     1.05f
#define FOC_FLUX_SETTLE_S       1.25f
#define FOC_FLUX_END_S          1.55f
#define FOC_FLUX_TARGET_ERPM    10500.0f /* 1500 RPM @ 7 PP (~940 mV clean BEMF, gentle spin) */

#define FOC_FLY_LISTEN_S        0.035f  /* 35 ms passive BEMF window for Flying Start (fast catch) */
#define FOC_FLY_MIN_OMEGA       350.0f  /* ~477 RPM @ 7 PP */
#define FOC_FLY_MIN_VALID_TICKS 200u

#define FOC_ALIGN_STEP0_S       0.30f
#define FOC_ALIGN_STEP1_S       0.55f
#define FOC_OBS_UNLOCK_LIMIT_MS 150u    /* Trip STALL if observer loses lock > 150 ms */
#define FOC_IF_MAX_TIME_S       2.5f    /* Fail-safe cap on sensorless I-f startup ramp */

static bool is_sensorless_mode(esc_foc_sensor_t s)
{
    return (s == ESC_FOC_SENSOR_OBSERVER) ||
           (s == ESC_FOC_SENSOR_SMO) ||
           (s == ESC_FOC_SENSOR_HYBRID);
}

static float hybrid_blend_alpha(const esc_foc_t *foc)
{
    if (!foc->obs.locked && foc->smo.locked) {
        return 0.0f; /* 100% SMO */
    }
    if (foc->obs.locked && !foc->smo.locked) {
        return 1.0f; /* 100% Ortega */
    }
    float rpm_abs = fabsf(foc->smo.pll.omega_e_rads) * (60.0f / (ESC_FOC_TWO_PI * (float)foc->par.pole_pairs));
    /* Smooth transition: 100% SMO <= 1400 RPM, linear blend 1400..2200 RPM, 100% Ortega >= 2200 RPM */
    return esc_foc_clampf((rpm_abs - 1400.0f) / 800.0f, 0.0f, 1.0f);
}

static bool active_observer_locked(const esc_foc_t *foc)
{
    if (foc->sensor_mode == ESC_FOC_SENSOR_SMO) {
        return foc->smo.locked;
    }
    if (foc->sensor_mode == ESC_FOC_SENSOR_HYBRID) {
        return foc->smo.locked || foc->obs.locked;
    }
    return foc->obs.locked;
}

static float active_observer_theta(const esc_foc_t *foc)
{
    if (foc->sensor_mode == ESC_FOC_SENSOR_SMO) {
        return foc->smo.pll.theta_rad;
    }
    if (foc->sensor_mode == ESC_FOC_SENSOR_HYBRID) {
        float a      = hybrid_blend_alpha(foc);
        float th_smo = foc->smo.pll.theta_rad;
        float diff   = esc_foc_wrap_pi(foc->obs.pll.theta_rad - th_smo);
        return esc_foc_wrap_2pi(th_smo + a * diff);
    }
    return foc->obs.pll.theta_rad;
}

static float active_observer_omega(const esc_foc_t *foc)
{
    if (foc->sensor_mode == ESC_FOC_SENSOR_SMO) {
        return foc->smo.pll.omega_e_rads;
    }
    if (foc->sensor_mode == ESC_FOC_SENSOR_HYBRID) {
        float a = hybrid_blend_alpha(foc);
        return (1.0f - a) * foc->smo.pll.omega_e_rads + a * foc->obs.pll.omega_e_rads;
    }
    return foc->obs.pll.omega_e_rads;
}

static void recompute_derived_gains(esc_foc_t *foc, bool reset_states)
{
    float omega_cc = ESC_FOC_TWO_PI * foc->par.curr_bw_hz;
    foc->kp_dq     = omega_cc * foc->par.ls_h;
    foc->ki_dq     = omega_cc * foc->par.rs_ohm;

    if (reset_states) {
        esc_foc_obs_init(&foc->obs,
                         foc->par.rs_ohm,
                         foc->par.ls_h,
                         foc->par.flux_wb,
                         foc->par.obs_bw_rads,
                         foc->par.pll_bw_rads,
                         foc->par.pole_pairs);
        esc_foc_smo_init(&foc->smo,
                         foc->par.rs_ohm,
                         foc->par.ls_h,
                         foc->par.flux_wb,
                         foc->par.pll_bw_rads,
                         foc->par.pole_pairs);
        esc_foc_pll_init(&foc->enc_pll, foc->par.pll_bw_rads, 15000.0f);
        esc_foc_pll_init(&foc->fly_pll, 500.0f, 15000.0f);
    } else {
        /* Update coefficients in-place without destroying active observer angle/lock */
        foc->obs.rs_ohm      = foc->par.rs_ohm;
        foc->obs.ls_h        = foc->par.ls_h;
        foc->obs.flux_wb     = foc->par.flux_wb;
        foc->obs.obs_bw_rads = foc->par.obs_bw_rads;
        foc->smo.rs_ohm      = foc->par.rs_ohm;
        foc->smo.ls_h        = foc->par.ls_h;
        foc->smo.flux_wb     = foc->par.flux_wb;
    }
}

void esc_foc_params_default_a2212(esc_foc_params_t *p)
{
    if (p == NULL) {
        return;
    }
    p->pole_pairs         = 7u;        /* A2212 1000KV (12N14P) */
    p->rs_ohm             = 0.105f;    /* Bench 2026-12-07 post-mod warm nominal (cold IDENT 92.7 mOhm) */
    p->ls_h               = 25.0e-6f;  /* Typical A2212 1000KV phase inductance (25 uH) */
    p->flux_wb            = 0.000895f; /* Bench 2026-12-07 linear BEMF fit 2000-8500 RPM (895.1 uWb) */
    p->curr_bw_hz         = 250.0f;    /* ~1570 rad/s (conservative phase margin @ 16 kHz / 1.2 us DT) */
    p->obs_bw_rads        = 2000.0f;   /* Ortega radial convergence rate */
    p->pll_bw_rads        = 600.0f;    /* High-eRPM 7-PP PLL bandwidth (~95 Hz; zero cycle-slip) */

    p->iq_max_a           = 6.0f;      /* Conservative default for unregulated 12V adapter */
    p->align_curr_a       = 1.5f;      /* Soft-ramped 1.5 A d-axis align */
    p->align_ms           = 250u;
    p->if_ramp_iq_a       = 1.8f;      /* Smooth I-f startup torque without current shock */
    p->handover_erpm      = 6000.0f;   /* ~857 RPM @ 7 PP -> ~560 mV clean BEMF */
    p->if_accel_erpm_s    = 8000.0f;   /* ~0.75 s smooth I-f ramp */

    p->deadtime_frac      = 0.0f;      /* Disabled on PWM output: prevents positive-feedback limit cycle */
    p->obs_dt_frac        = 0.0215f;   /* Bench 2026-12-07 1200 ns @ 16 kHz IDENT intercept (0.0213) */
    p->duty_min           = 0.05f;     /* > 1.2 us / 62.5 us (1.92%) with clean ADC sampling margin */
    p->duty_max           = 0.95f;
    p->mod_max            = 0.90f;

    p->spd_kp_a_per_rpm   = 0.0020f;   /* Bench-verified optimal balanced Speed PI (MAE=1.8 RPM) */
    p->spd_ki_a_per_rpms  = 0.0120f;

    /* Huong 2 advanced sensorless defaults (v3.3.0) */
    p->rpm_slew_rate      = 6000.0f;   /* Smooth 6000 RPM/s trajectory ramp (0 disables) */
    p->fw_max_id_a        = 0.0f;      /* Opt-in Field Weakening via FOC_ADV (up to 4.0 A) */
    p->vbus_regen_start_v = 12.8f;     /* Start tapering regen braking above 12.8 V (12V adapter safe) */
    p->vbus_regen_max_v   = 13.6f;     /* Zero regen braking above 13.6 V */
    p->flying_start_en    = true;      /* Passive 35 ms BEMF catch before ALIGN */
    p->delay_comp_en      = true;      /* 1.0 * omega_e * Ts digital-delay InvPark lead (TIM1 RCR=0) */
    p->dob_bw_hz          = 15.0f;     /* Gentle 15 Hz Load-Torque DOB (0 disables; fast load rejection) */
    p->rotor_j_kgm2       = 4.5e-6f;   /* A2212 rotor inertia (kg*m^2) */

    p->enc_zero_rad       = 0.0f;
    p->enc_dir            = 1;
    p->enc_calibrated     = false;
}

int esc_foc_params_validate(const esc_foc_params_t *p)
{
    if (p == NULL) {
        return -1;
    }
    if (p->pole_pairs < 1u || p->pole_pairs > 24u) {
        return -1;
    }
    if (!isfinite(p->rs_ohm) || p->rs_ohm < 0.01f || p->rs_ohm > 20.0f) {
        return -1;
    }
    if (!isfinite(p->ls_h) || p->ls_h < 1.0e-6f || p->ls_h > 0.05f) {
        return -1;
    }
    if (!isfinite(p->flux_wb) || p->flux_wb < 5.0e-5f || p->flux_wb > 0.2f) {
        return -1;
    }
    if (!isfinite(p->curr_bw_hz) || p->curr_bw_hz < 50.0f || p->curr_bw_hz > 2000.0f) {
        return -1;
    }
    if (!isfinite(p->obs_bw_rads) || p->obs_bw_rads < 100.0f || p->obs_bw_rads > 10000.0f) {
        return -1;
    }
    if (!isfinite(p->iq_max_a) || p->iq_max_a < 0.5f || p->iq_max_a > 15.0f) {
        return -1;
    }
    if (!isfinite(p->obs_dt_frac) || p->obs_dt_frac < 0.0f || p->obs_dt_frac > 0.10f) {
        return -1;
    }
    if (!isfinite(p->spd_kp_a_per_rpm) || !isfinite(p->spd_ki_a_per_rpms) ||
        p->spd_kp_a_per_rpm < 0.0f || p->spd_kp_a_per_rpm > 0.5f ||
        p->spd_ki_a_per_rpms < 0.0f || p->spd_ki_a_per_rpms > 5.0f) {
        return -1;
    }
    if (!isfinite(p->rpm_slew_rate) || p->rpm_slew_rate < 0.0f || p->rpm_slew_rate > 50000.0f) {
        return -1;
    }
    if (!isfinite(p->fw_max_id_a) || p->fw_max_id_a < 0.0f ||
        p->fw_max_id_a > 6.0f || p->fw_max_id_a > 0.85f * p->iq_max_a) {
        return -1;
    }
    if (!isfinite(p->vbus_regen_start_v) || !isfinite(p->vbus_regen_max_v) ||
        p->vbus_regen_start_v < 10.0f || p->vbus_regen_max_v <= p->vbus_regen_start_v + 0.1f ||
        p->vbus_regen_max_v > 18.0f) {
        return -1;
    }
    if (!isfinite(p->dob_bw_hz) || p->dob_bw_hz < 0.0f || p->dob_bw_hz > 100.0f) {
        return -1;
    }
    if (!isfinite(p->rotor_j_kgm2) || p->rotor_j_kgm2 < 1.0e-7f || p->rotor_j_kgm2 > 0.05f) {
        return -1;
    }
    if (!isfinite(p->mod_max) || p->mod_max < 0.70f || p->mod_max > 1.05f) {
        return -1;
    }
    return 0;
}

void esc_foc_apply_params(esc_foc_t *foc, const esc_foc_params_t *p)
{
    if (foc == NULL || p == NULL || esc_foc_params_validate(p) != 0) {
        return;
    }
    bool need_reinit = (foc->par.rs_ohm != p->rs_ohm ||
                        foc->par.ls_h != p->ls_h ||
                        foc->par.flux_wb != p->flux_wb ||
                        foc->par.curr_bw_hz != p->curr_bw_hz ||
                        foc->par.obs_bw_rads != p->obs_bw_rads ||
                        foc->par.pll_bw_rads != p->pll_bw_rads ||
                        foc->par.pole_pairs != p->pole_pairs);
    foc->par = *p;
    if (need_reinit) {
        recompute_derived_gains(foc, foc->state == ESC_FOC_IDLE);
    }
}

void esc_foc_init(esc_foc_t *foc)
{
    if (foc == NULL) {
        return;
    }
    memset(foc, 0, sizeof(*foc));
    esc_foc_params_default_a2212(&foc->par);
    foc->sensor_mode = ESC_FOC_SENSOR_OBSERVER;
    foc->dir_sign    = 1;
    foc->last_vbus_v = 12.0f;
    recompute_derived_gains(foc, true);
    esc_foc_stop(foc);
}

void esc_foc_stop(esc_foc_t *foc)
{
    if (foc == NULL) {
        return;
    }
    foc->state           = ESC_FOC_IDLE;
    foc->post_ramp_state = ESC_FOC_IDLE;
    foc->open_vq_v       = 0.0f;
    foc->open_erpm       = 0.0f;
    foc->target_iq_a     = 0.0f;
    foc->target_rpm      = 0.0f;
    foc->rpm_cmd_ramped  = 0.0f;
    foc->id_fw_a         = 0.0f;
    foc->i_d_ref         = 0.0f;
    foc->i_q_ref         = 0.0f;
    foc->v_d             = 0.0f;
    foc->v_q             = 0.0f;
    foc->v_alpha_applied = 0.0f;
    foc->v_beta_applied  = 0.0f;
    foc->duty_u          = 0.5f;
    foc->duty_v          = 0.5f;
    foc->duty_w          = 0.5f;
    foc->id_integrator   = 0.0f;
    foc->iq_integrator   = 0.0f;
    foc->spd_integrator  = 0.0f;
    foc->dob_state_a     = 0.0f;
    foc->dob_iq_est_a    = 0.0f;
    foc->dob_init        = false;
    foc->state_time_s    = 0.0f;
    foc->if_erpm         = 0.0f;
    foc->obs_unlock_ms   = 0u;
    foc->obs.locked      = false;
    foc->smo.locked      = false;
    foc->rpm_est         = 0.0f;
    foc->omega_e_rads    = 0.0f;
}

static void reset_controllers_for_start(esc_foc_t *foc)
{
    foc->id_integrator     = 0.0f;
    foc->iq_integrator     = 0.0f;
    foc->spd_integrator    = 0.0f;
    foc->dob_state_a       = 0.0f;
    foc->dob_iq_est_a      = 0.0f;
    foc->dob_init          = false;
    foc->rpm_cmd_ramped    = 0.0f;
    foc->id_fw_a           = 0.0f;
    foc->v_alpha_applied   = 0.0f;
    foc->v_beta_applied    = 0.0f;
    foc->state_time_s      = 0.0f;
    foc->if_erpm           = 0.0f;
    foc->obs_unlock_ms     = 0u;
    foc->stall_fault       = false;
    foc->fly_angle_init    = false;
    foc->fly_bemf_mag      = 0.0f;
    foc->fly_bemf_prev_rad = 0.0f;
    foc->fly_omega_lpf     = 0.0f;
    foc->fly_valid_ticks   = 0u;
    foc->flying_caught     = false;
    esc_foc_obs_reset(&foc->obs, 0.0f, 0.0f, 0.0f, 0.0f);
    esc_foc_smo_reset(&foc->smo, 0.0f, 0.0f, 0.0f, 0.0f);
    esc_foc_pll_reset(&foc->fly_pll, 0.0f, 0.0f);
}

int esc_foc_start_open_vq(esc_foc_t *foc, float vq_v, float erpm, uint8_t dir)
{
    if (foc == NULL || !isfinite(vq_v) || !isfinite(erpm)) {
        return -1;
    }
    if (vq_v <= 0.0f) {
        esc_foc_stop(foc);
        return 0;
    }
    if (vq_v > 4.0f || erpm < 60.0f || erpm > 30000.0f) {
        return -1;
    }
    int8_t dsign = (dir == 0u) ? 1 : -1;
    if (foc->state == ESC_FOC_IDLE) {
        reset_controllers_for_start(foc);
        foc->theta_e_rad = 0.0f;
    } else if (foc->state != ESC_FOC_OPEN_VQ || dsign != foc->dir_sign) {
        return -1;
    }
    foc->sensor_mode = ESC_FOC_SENSOR_OPENLOOP;
    foc->dir_sign    = dsign;
    foc->open_vq_v   = vq_v;
    foc->open_erpm   = erpm;
    foc->state       = ESC_FOC_OPEN_VQ;
    return 0;
}

int esc_foc_start_iq(esc_foc_t *foc, float iq_a, esc_foc_sensor_t sensor)
{
    if (foc == NULL || !isfinite(iq_a)) {
        return -1;
    }
    if (fabsf(iq_a) < 0.01f) {
        esc_foc_stop(foc);
        return 0;
    }
    if (fabsf(iq_a) > foc->par.iq_max_a) {
        return -1;
    }
    if (!is_sensorless_mode(sensor) && sensor != ESC_FOC_SENSOR_MT6701) {
        return -1;
    }

    int8_t dsign = (iq_a >= 0.0f) ? 1 : -1;
    if (foc->state == ESC_FOC_IDLE) {
        reset_controllers_for_start(foc);
        foc->sensor_mode     = sensor;
        foc->dir_sign        = dsign;
        foc->target_iq_a     = iq_a;
        foc->post_ramp_state = ESC_FOC_CLOSED_IQ;
        if (sensor == ESC_FOC_SENSOR_MT6701) {
            foc->state = ESC_FOC_CLOSED_IQ;
        } else {
            foc->state = foc->par.flying_start_en ? ESC_FOC_FLYING_START : ESC_FOC_ALIGN;
        }
        return 0;
    }

    if (foc->state == ESC_FOC_OPEN_VQ || foc->state == ESC_FOC_IDENT_RS ||
        foc->state == ESC_FOC_IDENT_FLUX || foc->state == ESC_FOC_ALIGN_ENC) {
        return -1;
    }
    if (foc->sensor_mode != sensor) {
        return -1;
    }
    if (is_sensorless_mode(sensor) && dsign != foc->dir_sign) {
        return -1;
    }
    foc->dir_sign        = dsign;
    foc->target_iq_a     = iq_a;
    foc->post_ramp_state = ESC_FOC_CLOSED_IQ;
    if (foc->state == ESC_FOC_CLOSED_RPM) {
        foc->state = ESC_FOC_CLOSED_IQ;
    }
    return 0;
}

int esc_foc_start_rpm(esc_foc_t *foc, float target_rpm, uint8_t dir, esc_foc_sensor_t sensor)
{
    if (foc == NULL || !isfinite(target_rpm)) {
        return -1;
    }
    if (target_rpm <= 0.0f) {
        esc_foc_stop(foc);
        return 0;
    }
    if (target_rpm < 300.0f || target_rpm > 14000.0f) {
        return -1;
    }
    if (!is_sensorless_mode(sensor) && sensor != ESC_FOC_SENSOR_MT6701) {
        return -1;
    }

    int8_t dsign      = (dir == 0u) ? 1 : -1;
    float  signed_rpm = (float)dsign * target_rpm;

    if (foc->state == ESC_FOC_IDLE) {
        reset_controllers_for_start(foc);
        foc->sensor_mode     = sensor;
        foc->dir_sign        = dsign;
        foc->target_rpm      = signed_rpm;
        foc->post_ramp_state = ESC_FOC_CLOSED_RPM;
        if (sensor == ESC_FOC_SENSOR_MT6701) {
            foc->rpm_cmd_ramped = 0.0f; /* Soft-start via slew-rate limiter */
            foc->state          = ESC_FOC_CLOSED_RPM;
        } else {
            foc->state = foc->par.flying_start_en ? ESC_FOC_FLYING_START : ESC_FOC_ALIGN;
        }
        return 0;
    }

    if (foc->state == ESC_FOC_OPEN_VQ || foc->state == ESC_FOC_IDENT_RS ||
        foc->state == ESC_FOC_IDENT_FLUX || foc->state == ESC_FOC_ALIGN_ENC) {
        return -1;
    }
    if (foc->sensor_mode != sensor) {
        return -1;
    }
    if (is_sensorless_mode(sensor) && dsign != foc->dir_sign) {
        return -1;
    }
    if (foc->state == ESC_FOC_CLOSED_IQ) {
        foc->spd_integrator = foc->target_iq_a;
        foc->rpm_cmd_ramped = foc->rpm_est;
        foc->state          = ESC_FOC_CLOSED_RPM;
    }
    foc->dir_sign        = dsign;
    foc->target_rpm      = signed_rpm;
    foc->post_ramp_state = ESC_FOC_CLOSED_RPM;
    return 0;
}

int esc_foc_start_ident_rs(esc_foc_t *foc)
{
    if (foc == NULL || foc->state != ESC_FOC_IDLE) {
        return -1;
    }
    reset_controllers_for_start(foc);
    foc->sensor_mode    = ESC_FOC_SENSOR_OPENLOOP;
    foc->theta_e_rad    = 0.0f;
    foc->ident_v1_sum   = 0.0f;
    foc->ident_i1_sum   = 0.0f;
    foc->ident_cnt1     = 0u;
    foc->ident_v_sum    = 0.0f;
    foc->ident_i_sum    = 0.0f;
    foc->ident_cnt      = 0u;
    foc->ident_ls_v_dc  = 0.0f;
    foc->ident_ls_vre   = 0.0f;
    foc->ident_ls_vim   = 0.0f;
    foc->ident_ls_ire   = 0.0f;
    foc->ident_ls_iim   = 0.0f;
    foc->ident_ls_ticks = 0u;
    foc->ident_done     = false;
    foc->ident_ls_done  = false;
    foc->state          = ESC_FOC_IDENT_RS;
    return 0;
}

int esc_foc_start_ident_flux(esc_foc_t *foc)
{
    if (foc == NULL || foc->state != ESC_FOC_IDLE) {
        return -1;
    }
    reset_controllers_for_start(foc);
    foc->sensor_mode     = ESC_FOC_SENSOR_OPENLOOP;
    foc->dir_sign        = 1;
    foc->theta_e_rad     = 0.0f;
    foc->ident_ed_sum    = 0.0f;
    foc->ident_eq_sum    = 0.0f;
    foc->ident_ls_vre    = 0.0f;
    foc->ident_ls_vim    = 0.0f;
    foc->ident_flux_cnt  = 0u;
    foc->ident_flux_done = false;
    foc->state           = ESC_FOC_IDENT_FLUX;
    return 0;
}

int esc_foc_start_align_enc(esc_foc_t *foc)
{
    if (foc == NULL || foc->state != ESC_FOC_IDLE) {
        return -1;
    }
    reset_controllers_for_start(foc);
    foc->sensor_mode      = ESC_FOC_SENSOR_MT6701;
    foc->theta_e_rad      = 0.0f;
    foc->align_mech_0_rad = 0.0f;
    foc->align_done       = false;
    foc->state            = ESC_FOC_ALIGN_ENC;
    return 0;
}

static void run_current_pi_dq(esc_foc_t *foc, float id_ref, float iq_ref,
                              float v_bus, float omega_e, float dt_s, bool use_decouple)
{
    foc->i_d_ref = id_ref;
    foc->i_q_ref = iq_ref;

    float err_d = id_ref - foc->i_d;
    float err_q = iq_ref - foc->i_q;

    float ff_d = use_decouple ? (-omega_e * foc->par.ls_h * foc->i_q) : 0.0f;
    float ff_q = use_decouple ? (omega_e * (foc->par.ls_h * foc->i_d + foc->par.flux_wb)) : 0.0f;

    float vd_raw = foc->kp_dq * err_d + foc->id_integrator + ff_d;
    float vq_raw = foc->kp_dq * err_q + foc->iq_integrator + ff_q;

    float v_max = foc->par.mod_max * v_bus * ESC_FOC_INV_SQRT3;
    float vd    = vd_raw;
    float vq    = vq_raw;
    bool  sat   = esc_foc_limit_voltage(&vd, &vq, v_max);

    if (!sat || (vd_raw * err_d < 0.0f)) {
        foc->id_integrator = esc_foc_clampf(
            foc->id_integrator + foc->ki_dq * err_d * dt_s, -v_max, v_max);
    }
    if (!sat || (vq_raw * err_q < 0.0f)) {
        foc->iq_integrator = esc_foc_clampf(
            foc->iq_integrator + foc->ki_dq * err_q * dt_s, -v_max, v_max);
    }

    foc->v_d = vd;
    foc->v_q = vq;
}

static void finalize_rs_and_dt(esc_foc_t *foc, float v_bus)
{
    if (foc->ident_cnt1 <= 100u || foc->ident_cnt <= 100u) {
        return;
    }
    float v1 = foc->ident_v1_sum / (float)foc->ident_cnt1;
    float i1 = foc->ident_i1_sum / (float)foc->ident_cnt1;
    float v2 = foc->ident_v_sum / (float)foc->ident_cnt;
    float i2 = foc->ident_i_sum / (float)foc->ident_cnt;
    float di = i2 - i1;
    if (di <= 0.3f) {
        return;
    }
    float rs_meas = (v2 - v1) / di;
    if (rs_meas < 0.02f || rs_meas > 10.0f) {
        return;
    }
    foc->par.rs_ohm = rs_meas;
    float v_dt_alpha = v1 - rs_meas * i1;
    if (v_bus > 4.0f && isfinite(v_dt_alpha)) {
        float uncomp_meas    = v_dt_alpha / ((4.0f / 3.0f) * v_bus);
        float total_dt       = uncomp_meas + foc->par.deadtime_frac;
        foc->par.obs_dt_frac = esc_foc_clampf(total_dt, 0.0f, 0.08f);
    }
    /* Compute exact open-loop DC bias for Phase 3 2 kHz Ls DFT at <= 0.9*iq_max_a */
    float ls_bias      = fminf(FOC_IDENT_LS_BIAS_A, 0.90f * foc->par.iq_max_a);
    foc->ident_ls_v_dc = esc_foc_clampf(v2 - rs_meas * (i2 - ls_bias), 0.05f, 3.0f);
    recompute_derived_gains(foc, true);
    foc->ident_done = true;
}

/* Returns true to continue energized SVPWM, false when identification finishes & stops. */
static bool step_ident_rs_and_ls(esc_foc_t *foc, float v_bus, float dt_s,
                                 float *sin_t, float *cos_t)
{
    foc->theta_e_rad  = 0.0f;
    foc->omega_e_rads = 0.0f;
    foc->rpm_est      = 0.0f;
    esc_foc_sincos(0.0f, sin_t, cos_t);
    esc_foc_park(foc->i_alpha, foc->i_beta, *sin_t, *cos_t, &foc->i_d, &foc->i_q);

    float i2_lim = fminf(FOC_IDENT_CURR2_A, 0.90f * foc->par.iq_max_a);
    float i1_lim = fminf(FOC_IDENT_CURR1_A, 0.45f * i2_lim);

    if (foc->state_time_s < FOC_IDENT_P1_END_S) {
        float r1     = esc_foc_clampf(foc->state_time_s / 0.06f, 0.0f, 1.0f);
        float id_cmd = i1_lim * r1;
        if (foc->state_time_s >= FOC_IDENT_P1_SETTLE_S) {
            foc->ident_v1_sum += foc->v_d;
            foc->ident_i1_sum += foc->i_d;
            foc->ident_cnt1++;
        }
        run_current_pi_dq(foc, id_cmd, 0.0f, v_bus, 0.0f, dt_s, false);
        return true;
    }

    if (foc->state_time_s < FOC_IDENT_P2_END_S) {
        float r2     = esc_foc_clampf((foc->state_time_s - FOC_IDENT_P1_END_S) / 0.06f, 0.0f, 1.0f);
        float id_cmd = i1_lim + (i2_lim - i1_lim) * r2;
        if (foc->state_time_s >= FOC_IDENT_P2_SETTLE_S) {
            foc->ident_v_sum += foc->v_d;
            foc->ident_i_sum += foc->i_d;
            foc->ident_cnt++;
        }
        run_current_pi_dq(foc, id_cmd, 0.0f, v_bus, 0.0f, dt_s, false);
        return true;
    }

    /* Transition into Phase 3 (2 kHz single-bin DFT Ls ID) once Phase 2 completes */
    if (!foc->ident_done) {
        finalize_rs_and_dt(foc, v_bus);
        if (!foc->ident_done) {
            esc_foc_stop(foc);
            return false;
        }
    }

    uint32_t m   = foc->ident_ls_ticks & 7u; /* 8 ticks/period = 2.000 kHz @ 16 kHz */
    float    inj = (m < 4u) ? FOC_IDENT_LS_VHF_V : -FOC_IDENT_LS_VHF_V;
    float    vd_cmd = foc->ident_ls_v_dc + inj;

    if (foc->state_time_s >= FOC_IDENT_LS_SETTLE_S) {
        float ang = (ESC_FOC_TWO_PI / 8.0f) * ((float)m + 0.5f);
        float s = 0.0f, c = 1.0f;
        esc_foc_sincos(ang, &s, &c);
        foc->ident_ls_vre += vd_cmd * c;
        foc->ident_ls_vim += vd_cmd * s;
        foc->ident_ls_ire += foc->i_d * c;
        foc->ident_ls_iim += foc->i_d * s;
    }
    foc->ident_ls_ticks++;
    foc->v_d = vd_cmd;
    foc->v_q = 0.0f;

    if (foc->state_time_s >= FOC_IDENT_LS_END_S) {
        float v_amp = hypotf(foc->ident_ls_vre, foc->ident_ls_vim);
        float i_amp = hypotf(foc->ident_ls_ire, foc->ident_ls_iim);
        if (i_amp > 5.0f) {
            float z_mag     = v_amp / i_amp;
            float omega_inj = ESC_FOC_TWO_PI / (8.0f * dt_s);
            float xl2       = z_mag * z_mag - foc->par.rs_ohm * foc->par.rs_ohm;
            if (xl2 > 0.0f) {
                float ls_meas = sqrtf(xl2) / omega_inj;
                if (ls_meas >= 3.0e-6f && ls_meas <= 0.02f) {
                    foc->par.ls_h = ls_meas;
                    recompute_derived_gains(foc, true);
                    foc->ident_ls_done = true;
                }
            }
        }
        esc_foc_stop(foc);
        return false;
    }
    return true;
}

/* Dynamic I-f spin permanent-magnet flux linkage (psi_f) identification, independent of prior psi_f. */
static bool step_ident_flux(esc_foc_t *foc, float v_bus, float dt_s,
                            float *sin_t, float *cos_t)
{
    if (foc->state_time_s < FOC_FLUX_ALIGN_S) {
        foc->theta_e_rad  = 0.0f;
        foc->omega_e_rads = 0.0f;
        foc->rpm_est      = 0.0f;
        esc_foc_sincos(0.0f, sin_t, cos_t);
        esc_foc_park(foc->i_alpha, foc->i_beta, *sin_t, *cos_t, &foc->i_d, &foc->i_q);
        float ramp = esc_foc_clampf(foc->state_time_s / 0.08f, 0.0f, 1.0f);
        run_current_pi_dq(foc, foc->par.align_curr_a * ramp, 0.0f, v_bus, 0.0f, dt_s, false);
        return true;
    }

    float t_spin = foc->state_time_s - FOC_FLUX_ALIGN_S;
    float frac   = esc_foc_clampf(t_spin / (FOC_FLUX_RAMP_END_S - FOC_FLUX_ALIGN_S), 0.0f, 1.0f);
    float erpm   = FOC_FLUX_TARGET_ERPM * frac;
    float we     = erpm * (ESC_FOC_TWO_PI / 60.0f);

    foc->omega_e_rads = we;
    foc->theta_e_rad  = esc_foc_wrap_2pi(foc->theta_e_rad + we * dt_s);
    foc->rpm_est      = (we * 60.0f) / (ESC_FOC_TWO_PI * (float)foc->par.pole_pairs);
    esc_foc_sincos(foc->theta_e_rad, sin_t, cos_t);
    esc_foc_park(foc->i_alpha, foc->i_beta, *sin_t, *cos_t, &foc->i_d, &foc->i_q);

    /* Low-pass filter (ed, eq) at ~50 Hz before taking magnitude: kills 6th-harmonic dead-time
     * hexagon ripple & ADC noise while staying invariant to slow open-loop rotor angle swing! */
    if (foc->state_time_s >= FOC_FLUX_RAMP_END_S && we > 500.0f) {
        float sp = 0.0f, cp = 1.0f;
        esc_foc_sincos(esc_foc_wrap_2pi(foc->theta_e_rad - we * dt_s), &sp, &cp);
        float vd_obs = 0.0f, vq_obs = 0.0f;
        esc_foc_park(foc->v_alpha_applied, foc->v_beta_applied, sp, cp, &vd_obs, &vq_obs);
        float ed = vd_obs - foc->par.rs_ohm * foc->i_d + we * foc->par.ls_h * foc->i_q;
        float eq = vq_obs - foc->par.rs_ohm * foc->i_q - we * foc->par.ls_h * foc->i_d;
        /* Reuse ident_ls_vre / ident_ls_vim as 50 Hz LPF states for (ed, eq) during IDENT_FLUX */
        if (foc->ident_flux_cnt == 0u && foc->state_time_s < FOC_FLUX_RAMP_END_S + 0.002f) {
            foc->ident_ls_vre = ed;
            foc->ident_ls_vim = eq;
        } else {
            foc->ident_ls_vre += 0.02f * (ed - foc->ident_ls_vre);
            foc->ident_ls_vim += 0.02f * (eq - foc->ident_ls_vim);
        }
        if (foc->state_time_s >= FOC_FLUX_SETTLE_S) {
            foc->ident_ed_sum += hypotf(foc->ident_ls_vre, foc->ident_ls_vim);
            foc->ident_flux_cnt++;
        }
    }

    float iq_raw = (foc->state_time_s < FOC_FLUX_RAMP_END_S) ? 1.8f : 1.5f;
    float iq_cmd = fminf(iq_raw, 0.90f * foc->par.iq_max_a);
    run_current_pi_dq(foc, 0.0f, iq_cmd, v_bus, we, dt_s, false);

    if (foc->state_time_s >= FOC_FLUX_END_S) {
        if (foc->ident_flux_cnt > 200u) {
            float e_mag     = foc->ident_ed_sum / (float)foc->ident_flux_cnt;
            float we_target = FOC_FLUX_TARGET_ERPM * (ESC_FOC_TWO_PI / 60.0f);
            float flux_meas = e_mag / we_target;
            /* Reject stalled rotor (residual Rs/DT noise < 0.35 V BEMF at 10500 eRPM) */
            if (e_mag >= 0.35f && flux_meas >= 1.0e-4f && flux_meas <= 0.1f) {
                foc->par.flux_wb = flux_meas;
                recompute_derived_gains(foc, true);
                foc->ident_flux_done = true;
            } else {
                foc->stall_fault = true;
            }
        } else {
            foc->stall_fault = true;
        }
        esc_foc_stop(foc);
        return false;
    }
    return true;
}

/* Passive 35 ms phase-voltage BEMF listen: catches already-spinning rotor directly into CLOSED loop. */
static void step_flying_start(esc_foc_t *foc, float vu, float vv, float vw, float dt_s)
{
    float ea = 0.0f, eb = 0.0f;
    esc_foc_clarke(vu, vv, vw, &ea, &eb);
    float e_mag = hypotf(ea, eb);
    foc->fly_bemf_mag += 0.1f * (e_mag - foc->fly_bemf_mag);

    if (e_mag > 0.20f) {
        float th_bemf = esc_foc_wrap_2pi(atan2f(eb, ea));
        if (!foc->fly_angle_init) {
            esc_foc_pll_reset(&foc->fly_pll, th_bemf, 0.0f);
            foc->fly_bemf_prev_rad = th_bemf;
            foc->fly_omega_lpf     = 0.0f;
            foc->fly_angle_init    = true;
        } else {
            float dth    = esc_foc_wrap_pi(th_bemf - foc->fly_bemf_prev_rad);
            float w_inst = esc_foc_clampf(dth / dt_s, -15000.0f, 15000.0f);
            foc->fly_omega_lpf += 0.08f * (w_inst - foc->fly_omega_lpf);
            foc->fly_bemf_prev_rad = th_bemf;
            /* Assist high-speed (>6000 RPM) PLL pull-in within 35 ms listen window */
            if (fabsf(foc->fly_omega_lpf - foc->fly_pll.omega_e_rads) > 600.0f) {
                foc->fly_pll.omega_e_rads += 0.10f * (foc->fly_omega_lpf - foc->fly_pll.omega_e_rads);
            }
            esc_foc_pll_update(&foc->fly_pll, th_bemf, dt_s);
            foc->fly_valid_ticks++;
        }
    }

    if (foc->state_time_s < FOC_FLY_LISTEN_S) {
        return;
    }

    float w_fly     = foc->fly_pll.omega_e_rads;
    bool  same_dir  = (w_fly * (float)foc->dir_sign) > 0.0f;
    float e_exp     = fabsf(w_fly) * foc->par.flux_wb;
    bool  pll_agree = fabsf(w_fly - foc->fly_omega_lpf) <= (0.25f * fabsf(w_fly) + 150.0f);

    if (foc->fly_valid_ticks >= FOC_FLY_MIN_VALID_TICKS &&
        same_dir &&
        pll_agree &&
        fabsf(w_fly) >= FOC_FLY_MIN_OMEGA &&
        foc->fly_bemf_mag >= 0.40f * e_exp &&
        foc->fly_bemf_mag <= 1.65f * e_exp) {
        float shift = (w_fly >= 0.0f) ? -ESC_FOC_HALF_PI : ESC_FOC_HALF_PI;
        /* Compensate 16.2 us PCB RC divider filter lag (C17/C22/C23=10nF, Req=1.62k) */
        float theta_flux = esc_foc_wrap_2pi(foc->fly_pll.theta_rad + w_fly * 16.2e-6f + shift);

        esc_foc_obs_reset(&foc->obs, theta_flux, w_fly, 0.0f, 0.0f);
        esc_foc_smo_reset(&foc->smo, theta_flux, w_fly, 0.0f, 0.0f);
        foc->obs.locked     = true;
        foc->obs.lock_ticks = 160u;
        foc->smo.locked     = true;
        foc->smo.lock_ticks = 160u;

        foc->theta_e_rad    = theta_flux;
        foc->omega_e_rads   = w_fly;
        foc->rpm_est        = (w_fly * 60.0f) / (ESC_FOC_TWO_PI * (float)foc->par.pole_pairs);
        foc->rpm_cmd_ramped = foc->rpm_est;
        /* Pre-seed v_alpha_applied/v_beta_applied to matching BEMF so tick 0 has zero observer bump */
        float sf = 0.0f, cf = 1.0f;
        esc_foc_sincos(theta_flux, &sf, &cf);
        foc->v_alpha_applied = -w_fly * foc->par.flux_wb * sf;
        foc->v_beta_applied  =  w_fly * foc->par.flux_wb * cf;
        foc->id_integrator  = 0.0f;
        foc->iq_integrator  = 0.0f;
        foc->spd_integrator = 0.0f;
        foc->dob_state_a    = 0.0f;
        foc->dob_iq_est_a   = 0.0f;
        foc->dob_init       = false;
        foc->flying_caught  = true;
        foc->state          = foc->post_ramp_state;
        foc->state_time_s   = 0.0f;
        foc->obs_unlock_ms  = 0u;
    } else {
        foc->state        = ESC_FOC_ALIGN;
        foc->state_time_s = 0.0f;
    }
}

static void apply_bumpless_handover(esc_foc_t *foc, float sin_if, float cos_if,
                                    float v_bus, float iq_ramp)
{
    float va_ho = 0.0f, vb_ho = 0.0f;
    esc_foc_inv_park(foc->v_d, foc->v_q, sin_if, cos_if, &va_ho, &vb_ho);
    float s_obs = 0.0f, c_obs = 1.0f;
    float th_obs = active_observer_theta(foc);
    float we_obs = active_observer_omega(foc);
    esc_foc_sincos(th_obs, &s_obs, &c_obs);

    float vd_new = 0.0f, vq_new = 0.0f;
    esc_foc_park(va_ho, vb_ho, s_obs, c_obs, &vd_new, &vq_new);
    float id_new = 0.0f, iq_new = 0.0f;
    esc_foc_park(foc->i_alpha, foc->i_beta, s_obs, c_obs, &id_new, &iq_new);

    float ff_d_new = -we_obs * foc->par.ls_h * iq_new;
    float ff_q_new =  we_obs * (foc->par.ls_h * id_new + foc->par.flux_wb);
    float v_max    = foc->par.mod_max * v_bus * ESC_FOC_INV_SQRT3;
    foc->id_integrator  = esc_foc_clampf(vd_new - ff_d_new, -v_max, v_max);
    foc->iq_integrator  = esc_foc_clampf(vq_new - ff_q_new, -v_max, v_max);
    foc->rpm_cmd_ramped = (we_obs * 60.0f) / (ESC_FOC_TWO_PI * (float)foc->par.pole_pairs);
    foc->spd_integrator = iq_ramp * 0.5f;
    foc->dob_state_a    = 0.0f;
    foc->dob_iq_est_a   = 0.0f;
    foc->dob_init       = false;
    foc->state          = foc->post_ramp_state;
    foc->state_time_s   = 0.0f;
    foc->obs_unlock_ms  = 0u;
}

bool esc_foc_fast_step_vph(esc_foc_t *foc, float ia, float ib, float ic, float v_bus,
                           float vu, float vv, float vw,
                           float enc_mech_rad, bool enc_valid, float dt_s,
                           float *out_du, float *out_dv, float *out_dw)
{
    if (foc == NULL || out_du == NULL || out_dv == NULL || out_dw == NULL) {
        return false;
    }
    if (foc->state == ESC_FOC_IDLE || v_bus < 4.0f || dt_s <= 0.0f) {
        *out_du = 0.5f;
        *out_dv = 0.5f;
        *out_dw = 0.5f;
        return false;
    }

    foc->last_vbus_v += 0.2f * (v_bus - foc->last_vbus_v);
    foc->state_time_s += dt_s;

    /* Passive Flying Start keeps inverter OFF while listening to motor BEMF on (vu, vv, vw) */
    if (foc->state == ESC_FOC_FLYING_START) {
        step_flying_start(foc, vu, vv, vw, dt_s);
        *out_du = 0.5f;
        *out_dv = 0.5f;
        *out_dw = 0.5f;
        return false;
    }

    /* Step 1: 3-shunt Clarke transform */
    esc_foc_clarke(ia, ib, ic, &foc->i_alpha, &foc->i_beta);

    /* Step 2: Update active Sensorless Observer(s) using PREVIOUS tick's realized terminal v_ab */
    if (foc->sensor_mode == ESC_FOC_SENSOR_HYBRID) {
        esc_foc_obs_update(&foc->obs, foc->v_alpha_applied, foc->v_beta_applied,
                           foc->i_alpha, foc->i_beta, dt_s);
        esc_foc_smo_update(&foc->smo, foc->v_alpha_applied, foc->v_beta_applied,
                           foc->i_alpha, foc->i_beta, dt_s);
    } else if (foc->sensor_mode == ESC_FOC_SENSOR_SMO) {
        esc_foc_smo_update(&foc->smo, foc->v_alpha_applied, foc->v_beta_applied,
                           foc->i_alpha, foc->i_beta, dt_s);
    } else {
        esc_foc_obs_update(&foc->obs, foc->v_alpha_applied, foc->v_beta_applied,
                           foc->i_alpha, foc->i_beta, dt_s);
    }

    /* Step 3: Update MT6701 encoder electrical PLL if valid */
    if (enc_valid) {
        float mech_delta = esc_foc_wrap_pi(enc_mech_rad - foc->par.enc_zero_rad);
        float enc_elec   = esc_foc_wrap_2pi(
            (float)foc->par.enc_dir * (float)foc->par.pole_pairs * mech_delta);
        esc_foc_pll_update(&foc->enc_pll, enc_elec, dt_s);
    }

    /* Step 4: State-specific inner control */
    float sin_t = 0.0f;
    float cos_t = 1.0f;

    if (foc->state == ESC_FOC_OPEN_VQ) {
        float v_ramp      = esc_foc_clampf(foc->state_time_s / 0.08f, 0.0f, 1.0f);
        float f_start     = (foc->open_erpm < 300.0f) ? foc->open_erpm : 300.0f;
        float f_ramp      = esc_foc_clampf(foc->state_time_s / 0.40f, 0.0f, 1.0f);
        float eff_erpm    = f_start + (foc->open_erpm - f_start) * f_ramp;
        float we          = (float)foc->dir_sign * eff_erpm * (ESC_FOC_TWO_PI / 60.0f);
        foc->omega_e_rads = we;
        foc->theta_e_rad  = esc_foc_wrap_2pi(foc->theta_e_rad + we * dt_s);
        foc->rpm_est      = (we * 60.0f) / (ESC_FOC_TWO_PI * (float)foc->par.pole_pairs);
        esc_foc_sincos(foc->theta_e_rad, &sin_t, &cos_t);
        esc_foc_park(foc->i_alpha, foc->i_beta, sin_t, cos_t, &foc->i_d, &foc->i_q);
        foc->v_d = 0.0f;
        foc->v_q = (float)foc->dir_sign * foc->open_vq_v * v_ramp;
    } else if (foc->state == ESC_FOC_IDENT_RS) {
        if (!step_ident_rs_and_ls(foc, v_bus, dt_s, &sin_t, &cos_t)) {
            *out_du = 0.5f;
            *out_dv = 0.5f;
            *out_dw = 0.5f;
            return false;
        }
    } else if (foc->state == ESC_FOC_IDENT_FLUX) {
        if (!step_ident_flux(foc, v_bus, dt_s, &sin_t, &cos_t)) {
            *out_du = 0.5f;
            *out_dv = 0.5f;
            *out_dw = 0.5f;
            return false;
        }
    } else if (foc->state == ESC_FOC_ALIGN_ENC) {
        if (!enc_valid) {
            foc->stall_fault = true;
            esc_foc_stop(foc);
            *out_du = 0.5f;
            *out_dv = 0.5f;
            *out_dw = 0.5f;
            return false;
        }
        bool step1        = (foc->state_time_s >= FOC_ALIGN_STEP0_S);
        foc->theta_e_rad  = step1 ? ESC_FOC_HALF_PI : 0.0f;
        foc->omega_e_rads = 0.0f;
        esc_foc_sincos(foc->theta_e_rad, &sin_t, &cos_t);
        esc_foc_park(foc->i_alpha, foc->i_beta, sin_t, cos_t, &foc->i_d, &foc->i_q);
        float align_ramp = esc_foc_clampf(foc->state_time_s / 0.08f, 0.0f, 1.0f);
        run_current_pi_dq(foc, foc->par.align_curr_a * align_ramp, 0.0f, v_bus, 0.0f, dt_s, false);

        if (!step1 && foc->state_time_s >= FOC_ALIGN_STEP0_S - 0.02f) {
            foc->align_mech_0_rad = enc_mech_rad;
        } else if (foc->state_time_s >= FOC_ALIGN_STEP1_S) {
            float dmech             = esc_foc_wrap_pi(enc_mech_rad - foc->align_mech_0_rad);
            foc->par.enc_zero_rad   = esc_foc_wrap_2pi(foc->align_mech_0_rad);
            foc->par.enc_dir        = (dmech >= 0.0f) ? 1 : -1;
            foc->par.enc_calibrated = true;
            foc->align_done         = true;
            esc_foc_stop(foc);
            *out_du = 0.5f;
            *out_dv = 0.5f;
            *out_dw = 0.5f;
            return false;
        }
    } else if (foc->state == ESC_FOC_ALIGN) {
        foc->theta_e_rad  = 0.0f;
        foc->omega_e_rads = 0.0f;
        foc->rpm_est      = 0.0f;
        esc_foc_sincos(0.0f, &sin_t, &cos_t);
        esc_foc_park(foc->i_alpha, foc->i_beta, sin_t, cos_t, &foc->i_d, &foc->i_q);
        float align_ramp = esc_foc_clampf(foc->state_time_s / 0.08f, 0.0f, 1.0f);
        run_current_pi_dq(foc, foc->par.align_curr_a * align_ramp, 0.0f, v_bus, 0.0f, dt_s, false);

        if (foc->state_time_s >= (float)foc->par.align_ms * 0.001f) {
            foc->state        = ESC_FOC_IF_RAMP;
            foc->state_time_s = 0.0f;
            foc->if_erpm      = 0.0f;
            esc_foc_obs_reset(&foc->obs, 0.0f, 0.0f, foc->i_alpha, foc->i_beta);
            esc_foc_smo_reset(&foc->smo, 0.0f, 0.0f, foc->i_alpha, foc->i_beta);
        }
    } else if (foc->state == ESC_FOC_IF_RAMP) {
        foc->if_erpm += foc->par.if_accel_erpm_s * dt_s;
        if (foc->if_erpm > foc->par.handover_erpm * 1.4f) {
            foc->if_erpm = foc->par.handover_erpm * 1.4f;
        }
        float we          = (float)foc->dir_sign * foc->if_erpm * (ESC_FOC_TWO_PI / 60.0f);
        foc->omega_e_rads = we;
        foc->theta_e_rad  = esc_foc_wrap_2pi(foc->theta_e_rad + we * dt_s);
        foc->rpm_est      = (we * 60.0f) / (ESC_FOC_TWO_PI * (float)foc->par.pole_pairs);

        esc_foc_sincos(foc->theta_e_rad, &sin_t, &cos_t);
        esc_foc_park(foc->i_alpha, foc->i_beta, sin_t, cos_t, &foc->i_d, &foc->i_q);
        float iq_soft = esc_foc_clampf(foc->state_time_s / 0.08f, 0.25f, 1.0f);
        float iq_ramp = (float)foc->dir_sign * foc->par.if_ramp_iq_a * iq_soft;
        run_current_pi_dq(foc, 0.0f, iq_ramp, v_bus, we, dt_s, true);

        float obs_erpm_abs = fabsf(active_observer_omega(foc)) * (60.0f / ESC_FOC_TWO_PI);
        if (active_observer_locked(foc) && foc->if_erpm >= foc->par.handover_erpm &&
            obs_erpm_abs >= foc->par.handover_erpm * 0.65f) {
            apply_bumpless_handover(foc, sin_t, cos_t, v_bus, iq_ramp);
        } else if (foc->state_time_s >= FOC_IF_MAX_TIME_S) {
            foc->stall_fault = true;
            esc_foc_stop(foc);
            *out_du = 0.5f;
            *out_dv = 0.5f;
            *out_dw = 0.5f;
            return false;
        }
    } else {
        /* ESC_FOC_CLOSED_IQ or ESC_FOC_CLOSED_RPM */
        if (foc->sensor_mode == ESC_FOC_SENSOR_MT6701) {
            if (!enc_valid) {
                foc->stall_fault = true;
                esc_foc_stop(foc);
                *out_du = 0.5f;
                *out_dv = 0.5f;
                *out_dw = 0.5f;
                return false;
            }
            foc->theta_e_rad  = foc->enc_pll.theta_rad;
            foc->omega_e_rads = foc->enc_pll.omega_e_rads;
        } else {
            foc->theta_e_rad  = active_observer_theta(foc);
            foc->omega_e_rads = active_observer_omega(foc);
        }
        foc->rpm_est = (foc->omega_e_rads * 60.0f) / (ESC_FOC_TWO_PI * (float)foc->par.pole_pairs);

        esc_foc_sincos(foc->theta_e_rad, &sin_t, &cos_t);
        esc_foc_park(foc->i_alpha, foc->i_beta, sin_t, cos_t, &foc->i_d, &foc->i_q);

        /* Optional Field Weakening (Id < 0) when voltage nears SVPWM linear hexagon limit */
        float id_cmd = 0.0f;
        float fw_lim = fminf(foc->par.fw_max_id_a, 0.85f * foc->par.iq_max_a);
        if (fw_lim > 0.01f && foc->state == ESC_FOC_CLOSED_RPM) {
            float v_max    = foc->par.mod_max * v_bus * ESC_FOC_INV_SQRT3;
            float v_fw_ref = 0.94f * v_max;
            float v_mag    = hypotf(foc->v_d, foc->v_q);
            if (fabsf(foc->rpm_est) > 2500.0f) {
                foc->id_fw_a = esc_foc_clampf(
                    foc->id_fw_a + 35.0f * (v_fw_ref - v_mag) * dt_s,
                    -fw_lim, 0.0f);
            } else {
                foc->id_fw_a *= 0.995f;
            }
            id_cmd = foc->id_fw_a;
        } else {
            /* Smoothly ramp Id_fw back to 0 on live CLOSED_RPM -> CLOSED_IQ switch (no voltage surge) */
            foc->id_fw_a *= 0.992f;
            if (fabsf(foc->id_fw_a) < 0.01f) {
                foc->id_fw_a = 0.0f;
            }
            id_cmd = foc->id_fw_a;
        }

        /* Enforce circular total stator current ceiling sqrt(Id^2 + Iq^2) <= iq_max_a */
        float iq_lim2 = foc->par.iq_max_a * foc->par.iq_max_a - id_cmd * id_cmd;
        float iq_lim  = (iq_lim2 > 0.0f) ? sqrtf(iq_lim2) : 0.0f;
        float iq_cmd  = esc_foc_clampf(foc->target_iq_a, -iq_lim, iq_lim);

        /* 16 kHz Bus-Pumping OVP mirror: protects BOTH CLOSED_RPM and CLOSED_IQ within 62.5 us */
        if (v_bus > foc->par.vbus_regen_start_v) {
            float span  = fmaxf(0.1f, foc->par.vbus_regen_max_v - foc->par.vbus_regen_start_v);
            float scale = esc_foc_clampf((foc->par.vbus_regen_max_v - v_bus) / span, 0.0f, 1.0f);
            if (foc->omega_e_rads > 0.0f && iq_cmd < -iq_lim * scale) {
                iq_cmd = -iq_lim * scale;
            } else if (foc->omega_e_rads < 0.0f && iq_cmd > iq_lim * scale) {
                iq_cmd = iq_lim * scale;
            }
        }
        run_current_pi_dq(foc, id_cmd, iq_cmd, v_bus, foc->omega_e_rads, dt_s, true);
    }

    /* Step 5: Inverse Park with optional 1.0 * omega_e * dt_s digital-delay phase lead
     * (matches TIM1 center-aligned RCR=0: 0.5*Ts preload + 0.5*Ts ZOH = 1.0*Ts total latency) */
    float sin_inv = sin_t;
    float cos_inv = cos_t;
    if (foc->par.delay_comp_en &&
        (foc->state == ESC_FOC_CLOSED_IQ || foc->state == ESC_FOC_CLOSED_RPM ||
         foc->state == ESC_FOC_IF_RAMP)) {
        float lead_rad  = esc_foc_clampf(1.0f * foc->omega_e_rads * dt_s, -0.60f, 0.60f);
        float theta_inv = esc_foc_wrap_2pi(foc->theta_e_rad + lead_rad);
        esc_foc_sincos(theta_inv, &sin_inv, &cos_inv);
    }

    float v_alpha = 0.0f;
    float v_beta  = 0.0f;
    esc_foc_inv_park(foc->v_d, foc->v_q, sin_inv, cos_inv, &v_alpha, &v_beta);

    /* Step 6: Optional PWM dead-time feedforward (0 by default -> zero limit cycle) */
    float dt_alpha = 0.0f, dt_beta = 0.0f;
    if (foc->par.deadtime_frac > 0.0f) {
        float dt_a = esc_foc_deadtime_comp(ia, v_bus, foc->par.deadtime_frac, 0.25f);
        float dt_b = esc_foc_deadtime_comp(ib, v_bus, foc->par.deadtime_frac, 0.25f);
        float dt_c = esc_foc_deadtime_comp(ic, v_bus, foc->par.deadtime_frac, 0.25f);
        esc_foc_clarke(dt_a, dt_b, dt_c, &dt_alpha, &dt_beta);
    }

    /* Step 7: 7-segment Center-Aligned SVPWM (with minimum-phase-error Overmodulation projection) */
    esc_foc_svpwm(v_alpha + dt_alpha, v_beta + dt_beta, v_bus,
                  foc->par.duty_min, foc->par.duty_max,
                  &foc->duty_u, &foc->duty_v, &foc->duty_w);

    /* Reconstruct exact realized terminal voltage from SVPWM duties (accurate even in Overmodulation!)
     * and subtract uncompensated inverter dead-time drop for next tick's observer */
    float v_al_real = 0.0f, v_be_real = 0.0f;
    esc_foc_clarke(foc->duty_u * v_bus, foc->duty_v * v_bus, foc->duty_w * v_bus,
                   &v_al_real, &v_be_real);
    v_al_real -= dt_alpha;
    v_be_real -= dt_beta;

    float uncomp_dt = foc->par.obs_dt_frac - foc->par.deadtime_frac;
    if (uncomp_dt > 0.0f) {
        float od_a = esc_foc_deadtime_comp(ia, v_bus, uncomp_dt, 0.25f);
        float od_b = esc_foc_deadtime_comp(ib, v_bus, uncomp_dt, 0.25f);
        float od_c = esc_foc_deadtime_comp(ic, v_bus, uncomp_dt, 0.25f);
        float od_alpha = 0.0f, od_beta = 0.0f;
        esc_foc_clarke(od_a, od_b, od_c, &od_alpha, &od_beta);
        foc->v_alpha_applied = v_al_real - od_alpha;
        foc->v_beta_applied  = v_be_real - od_beta;
    } else {
        foc->v_alpha_applied = v_al_real;
        foc->v_beta_applied  = v_be_real;
    }

    *out_du = foc->duty_u;
    *out_dv = foc->duty_v;
    *out_dw = foc->duty_w;
    return true;
}

bool esc_foc_fast_step(esc_foc_t *foc, float ia, float ib, float ic, float v_bus,
                       float enc_mech_rad, bool enc_valid, float dt_s,
                       float *out_du, float *out_dv, float *out_dw)
{
    return esc_foc_fast_step_vph(foc, ia, ib, ic, v_bus, 0.0f, 0.0f, 0.0f,
                                 enc_mech_rad, enc_valid, dt_s, out_du, out_dv, out_dw);
}

void esc_foc_slow_tick(esc_foc_t *foc, float dt_s)
{
    if (foc == NULL || dt_s <= 0.0f) {
        return;
    }
    if (foc->state != ESC_FOC_CLOSED_IQ && foc->state != ESC_FOC_CLOSED_RPM) {
        foc->obs_unlock_ms = 0u;
        return;
    }

    /* Observer-loss stall watchdog in sensorless closed-loop (both Ortega and SMO) */
    if (is_sensorless_mode(foc->sensor_mode)) {
        if (!active_observer_locked(foc)) {
            uint16_t inc = (uint16_t)(dt_s * 1000.0f + 0.5f);
            foc->obs_unlock_ms = (uint16_t)(foc->obs_unlock_ms + ((inc > 0u) ? inc : 1u));
            if (foc->obs_unlock_ms >= FOC_OBS_UNLOCK_LIMIT_MS) {
                foc->stall_fault = true;
                esc_foc_stop(foc);
                return;
            }
        } else {
            foc->obs_unlock_ms = 0u;
        }
    }

    if (foc->state != ESC_FOC_CLOSED_RPM) {
        return;
    }

    /* Smooth speed trajectory slew-rate limiter (gentle decel when V_bus rises on 12V adapter) */
    if (foc->par.rpm_slew_rate > 0.0f) {
        float diff     = foc->target_rpm - foc->rpm_cmd_ramped;
        bool  is_decel = (diff * foc->rpm_cmd_ramped) < 0.0f;
        float rate     = foc->par.rpm_slew_rate;
        if (is_decel && foc->last_vbus_v > (foc->par.vbus_regen_start_v - 0.3f)) {
            rate *= 0.45f;
        }
        float step = rate * dt_s;
        if (diff > step) {
            foc->rpm_cmd_ramped += step;
        } else if (diff < -step) {
            foc->rpm_cmd_ramped -= step;
        } else {
            foc->rpm_cmd_ramped = foc->target_rpm;
        }
    } else {
        foc->rpm_cmd_ramped = foc->target_rpm;
    }

    /* Cascaded outer Speed PI + optional Luenberger/Ohnishi Load-Torque DOB -> target_iq_a */
    float err_rpm = foc->rpm_cmd_ramped - foc->rpm_est;
    float p_term  = foc->par.spd_kp_a_per_rpm * err_rpm;
    float iq_lim2 = foc->par.iq_max_a * foc->par.iq_max_a - foc->id_fw_a * foc->id_fw_a;
    float iq_max  = (iq_lim2 > 0.0f) ? sqrtf(iq_lim2) : 0.0f;

    float dob_ff = 0.0f;
    if (foc->par.dob_bw_hz > 0.5f && iq_max > 0.1f) {
        float w_dob   = ESC_FOC_TWO_PI * foc->par.dob_bw_hz;
        float kt      = 1.5f * (float)foc->par.pole_pairs * foc->par.flux_wb;
        float omega_m = foc->omega_e_rads / (float)foc->par.pole_pairs;
        float g_jm    = (foc->par.rotor_j_kgm2 * w_dob) / fmaxf(kt, 1.0e-4f);
        float u_dob   = foc->i_q + g_jm * omega_m;
        if (!foc->dob_init) {
            foc->dob_state_a  = u_dob;
            foc->dob_iq_est_a = 0.0f;
            foc->dob_init     = true;
        } else {
            float alpha = (w_dob * dt_s) / (1.0f + w_dob * dt_s);
            foc->dob_state_a += alpha * (u_dob - foc->dob_state_a);
            float iq_dist     = foc->dob_state_a - g_jm * omega_m;
            foc->dob_iq_est_a = esc_foc_clampf(iq_dist, -0.75f * iq_max, 0.75f * iq_max);
        }
        dob_ff = foc->dob_iq_est_a;
    } else {
        foc->dob_iq_est_a = 0.0f;
        foc->dob_init     = false;
    }

    float raw_out = p_term + foc->spd_integrator + dob_ff;

    /* Bus-Pumping OVP Limiter: smoothly taper regenerative braking Iq when V_bus > vbus_regen_start_v */
    float iq_pos_lim = iq_max;
    float iq_neg_lim = -iq_max;
    bool  regen_clamped = false;
    if (foc->last_vbus_v > foc->par.vbus_regen_start_v) {
        float span  = fmaxf(0.1f, foc->par.vbus_regen_max_v - foc->par.vbus_regen_start_v);
        float scale = esc_foc_clampf((foc->par.vbus_regen_max_v - foc->last_vbus_v) / span, 0.0f, 1.0f);
        if (foc->omega_e_rads > 0.0f) {
            iq_neg_lim = -iq_max * scale;
            if (raw_out < iq_neg_lim) {
                regen_clamped = true;
            }
        } else if (foc->omega_e_rads < 0.0f) {
            iq_pos_lim = iq_max * scale;
            if (raw_out > iq_pos_lim) {
                regen_clamped = true;
            }
        }
    }

    bool sat_hi = (raw_out >= iq_pos_lim) && (err_rpm > 0.0f);
    bool sat_lo = (raw_out <= iq_neg_lim) && (err_rpm < 0.0f);
    float int_hi = iq_pos_lim - dob_ff;
    float int_lo = iq_neg_lim - dob_ff;
    if (int_lo > int_hi) {
        int_lo = iq_neg_lim;
        int_hi = iq_pos_lim;
    }
    if (!sat_hi && !sat_lo && !regen_clamped) {
        foc->spd_integrator = esc_foc_clampf(
            foc->spd_integrator + foc->par.spd_ki_a_per_rpms * err_rpm * dt_s,
            int_lo, int_hi);
    } else if (regen_clamped) {
        foc->spd_integrator = esc_foc_clampf(foc->spd_integrator, int_lo, int_hi);
    }

    foc->target_iq_a = esc_foc_clampf(p_term + foc->spd_integrator + dob_ff, iq_neg_lim, iq_pos_lim);
}
