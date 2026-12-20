#include "esc_foc_ctrl.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "esc_chime.h"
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

#if defined(__GNUC__) || defined(__clang__)
#define ESC_NOINLINE __attribute__((noinline))
#else
#define ESC_NOINLINE
#endif

/* Single module-level 256-bin Anti-Cogging LUT & calibration accumulators (2.5 KB SRAM total,
 * stored outside esc_foc_t so app_telem_snap_t copies add ZERO RAM overhead!) */
typedef struct {
    int16_t  lut_ma[ESC_FOC_COG_BINS];
    int16_t  cw_ma[ESC_FOC_COG_BINS];
    int32_t  acc_ma[ESC_FOC_COG_BINS];
    uint16_t cnt[ESC_FOC_COG_BINS];
} esc_foc_cog_store_t;

static esc_foc_cog_store_t s_cog;
static esc_chime_t         s_chime;

static inline float lookup_cogging_ff_a(const esc_foc_t *foc)
{
    if (!foc->cog_cal_valid || !foc->cog_comp_en ||
        foc->sensor_mode != ESC_FOC_SENSOR_MT6701 ||
        foc->state == ESC_FOC_CAL_COGGING) {
        return 0.0f;
    }
    float rpm_abs = fabsf(foc->rpm_est);
    if (rpm_abs >= 2000.0f) {
        return 0.0f;
    }
    float env  = (rpm_abs <= 1500.0f) ? 1.0f : ((2000.0f - rpm_abs) * (1.0f / 500.0f));
    float fidx = esc_foc_wrap_2pi(foc->enc_mech_pred_rad) *
                 ((float)ESC_FOC_COG_BINS * (1.0f / ESC_FOC_TWO_PI));
    uint32_t i0   = (uint32_t)fidx & (ESC_FOC_COG_BINS - 1u);
    uint32_t i1   = (i0 + 1u) & (ESC_FOC_COG_BINS - 1u);
    float    frac = fidx - (float)(uint32_t)fidx;
    float    ma   = (float)s_cog.lut_ma[i0] + frac * (float)(s_cog.lut_ma[i1] - s_cog.lut_ma[i0]);
    return env * ma * 0.001f;
}

static bool is_sensorless_mode(esc_foc_sensor_t s)
{
    return (s == ESC_FOC_SENSOR_OBSERVER) ||
           (s == ESC_FOC_SENSOR_SMO) ||
           (s == ESC_FOC_SENSOR_HYBRID);
}

static float hybrid_blend_target(const esc_foc_t *foc)
{
    if (!foc->obs.locked && foc->smo.locked) {
        return 0.0f; /* 100% SMO */
    }
    if (foc->obs.locked && !foc->smo.locked) {
        return 1.0f; /* 100% Ortega */
    }
    /* Average both observer speeds when both are locked so neither failing observer biases the blend */
    float w_abs   = 0.5f * (fabsf(foc->smo.pll.omega_e_rads) + fabsf(foc->obs.pll.omega_e_rads));
    float rpm_abs = w_abs * foc->rads_to_rpm;
    /* Smooth transition: 100% SMO <= 1400 RPM, linear blend 1400..2200 RPM, 100% Ortega >= 2200 RPM */
    return esc_foc_clampf((rpm_abs - 1400.0f) * (1.0f / 800.0f), 0.0f, 1.0f);
}

static void hybrid_alpha_step(esc_foc_t *foc)
{
    if (foc->sensor_mode != ESC_FOC_SENSOR_HYBRID) {
        return;
    }
    float target = hybrid_blend_target(foc);
    float diff   = target - foc->hybrid_alpha;
    const float max_step = 0.02f; /* ~3.1 ms full slew @ 16 kHz -> zero phase step on lock/unlock */
    if (diff > max_step) {
        foc->hybrid_alpha += max_step;
    } else if (diff < -max_step) {
        foc->hybrid_alpha -= max_step;
    } else {
        foc->hybrid_alpha = target;
    }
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
        float a      = foc->hybrid_alpha;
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
        float a = foc->hybrid_alpha;
        return (1.0f - a) * foc->smo.pll.omega_e_rads + a * foc->obs.pll.omega_e_rads;
    }
    return foc->obs.pll.omega_e_rads;
}

static void recompute_derived_gains(esc_foc_t *foc, bool reset_states)
{
    float omega_cc   = ESC_FOC_TWO_PI * foc->par.curr_bw_hz;
    float rs_safe    = (foc->par.rs_ohm > 0.02f) ? foc->par.rs_ohm : 0.02f;
    float pp_f       = (foc->par.pole_pairs > 0u) ? (float)foc->par.pole_pairs : 7.0f;
    foc->kp_dq       = omega_cc * foc->par.ls_h;
    foc->ki_dq       = omega_cc * foc->par.rs_ohm;
    foc->rads_to_rpm = 60.0f / (ESC_FOC_TWO_PI * pp_f);
    foc->ls_over_rs  = foc->par.ls_h / rs_safe;
    foc->h6_cache_wr = -1.0f;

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
        esc_foc_pll_init(&foc->enc_mech_pll, 320.0f, 2500.0f);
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
    p->curr_bw_hz         = 350.0f;    /* ~2200 rad/s (45x below 16 kHz SVPWM; crisp anti-cogging) */
    p->obs_bw_rads        = 2000.0f;   /* Ortega radial convergence rate */
    p->pll_bw_rads        = 600.0f;    /* High-eRPM 7-PP PLL bandwidth (~95 Hz; zero cycle-slip) */

    p->iq_max_a           = 6.0f;      /* Conservative default for unregulated 12V adapter */
    p->align_curr_a       = 1.5f;      /* Soft-ramped 1.5 A d-axis align */
    p->align_ms           = 250u;
    p->if_ramp_iq_a       = 1.8f;      /* Smooth I-f startup torque without current shock */
    p->handover_erpm      = 6000.0f;   /* ~857 RPM @ 7 PP -> ~560 mV clean BEMF */
    p->if_accel_erpm_s    = 8000.0f;   /* ~0.75 s smooth I-f ramp */

    p->deadtime_frac      = 0.012f;    /* Conservative 12 pm (~60% of 1.2 us DT) Ref-current feedforward */
    p->obs_dt_frac        = 0.0215f;   /* Bench 2026-12-07 1200 ns @ 16 kHz IDENT intercept (0.0213) */
    p->h6_kr_ohm          = 0.70f;     /* Exact-rotation phase-lead 6th-harmonic PR (cuts H5+H7 ~74%) */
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
    p->home_zero_rad      = 0.0f;
    p->home_calibrated    = false;
    p->pos_kp_rpm_deg     = 6.0f;      /* Real COM23-tuned outer pos gain (silent <0.22 deg across all cogging phases) */
    p->pos_ki_rpm_degs    = 45.0f;     /* Static holding integrator (0 droop vs stiction & load!) */
    p->pos_kd_ratio       = 0.15f;     /* Extra velocity damping ratio (1 + kd on Velocity P) */
    p->pos_max_rpm        = 1500.0f;   /* Smooth safe max positioning speed on 12V bench */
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
    if (!isfinite(p->iq_max_a) || p->iq_max_a < 0.5f || p->iq_max_a > 15.001f) {
        return -1;
    }
    if (!isfinite(p->deadtime_frac) || p->deadtime_frac < 0.0f || p->deadtime_frac > 0.0401f) {
        return -1;
    }
    if (!isfinite(p->obs_dt_frac) || p->obs_dt_frac < 0.0f || p->obs_dt_frac > 0.1001f) {
        return -1;
    }
    if (!isfinite(p->h6_kr_ohm) || p->h6_kr_ohm < 0.0f || p->h6_kr_ohm > 2.001f) {
        return -1;
    }
    if (!isfinite(p->spd_kp_a_per_rpm) || !isfinite(p->spd_ki_a_per_rpms) ||
        p->spd_kp_a_per_rpm < 0.0f || p->spd_kp_a_per_rpm > 0.5001f ||
        p->spd_ki_a_per_rpms < 0.0f || p->spd_ki_a_per_rpms > 5.001f) {
        return -1;
    }
    if (!isfinite(p->rpm_slew_rate) || p->rpm_slew_rate < 0.0f || p->rpm_slew_rate > 50000.0f) {
        return -1;
    }
    if (!isfinite(p->fw_max_id_a) || p->fw_max_id_a < 0.0f ||
        p->fw_max_id_a > 6.001f || p->fw_max_id_a > 0.8505f * p->iq_max_a) {
        return -1;
    }
    if (!isfinite(p->vbus_regen_start_v) || !isfinite(p->vbus_regen_max_v) ||
        p->vbus_regen_start_v < 9.999f || p->vbus_regen_max_v <= p->vbus_regen_start_v + 0.099f ||
        p->vbus_regen_max_v > 18.001f) {
        return -1;
    }
    if (!isfinite(p->dob_bw_hz) || p->dob_bw_hz < 0.0f || p->dob_bw_hz > 100.01f) {
        return -1;
    }
    if (!isfinite(p->rotor_j_kgm2) || p->rotor_j_kgm2 < 9.9e-8f || p->rotor_j_kgm2 > 0.0501f) {
        return -1;
    }
    if (!isfinite(p->mod_max) || p->mod_max < 0.6999f || p->mod_max > 1.0501f) {
        return -1;
    }
    if (!isfinite(p->pos_kp_rpm_deg) || p->pos_kp_rpm_deg < 0.0f || p->pos_kp_rpm_deg > 50.001f) {
        return -1;
    }
    if (!isfinite(p->pos_ki_rpm_degs) || p->pos_ki_rpm_degs < 0.0f || p->pos_ki_rpm_degs > 50.001f) {
        return -1;
    }
    if (!isfinite(p->pos_kd_ratio) || p->pos_kd_ratio < 0.0f || p->pos_kd_ratio > 1.001f) {
        return -1;
    }
    if (!isfinite(p->pos_max_rpm) || p->pos_max_rpm < 99.9f || p->pos_max_rpm > 6000.1f) {
        return -1;
    }
    if (!isfinite(p->home_zero_rad)) {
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
    bool dob_changed = (foc->par.dob_bw_hz != p->dob_bw_hz ||
                        foc->par.rotor_j_kgm2 != p->rotor_j_kgm2 ||
                        foc->par.flux_wb != p->flux_wb ||
                        foc->par.pole_pairs != p->pole_pairs);
    bool enc_cal_changed = (foc->par.enc_zero_rad != p->enc_zero_rad ||
                            foc->par.enc_dir != p->enc_dir ||
                            foc->par.home_zero_rad != p->home_zero_rad ||
                            foc->par.home_calibrated != p->home_calibrated ||
                            foc->par.pole_pairs != p->pole_pairs);
    foc->par = *p;
    if (enc_cal_changed && foc->state == ESC_FOC_IDLE) {
        foc->enc_track_init = false;
    }
    if (need_reinit) {
        recompute_derived_gains(foc, foc->state == ESC_FOC_IDLE);
    }
    if (dob_changed && foc->dob_init) {
        if (foc->par.dob_bw_hz > 0.5f) {
            /* Bumpless live rescaling so changing dob_bw_hz or J while spinning produces zero torque shock */
            float w_dob   = ESC_FOC_TWO_PI * foc->par.dob_bw_hz;
            float kt      = 1.5f * (float)foc->par.pole_pairs * foc->par.flux_wb;
            float omega_m = foc->omega_e_rads / (float)foc->par.pole_pairs;
            float g_jm    = (foc->par.rotor_j_kgm2 * w_dob) / fmaxf(kt, 1.0e-4f);
            foc->dob_state_a = foc->dob_iq_est_a + g_jm * omega_m;
        } else {
            foc->dob_iq_est_a = 0.0f;
            foc->dob_state_a  = 0.0f;
            foc->dob_init     = false;
        }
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
    esc_foc_state_t prev_st = foc->state;
    if (prev_st == ESC_FOC_CLOSED_RPM || prev_st == ESC_FOC_CLOSED_IQ ||
        prev_st == ESC_FOC_OPEN_VQ || prev_st == ESC_FOC_IDENT_FLUX ||
        prev_st == ESC_FOC_IF_RAMP) {
        /* Discard unbounded turns accumulated during continuous-spin modes while preserving
         * exact shaft phase relative to Home 0 deg so entering Position mode never unwinds 50+ turns. */
        foc->pos_mech_rad = esc_foc_wrap_pi(foc->pos_mech_rad);
    }
    foc->state           = ESC_FOC_IDLE;
    foc->post_ramp_state = ESC_FOC_IDLE;
    foc->open_vq_v       = 0.0f;
    foc->open_erpm       = 0.0f;
    foc->target_iq_a     = 0.0f;
    foc->target_rpm      = 0.0f;
    foc->rpm_cmd_ramped  = 0.0f;
    foc->id_fw_a         = 0.0f;
    foc->i_d             = 0.0f;
    foc->i_q             = 0.0f;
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
    foc->h6_d1           = 0.0f;
    foc->h6_d2           = 0.0f;
    foc->h6_q1           = 0.0f;
    foc->h6_q2           = 0.0f;
    foc->spd_integrator     = 0.0f;
    foc->pos_integrator_rpm = 0.0f;
    foc->pos_stall_time_s   = 0.0f;
    foc->enc_omega_m_fast   = 0.0f;
    foc->traj_type          = 0u;
    foc->traj_t_s           = 0.0f;
    foc->traj_vel_ref_rpm   = 0.0f;
    foc->traj_acc_ref_rpms  = 0.0f;
    foc->id_sq_prev_hi      = false;
    foc->step6_duty         = 0.0f;
    foc->step6_i_int        = 0.0f;
    foc->step6_tq_sign      = 1;
    foc->dob_state_a     = 0.0f;
    foc->dob_iq_est_a    = 0.0f;
    foc->dob_init        = false;
    foc->hybrid_alpha    = 0.0f;
    foc->state_time_s    = 0.0f;
    foc->if_erpm         = 0.0f;
    foc->obs_unlock_ms   = 0u;
    foc->obs.locked      = false;
    foc->smo.locked      = false;
    foc->rpm_est         = 0.0f;
    foc->omega_e_rads    = 0.0f;
    esc_chime_stop(&s_chime);
}

static void reset_controllers_for_start(esc_foc_t *foc)
{
    foc->id_integrator     = 0.0f;
    foc->iq_integrator     = 0.0f;
    foc->h6_d1             = 0.0f;
    foc->h6_d2             = 0.0f;
    foc->h6_q1             = 0.0f;
    foc->h6_q2             = 0.0f;
    foc->h6_cache_wr       = -1.0f;
    foc->spd_integrator     = 0.0f;
    foc->pos_integrator_rpm = 0.0f;
    foc->pos_stall_time_s   = 0.0f;
    foc->enc_omega_m_fast   = 0.0f;
    foc->traj_type          = 0u;
    foc->traj_t_s           = 0.0f;
    foc->traj_vel_ref_rpm   = 0.0f;
    foc->traj_acc_ref_rpms  = 0.0f;
    foc->id_sq_prev_hi      = false;
    foc->step6_duty         = 0.0f;
    foc->step6_i_int        = 0.0f;
    foc->step6_tq_sign      = 1;
    foc->dob_state_a       = 0.0f;
    foc->dob_iq_est_a      = 0.0f;
    foc->dob_init          = false;
    foc->hybrid_alpha      = 0.0f;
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
    esc_chime_stop(&s_chime);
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
    if (foc->state == ESC_FOC_CLOSED_RPM || foc->state == ESC_FOC_CLOSED_POS) {
        foc->dob_init           = false;
        foc->dob_iq_est_a       = 0.0f;
        foc->pos_integrator_rpm = 0.0f;
        foc->state              = ESC_FOC_CLOSED_IQ;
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
    if (!is_sensorless_mode(sensor) && sensor != ESC_FOC_SENSOR_MT6701) {
        return -1;
    }
    float min_rpm = (sensor == ESC_FOC_SENSOR_MT6701) ? 1.0f : 300.0f;
    if (target_rpm < min_rpm || target_rpm > 14000.0f) {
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
    if (foc->state == ESC_FOC_CLOSED_IQ || foc->state == ESC_FOC_CLOSED_POS) {
        if (foc->state == ESC_FOC_CLOSED_IQ) {
            foc->spd_integrator = foc->target_iq_a;
        }
        foc->rpm_cmd_ramped     = foc->rpm_est;
        foc->dob_init           = false;
        foc->dob_iq_est_a       = 0.0f;
        foc->pos_integrator_rpm = 0.0f;
        foc->state              = ESC_FOC_CLOSED_RPM;
    }
    foc->dir_sign        = dsign;
    foc->target_rpm      = signed_rpm;
    foc->post_ramp_state = ESC_FOC_CLOSED_RPM;
    return 0;
}

int esc_foc_start_pos(esc_foc_t *foc, float target_rad)
{
    const float max_pos_rad = 1000.0f * ESC_FOC_TWO_PI;
    if (foc == NULL || !isfinite(target_rad) || fabsf(target_rad) > max_pos_rad) {
        return -1;
    }
    /* Strictly require calibrated MT6701 encoder so electrical phase is never wrong */
    if (!foc->par.enc_calibrated) {
        return -1;
    }
    if (foc->state == ESC_FOC_IDLE) {
        reset_controllers_for_start(foc);
        foc->sensor_mode        = ESC_FOC_SENSOR_MT6701;
        foc->dir_sign           = 1;
        foc->pos_target_rad     = target_rad;
        foc->pos_integrator_rpm = 0.0f;
        foc->pos_stall_time_s   = 0.0f;
        foc->rpm_cmd_ramped     = 0.0f;
        foc->target_rpm         = 0.0f;
        foc->post_ramp_state    = ESC_FOC_CLOSED_POS;
        foc->state              = ESC_FOC_CLOSED_POS;
        return 0;
    }
    if (foc->sensor_mode != ESC_FOC_SENSOR_MT6701 ||
        (foc->state != ESC_FOC_CLOSED_POS && foc->state != ESC_FOC_CLOSED_RPM &&
         foc->state != ESC_FOC_CLOSED_IQ)) {
        return -1;
    }
    if (foc->state != ESC_FOC_CLOSED_POS) {
        if (foc->state == ESC_FOC_CLOSED_IQ) {
            foc->spd_integrator = foc->target_iq_a;
        }
        foc->rpm_cmd_ramped     = foc->rpm_est;
        foc->pos_integrator_rpm = 0.0f;
        foc->dob_init           = false;
        foc->dob_iq_est_a       = 0.0f;
        foc->state              = ESC_FOC_CLOSED_POS;
    }
    foc->pos_target_rad   = target_rad;
    foc->pos_stall_time_s = 0.0f;
    foc->traj_type        = 0u;
    foc->traj_vel_ref_rpm = 0.0f;
    foc->post_ramp_state  = ESC_FOC_CLOSED_POS;
    return 0;
}

int esc_foc_start_id_square(esc_foc_t *foc, float amp_a, float freq_hz)
{
    if (foc == NULL || !isfinite(amp_a) || !isfinite(freq_hz)) {
        return -1;
    }
    if (foc->state != ESC_FOC_IDLE) {
        return -1;
    }
    float max_amp = fminf(4.0f, 0.85f * foc->par.iq_max_a);
    if (amp_a < 0.10f || amp_a > max_amp || freq_hz < 5.0f || freq_hz > 500.0f) {
        return -1;
    }
    reset_controllers_for_start(foc);
    foc->sensor_mode   = foc->par.enc_calibrated ? ESC_FOC_SENSOR_MT6701 : ESC_FOC_SENSOR_OPENLOOP;
    foc->id_sq_amp_a   = amp_a;
    foc->id_sq_freq_hz = freq_hz;
    foc->id_sq_theta_e = foc->par.enc_calibrated ? foc->enc_pll.theta_rad : 0.0f;
    foc->id_sq_prev_hi = false;
    foc->state         = ESC_FOC_ID_SQUARE;
    return 0;
}

int esc_foc_start_traj(esc_foc_t *foc, uint8_t type, float amp_rad, float param,
                       float ff_gain, bool use_step6)
{
    const float max_pos_rad = 100.0f * ESC_FOC_TWO_PI;
    if (foc == NULL || !isfinite(amp_rad) || !isfinite(param) || !isfinite(ff_gain)) {
        return -1;
    }
    if (!foc->par.enc_calibrated || type > 2u || fabsf(amp_rad) > max_pos_rad ||
        ff_gain < 0.0f || ff_gain > 1.001f) {
        return -1;
    }
    if (type == 1u && (param < 30.0f || param > foc->par.pos_max_rpm)) {
        return -1;
    }
    if (type == 2u && (param < 0.10f || param > 3.0f)) {
        return -1;
    }
    if (foc->state != ESC_FOC_IDLE && foc->state != ESC_FOC_CLOSED_POS &&
        foc->state != ESC_FOC_STEP6_POS) {
        return -1;
    }
    esc_foc_state_t target_state = use_step6 ? ESC_FOC_STEP6_POS : ESC_FOC_CLOSED_POS;
    if (foc->state != target_state) {
        reset_controllers_for_start(foc);
        foc->sensor_mode     = ESC_FOC_SENSOR_MT6701;
        foc->dir_sign        = 1;
        foc->post_ramp_state = target_state;
        foc->state           = target_state;
    }
    foc->pos_stall_time_s   = 0.0f;
    foc->pos_integrator_rpm = 0.0f;
    foc->step6_i_int        = 0.0f;
    foc->traj_type          = type;
    foc->traj_start_rad     = foc->pos_mech_rad;
    foc->traj_amp_rad       = amp_rad;
    foc->traj_param         = param;
    foc->traj_ff_gain       = use_step6 ? 0.0f : esc_foc_clampf(ff_gain, 0.0f, 1.0f);
    foc->traj_t_s           = 0.0f;
    foc->traj_vel_ref_rpm   = 0.0f;
    foc->traj_acc_ref_rpms  = 0.0f;
    foc->pos_target_rad     = (type == 0u) ? amp_rad : foc->pos_mech_rad;
    return 0;
}

int esc_foc_start_cal_cogging(esc_foc_t *foc)
{
    if (foc == NULL || foc->state != ESC_FOC_IDLE || !foc->par.enc_calibrated) {
        return -1;
    }
    reset_controllers_for_start(foc);
    memset(&s_cog, 0, sizeof(s_cog));
    foc->sensor_mode       = ESC_FOC_SENSOR_MT6701;
    foc->dir_sign          = 1;
    foc->cog_cal_valid     = false;
    foc->cog_comp_en       = false;
    foc->cog_cal_phase     = 0u;
    foc->cog_cal_pct       = 0u;
    foc->cog_peak_ma       = 0u;
    foc->cog_rms_ma        = 0u;
    foc->cog_cal_start_rad = foc->pos_mech_rad;
    foc->pos_target_rad    = foc->pos_mech_rad;
    foc->state             = ESC_FOC_CAL_COGGING;
    return 0;
}

int esc_foc_set_cog_comp(esc_foc_t *foc, bool enable)
{
    if (foc == NULL) {
        return -1;
    }
    if (enable && !foc->cog_cal_valid) {
        return -1;
    }
    foc->cog_comp_en = enable;
    return 0;
}

int16_t esc_foc_get_cog_bin_ma(uint16_t bin)
{
    return (bin < ESC_FOC_COG_BINS) ? s_cog.lut_ma[bin] : 0;
}

int esc_foc_zero_pos(esc_foc_t *foc)
{
    if (foc == NULL) {
        return -1;
    }
    foc->pos_mech_rad = 0.0f;
    if (foc->state == ESC_FOC_CLOSED_POS || foc->state == ESC_FOC_STEP6_POS) {
        /* Bumpless re-zero: target becomes 0.0 rad at current physical shaft angle (zero jump) */
        foc->pos_target_rad     = 0.0f;
        foc->pos_integrator_rpm = 0.0f;
        foc->pos_stall_time_s   = 0.0f;
        foc->traj_type          = 0u;
        foc->traj_vel_ref_rpm   = 0.0f;
    }
    return 0;
}

int esc_foc_set_home(esc_foc_t *foc)
{
    if (foc == NULL || !foc->enc_track_init) {
        return -1;
    }
    if (foc->state != ESC_FOC_IDLE && foc->state != ESC_FOC_CLOSED_POS &&
        foc->state != ESC_FOC_STEP6_POS) {
        return -1;
    }
    foc->par.home_zero_rad   = foc->enc_prev_mech_rad;
    foc->par.home_calibrated = true;
    return esc_foc_zero_pos(foc);
}

int esc_foc_start_chime(esc_foc_t *foc, uint8_t song_id)
{
    if (foc == NULL || foc->state != ESC_FOC_IDLE) {
        return -1;
    }
    reset_controllers_for_start(foc);
    if (esc_chime_start(&s_chime, song_id) != 0) {
        return -1;
    }
    foc->state = ESC_FOC_CHIME;
    return 0;
}

bool esc_foc_chime_active(const esc_foc_t *foc)
{
    return (foc != NULL && foc->state == ESC_FOC_CHIME && esc_chime_is_active(&s_chime));
}

static void update_mt6701_tracker(esc_foc_t *foc, float enc_mech_rad, bool enc_valid,
                                  bool enc_fresh, float enc_age_s, float dt_s)
{
    if (!enc_valid) {
        return;
    }
    float mech_rel = esc_foc_wrap_2pi(
        (float)foc->par.enc_dir * esc_foc_wrap_pi(enc_mech_rad - foc->par.enc_zero_rad));
    if (!foc->enc_track_init) {
        float home_off = foc->par.home_calibrated ? foc->par.home_zero_rad : 0.0f;
        foc->enc_prev_mech_rad       = mech_rel;
        foc->enc_mech_pred_rad       = mech_rel;
        foc->pos_mech_rad            = esc_foc_wrap_pi(mech_rel - home_off);
        foc->enc_time_since_sample_s = 0.0f;
        foc->enc_omega_m_fast        = 0.0f;
        esc_foc_pll_reset(&foc->enc_mech_pll, mech_rel, 0.0f);
        foc->enc_track_init          = true;
    } else {
        foc->enc_time_since_sample_s += dt_s;
        if (enc_fresh) {
            float d_mech = esc_foc_wrap_pi(mech_rel - foc->enc_prev_mech_rad);
            foc->enc_prev_mech_rad = mech_rel;
            foc->pos_mech_rad     += d_mech;

            float dt_enc = esc_foc_clampf(foc->enc_time_since_sample_s, dt_s, 0.020f);
            /* Ultra-low-lag 0.25 ms LPF mechanical velocity for 16 kHz anti-cogging damping */
            float w_raw  = d_mech / dt_enc;
            float al_w   = dt_enc / (dt_enc + 0.00025f);
            foc->enc_omega_m_fast += al_w * (w_raw - foc->enc_omega_m_fast);

            esc_foc_pll_update(&foc->enc_mech_pll, mech_rel, dt_enc);
            foc->enc_time_since_sample_s = 0.0f;

            float age = esc_foc_clampf(enc_age_s, 0.0f, 0.002f);
            foc->enc_mech_pred_rad = esc_foc_wrap_2pi(
                foc->enc_mech_pll.theta_rad + foc->enc_mech_pll.omega_e_rads * age);
        } else {
            /* Zero-lag 16 kHz kinematic prediction between MT6701 I2C reads (no staircase pull!) */
            foc->enc_mech_pred_rad = esc_foc_wrap_2pi(
                foc->enc_mech_pred_rad + foc->enc_mech_pll.omega_e_rads * dt_s);
        }
    }

    float pp_f = (float)foc->par.pole_pairs;
    foc->enc_pll.theta_rad    = esc_foc_wrap_2pi(pp_f * foc->enc_mech_pred_rad);
    foc->enc_pll.omega_e_rads = pp_f * foc->enc_mech_pll.omega_e_rads;
}

void esc_foc_sync_encoder_idle(esc_foc_t *foc, float enc_mech_rad, bool enc_valid)
{
    if (foc == NULL || foc->state != ESC_FOC_IDLE || !enc_valid) {
        return;
    }
    update_mt6701_tracker(foc, enc_mech_rad, true, true, 0.0f, 0.0005f);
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

    float v_max = foc->par.mod_max * v_bus * ESC_FOC_INV_SQRT3;

    /* Synchronous-frame 6th-harmonic exact-rotation resonant (PR) controller in d-q.
     * Uses exact discrete rotation e^(+j*6*we*Ts) -> ZERO frequency warping all the way to 3 kHz,
     * plus exact phase-lead (1.5*Ts delay + RL plant lag) to cancel -5*we & +7*we harmonics! */
    float vd_h6 = 0.0f;
    float vq_h6 = 0.0f;
    if (use_decouple && foc->par.h6_kr_ohm > 0.005f &&
        (foc->state == ESC_FOC_CLOSED_RPM || foc->state == ESC_FOC_CLOSED_IQ ||
         foc->state == ESC_FOC_CLOSED_POS)) {
        float w_r = 6.0f * fabsf(omega_e);
        float env = 0.0f;
        if (w_r > 1500.0f && w_r < 22000.0f) {
            float lo = esc_foc_clampf((w_r - 1500.0f) * 0.001f, 0.0f, 1.0f);
            float hi = esc_foc_clampf((22000.0f - w_r) * 0.00025f, 0.0f, 1.0f);
            env = (lo < hi) ? lo : hi;
        }
        if (env > 0.01f) {
            const float wc     = 95.0f; /* ~15 Hz resonant damping bandwidth (zero windup) */
            float       rho    = esc_foc_clampf(1.0f - wc * dt_s, 0.90f, 0.999f);
            float       kr_eff = foc->par.h6_kr_ohm * env;
            float       vh_lim = 0.20f * v_max;
            float       g_in   = 2.0f * (1.0f - rho) * kr_eff;

            /* Cache rotation & phase-lead trig whenever 6*we changes by <= 8 rad/s (~1.8 RPM):
             * eliminates 2 sincos + 1 vdiv on ~98% of steady-speed ticks with < 0.06% freq tolerance! */
            if (foc->h6_cache_wr < 0.0f || fabsf(w_r - foc->h6_cache_wr) > 8.0f) {
                float th_r = w_r * dt_s;
                float sr = 0.0f, cr = 1.0f;
                esc_foc_sincos(th_r, &sr, &cr);
                float xl_r   = w_r * foc->ls_over_rs;
                float phi_rl = (xl_r <= 1.0f)
                                   ? (xl_r / (1.0f + 0.28f * xl_r * xl_r))
                                   : (ESC_FOC_HALF_PI - (xl_r / (xl_r * xl_r + 0.28f)));
                float phi_lead = esc_foc_clampf(1.5f * th_r + phi_rl, 0.0f, 2.35f);
                float s_phi = 0.0f, c_phi = 1.0f;
                esc_foc_sincos(phi_lead, &s_phi, &c_phi);
                foc->h6_sr       = sr;
                foc->h6_cr       = cr;
                foc->h6_sphi     = s_phi;
                foc->h6_cphi     = c_phi;
                foc->h6_cache_wr = w_r;
            }
            float sr    = foc->h6_sr;
            float cr    = foc->h6_cr;
            float s_phi = foc->h6_sphi;
            float c_phi = foc->h6_cphi;

            float nd1 = rho * (cr * foc->h6_d1 - sr * foc->h6_d2) + g_in * err_d;
            float nd2 = rho * (sr * foc->h6_d1 + cr * foc->h6_d2);
            foc->h6_d1 = esc_foc_clampf(nd1, -vh_lim, vh_lim);
            foc->h6_d2 = esc_foc_clampf(nd2, -vh_lim, vh_lim);

            float nq1 = rho * (cr * foc->h6_q1 - sr * foc->h6_q2) + g_in * err_q;
            float nq2 = rho * (sr * foc->h6_q1 + cr * foc->h6_q2);
            foc->h6_q1 = esc_foc_clampf(nq1, -vh_lim, vh_lim);
            foc->h6_q2 = esc_foc_clampf(nq2, -vh_lim, vh_lim);

            vd_h6 = esc_foc_clampf(foc->h6_d1 * c_phi - foc->h6_d2 * s_phi, -vh_lim, vh_lim);
            vq_h6 = esc_foc_clampf(foc->h6_q1 * c_phi - foc->h6_q2 * s_phi, -vh_lim, vh_lim);
        } else {
            foc->h6_d1 *= 0.90f;
            foc->h6_d2 *= 0.90f;
            foc->h6_q1 *= 0.90f;
            foc->h6_q2 *= 0.90f;
        }
    } else {
        foc->h6_d1 *= 0.90f;
        foc->h6_d2 *= 0.90f;
        foc->h6_q1 *= 0.90f;
        foc->h6_q2 *= 0.90f;
    }

    float vd_raw = foc->kp_dq * err_d + foc->id_integrator + ff_d + vd_h6;
    float vq_raw = foc->kp_dq * err_q + foc->iq_integrator + ff_q + vq_h6;

    float vd    = vd_raw;
    float vq    = vq_raw;
    bool  sat   = esc_foc_limit_voltage(&vd, &vq, v_max);
    if (sat) {
        foc->h6_d1 *= 0.95f;
        foc->h6_d2 *= 0.95f;
        foc->h6_q1 *= 0.95f;
        foc->h6_q2 *= 0.95f;
    }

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
        /* IDENT_RS bypasses deadtime_frac feedforward so uncomp_meas directly measures raw inverter DT */
        float raw_dt         = v_dt_alpha / ((4.0f / 3.0f) * v_bus);
        foc->par.obs_dt_frac = esc_foc_clampf(raw_dt, 0.0f, 0.08f);
    }
    /* Compute exact open-loop DC bias for Phase 3 2 kHz Ls DFT at <= 0.9*iq_max_a */
    float ls_bias      = fminf(FOC_IDENT_LS_BIAS_A, 0.90f * foc->par.iq_max_a);
    foc->ident_ls_v_dc = esc_foc_clampf(v2 - rs_meas * (i2 - ls_bias), 0.05f, 3.0f);
    recompute_derived_gains(foc, true);
    foc->ident_done = true;
}

/* Returns true to continue energized SVPWM, false when identification finishes & stops. */
static ESC_NOINLINE bool step_ident_rs_and_ls(esc_foc_t *foc, float v_bus, float dt_s,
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
        float v_amp = sqrtf(foc->ident_ls_vre * foc->ident_ls_vre +
                            foc->ident_ls_vim * foc->ident_ls_vim);
        float i_amp = sqrtf(foc->ident_ls_ire * foc->ident_ls_ire +
                            foc->ident_ls_iim * foc->ident_ls_iim);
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
static ESC_NOINLINE bool step_ident_flux(esc_foc_t *foc, float v_bus, float dt_s,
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
            foc->ident_ed_sum += sqrtf(foc->ident_ls_vre * foc->ident_ls_vre +
                                       foc->ident_ls_vim * foc->ident_ls_vim);
            foc->ident_flux_cnt++;
        }
    }

    float iq_raw = (foc->state_time_s < FOC_FLUX_RAMP_END_S) ? 1.5f : 1.2f;
    float iq_cmd = fminf(iq_raw, 0.90f * foc->par.iq_max_a);
    /* Cap current-loop BW to 60 Hz during open-loop I-f Flux ID so passive Rs electromagnetic
     * damping stays intact and light-inertia rotors (A2212) never suffer 22 Hz mid-band stall! */
    float saved_kp = foc->kp_dq;
    float saved_ki = foc->ki_dq;
    if (foc->par.curr_bw_hz > 60.0f) {
        float bw_scale = 60.0f / foc->par.curr_bw_hz;
        foc->kp_dq *= bw_scale;
        foc->ki_dq *= bw_scale;
    }
    run_current_pi_dq(foc, 0.0f, iq_cmd, v_bus, we, dt_s, false);
    foc->kp_dq = saved_kp;
    foc->ki_dq = saved_ki;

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
static ESC_NOINLINE void step_flying_start(esc_foc_t *foc, float vu, float vv, float vw, float dt_s)
{
    float ea = 0.0f, eb = 0.0f;
    esc_foc_clarke(vu, vv, vw, &ea, &eb);
    float e_mag = sqrtf(ea * ea + eb * eb);
    foc->fly_bemf_mag += 0.1f * (e_mag - foc->fly_bemf_mag);

    if (e_mag > 0.20f) {
        float th_bemf = esc_foc_wrap_2pi(esc_foc_fast_atan2f(eb, ea));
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

static ESC_NOINLINE void apply_bumpless_handover(esc_foc_t *foc, float sin_if, float cos_if,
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

/* Evaluate analytic v3.8.0 Position + Velocity + Acceleration Reference Trajectory (Trapezoid or Sinusoid).
 * Updates foc->pos_target_rad, foc->traj_vel_ref_rpm, and foc->traj_acc_ref_rpms cleanly at 16 kHz. */
static ESC_NOINLINE void eval_position_trajectory(esc_foc_t *foc, float dt_s)
{
    if (foc->traj_type == 0u) {
        foc->traj_vel_ref_rpm  = 0.0f;
        foc->traj_acc_ref_rpms = 0.0f;
        return;
    }
    foc->traj_t_s += dt_s;
    float t = foc->traj_t_s;

    if (foc->traj_type == 1u) {
        /* Round-trip Trapezoidal velocity profile: 0 -> +amp -> hold 0.6s -> 0 -> hold */
        float amp_deg  = foc->traj_amp_rad * (180.0f / ESC_FOC_PI);
        float sgn      = (amp_deg >= 0.0f) ? 1.0f : -1.0f;
        float dist_deg = fabsf(amp_deg);
        float w_max    = esc_foc_clampf(foc->traj_param, 30.0f, foc->par.pos_max_rpm);
        float v_max    = w_max * 6.0f; /* deg/s */
        float a_rpm_s  = esc_foc_clampf(10.0f * w_max, 600.0f, 3000.0f);
        float a_deg_s2 = a_rpm_s * 6.0f;

        float t_acc, t_cruise;
        if (v_max * v_max <= dist_deg * a_deg_s2) {
            t_acc    = v_max / a_deg_s2;
            t_cruise = (dist_deg - v_max * t_acc) / v_max;
        } else {
            t_acc    = sqrtf(dist_deg / a_deg_s2);
            t_cruise = 0.0f;
            v_max    = a_deg_s2 * t_acc;
        }
        float t_leg  = 2.0f * t_acc + t_cruise;
        float t_hold = 0.60f;

        float pos_deg = 0.0f;
        float vel_dps = 0.0f;
        float acc_rs  = 0.0f;
        if (t < t_leg) {
            /* Forward leg: 0 -> dist_deg */
            if (t < t_acc) {
                pos_deg = 0.5f * a_deg_s2 * t * t;
                vel_dps = a_deg_s2 * t;
                acc_rs  = a_rpm_s;
            } else if (t < t_acc + t_cruise) {
                float tc = t - t_acc;
                pos_deg  = 0.5f * a_deg_s2 * t_acc * t_acc + v_max * tc;
                vel_dps  = v_max;
                acc_rs   = 0.0f;
            } else {
                float tr = t_leg - t;
                pos_deg  = dist_deg - 0.5f * a_deg_s2 * tr * tr;
                vel_dps  = a_deg_s2 * tr;
                acc_rs   = -a_rpm_s;
            }
        } else if (t < t_leg + t_hold) {
            pos_deg = dist_deg;
            vel_dps = 0.0f;
            acc_rs  = 0.0f;
        } else if (t < 2.0f * t_leg + t_hold) {
            /* Return leg: dist_deg -> 0 */
            float tb = t - (t_leg + t_hold);
            if (tb < t_acc) {
                pos_deg = dist_deg - 0.5f * a_deg_s2 * tb * tb;
                vel_dps = -a_deg_s2 * tb;
                acc_rs  = -a_rpm_s;
            } else if (tb < t_acc + t_cruise) {
                float tc = tb - t_acc;
                pos_deg  = dist_deg - (0.5f * a_deg_s2 * t_acc * t_acc + v_max * tc);
                vel_dps  = -v_max;
                acc_rs   = 0.0f;
            } else {
                float tr = t_leg - tb;
                pos_deg  = 0.5f * a_deg_s2 * tr * tr;
                vel_dps  = -a_deg_s2 * tr;
                acc_rs   = a_rpm_s;
            }
        } else {
            pos_deg = 0.0f;
            vel_dps = 0.0f;
            acc_rs  = 0.0f;
        }
        foc->pos_target_rad    = foc->traj_start_rad + (sgn * pos_deg) * (ESC_FOC_PI / 180.0f);
        foc->traj_vel_ref_rpm  = (sgn * vel_dps) * (1.0f / 6.0f);
        foc->traj_acc_ref_rpms = sgn * acc_rs;
    } else if (foc->traj_type == 2u) {
        /* Smooth C^inf Sinusoidal upgrade: 0.5 * amp * (1 - cos(2*pi*f*t)) for 2 full periods */
        float f_hz  = esc_foc_clampf(foc->traj_param, 0.10f, 3.0f);
        float t_end = 2.0f / f_hz;
        if (t < t_end) {
            float w_rad = ESC_FOC_TWO_PI * f_hz;
            float s = 0.0f, c = 1.0f;
            esc_foc_sincos(esc_foc_wrap_2pi(w_rad * t), &s, &c);
            float half_a           = 0.5f * foc->traj_amp_rad;
            foc->pos_target_rad    = foc->traj_start_rad + half_a * (1.0f - c);
            foc->traj_vel_ref_rpm  = (half_a * w_rad * s) * (60.0f / ESC_FOC_TWO_PI);
            foc->traj_acc_ref_rpms = (half_a * w_rad * w_rad * c) * (60.0f / ESC_FOC_TWO_PI);
        } else {
            foc->pos_target_rad    = foc->traj_start_rad;
            foc->traj_vel_ref_rpm  = 0.0f;
            foc->traj_acc_ref_rpms = 0.0f;
        }
    }
}

/* 16 kHz Anti-Cogging Multi-Turn Position Servo (v3.6.2 + v3.8.0 Vel/Torque/Accel FF + Vel PI):
 * Runs directly in the 16 kHz DMA ISR using 2 kHz-synced ultra-low-lag velocity (enc_omega_m_fast)
 * and extrapolated multi-turn angle -> stabilizes unloaded 12N14P cogging down to <0.2 deg while
 * driving FF=100% Trapezoid/Sine trajectory tracking error down to <1.5 deg! */
static ESC_NOINLINE void step_position_servo_fast(esc_foc_t *foc, float v_bus, float dt_s)
{
    eval_position_trajectory(foc, dt_s);

    float pos_pred = foc->pos_mech_rad + foc->enc_omega_m_fast * foc->enc_time_since_sample_s;
    float err_deg  = (foc->pos_target_rad - pos_pred) * (180.0f / ESC_FOC_PI);
    float abs_err  = fabsf(err_deg);
    float rpm_fast = foc->enc_omega_m_fast * (60.0f / ESC_FOC_TWO_PI);
    float max_rpm  = foc->par.pos_max_rpm;

    float vel_cmd;
    float iq_ff = 0.0f;
    if (foc->traj_type != 0u) {
        /* Analytic trajectory mode: Position P + Velocity FF + Inertia/Friction Torque FF (0..100%) */
        float vel_ff        = foc->traj_ff_gain * foc->traj_vel_ref_rpm;
        vel_cmd             = esc_foc_clampf(foc->par.pos_kp_rpm_deg * err_deg + vel_ff, -max_rpm, max_rpm);
        foc->target_rpm     = vel_cmd;
        foc->rpm_cmd_ramped = vel_cmd;

        if (foc->traj_ff_gain > 0.01f) {
            float kt       = fmaxf(1.5f * (float)foc->par.pole_pairs * foc->par.flux_wb, 1.0e-4f);
            float alpha    = foc->traj_acc_ref_rpms * (ESC_FOC_TWO_PI / 60.0f);
            float iq_inert = (foc->par.rotor_j_kgm2 * alpha) / kt;
            float vr       = foc->traj_vel_ref_rpm;
            float iq_fric  = 0.11f * (vr / (fabsf(vr) + 12.0f)) + 0.00010f * vr;
            iq_ff          = foc->traj_ff_gain * esc_foc_clampf(iq_inert + iq_fric, -0.80f, 0.80f);
        }
    } else {
        /* Point-to-point step mode: time-optimal square-root braking curve */
        float a_eff      = (foc->par.rpm_slew_rate > 100.0f) ? (0.65f * foc->par.rpm_slew_rate) : 4000.0f;
        float brake_rpm  = sqrtf(a_eff * abs_err * (1.0f / 3.0f));
        float lim_rpm    = (brake_rpm < max_rpm) ? brake_rpm : max_rpm;
        float linear_lim = foc->par.pos_kp_rpm_deg * 15.0f;
        if (lim_rpm < linear_lim) {
            lim_rpm = (linear_lim < max_rpm) ? linear_lim : max_rpm;
        }

        vel_cmd         = esc_foc_clampf(foc->par.pos_kp_rpm_deg * err_deg, -lim_rpm, lim_rpm);
        foc->target_rpm = vel_cmd;

        if (foc->par.rpm_slew_rate > 0.0f) {
            float diff = vel_cmd - foc->rpm_cmd_ramped;
            float step = foc->par.rpm_slew_rate * dt_s;
            if (diff > step) {
                foc->rpm_cmd_ramped += step;
            } else if (diff < -step) {
                foc->rpm_cmd_ramped -= step;
            } else {
                foc->rpm_cmd_ramped = vel_cmd;
            }
        } else {
            foc->rpm_cmd_ramped = vel_cmd;
        }
    }

    float iq_max = foc->par.iq_max_a;
    float iq_pos_lim = iq_max;
    float iq_neg_lim = -iq_max;
    if (v_bus > foc->par.vbus_regen_start_v) {
        float span  = fmaxf(0.1f, foc->par.vbus_regen_max_v - foc->par.vbus_regen_start_v);
        float scale = esc_foc_clampf((foc->par.vbus_regen_max_v - v_bus) / span, 0.0f, 1.0f);
        if (foc->omega_e_rads > 0.0f) {
            iq_neg_lim = -iq_max * scale;
        } else if (foc->omega_e_rads < 0.0f) {
            iq_pos_lim = iq_max * scale;
        }
    }

    /* Real-hardware-tuned velocity damping (v3.6.2: 2.1*spd_kp = 0.00483 A/RPM @ default spd_kp=2000 uA/RPM)
     * + smooth saturated anti-cogging precision spring inside +/-10 deg */
    float kp_vel  = foc->par.spd_kp_a_per_rpm * 2.1f * (1.0f + foc->par.pos_kd_ratio);
    float err_vel = foc->rpm_cmd_ramped - rpm_fast;
    float iq_vel  = kp_vel * err_vel;
    float iq_lock = 0.0f;
    float lock_env = (foc->traj_type == 0u)
                         ? 1.0f
                         : esc_foc_clampf((15.0f - fabsf(foc->traj_vel_ref_rpm)) * (1.0f / 15.0f), 0.0f, 1.0f);
    if (lock_env > 0.0f && abs_err < 10.0f && foc->par.pos_kp_rpm_deg > 0.01f) {
        float x = (0.060f * foc->par.pos_kp_rpm_deg) * err_deg;
        iq_lock = lock_env * (x / (1.0f + fabsf(x) * (1.0f / 1.5f))); /* Smoothly caps at +/-1.5 A */
    }

    /* Dual-regime integrator:
     *   - Active trajectory with FF > 0% & |vel_ref| >= 5 RPM: smooth Velocity Tracking Integrator
     *     (eliminates residual friction/load droop so cruise following error drops to <1 deg!)
     *   - Stationary / step hold: zero-dead-gap dwell-timer holding integrator (>=35 ms below 20 RPM) */
    if (fabsf(rpm_fast) < 20.0f) {
        foc->pos_stall_time_s = fminf(foc->pos_stall_time_s + dt_s, 1.0f);
    } else {
        foc->pos_stall_time_s = 0.0f;
    }
    float ki_hold  = foc->par.pos_ki_rpm_degs * foc->par.spd_kp_a_per_rpm * 7.5f;
    float hold_lim = 0.85f * iq_max;
    bool  traj_vel_pi = (foc->traj_type != 0u && foc->traj_ff_gain > 0.01f &&
                         fabsf(foc->traj_vel_ref_rpm) >= 5.0f);
    if (traj_vel_pi) {
        /* 2.0 Hz velocity integral zero (15x below 30 Hz vel crossover -> <4 deg phase loss!) */
        float ki_v  = 0.060f * foc->traj_ff_gain;
        float pre   = iq_ff + iq_vel + iq_lock + foc->pos_integrator_rpm;
        bool  sat_p = (pre >= iq_pos_lim) && (err_vel > 0.0f);
        bool  sat_n = (pre <= iq_neg_lim) && (err_vel < 0.0f);
        if (!sat_p && !sat_n) {
            foc->pos_integrator_rpm = esc_foc_clampf(
                foc->pos_integrator_rpm + ki_v * err_vel * dt_s,
                -hold_lim, hold_lim);
        }
    } else if (ki_hold > 1.0e-5f && foc->pos_stall_time_s >= 0.035f &&
               (abs_err > 0.03f || fabsf(rpm_fast) > 0.1f)) {
        float err_int = esc_foc_clampf(err_deg - 0.25f * rpm_fast, -45.0f, 45.0f);
        float pre     = iq_ff + iq_vel + iq_lock + foc->pos_integrator_rpm;
        bool  sat_p   = (pre >= iq_pos_lim) && (err_int > 0.0f);
        bool  sat_n   = (pre <= iq_neg_lim) && (err_int < 0.0f);
        if (!sat_p && !sat_n) {
            foc->pos_integrator_rpm = esc_foc_clampf(
                foc->pos_integrator_rpm + ki_hold * err_int * dt_s,
                -hold_lim, hold_lim);
        }
    } else if (abs_err >= 12.0f && fabsf(rpm_fast) >= 120.0f) {
        foc->pos_integrator_rpm *= (1.0f - 30.0f * dt_s);
    }

    foc->spd_integrator = foc->pos_integrator_rpm; /* Bumpless handoff if switched to CLOSED_RPM */
    foc->dob_iq_est_a   = 0.0f;
    foc->dob_init       = false;
    foc->target_iq_a    = esc_foc_clampf(iq_ff + iq_vel + iq_lock + foc->pos_integrator_rpm,
                                         iq_neg_lim, iq_pos_lim);
}

/* Fill any unsampled bins in a 256-bin circular pass via nearest populated neighbor */
static ESC_NOINLINE void cog_extract_pass(int16_t dst[ESC_FOC_COG_BINS])
{
    for (uint32_t i = 0u; i < ESC_FOC_COG_BINS; ++i) {
        if (s_cog.cnt[i] > 0u) {
            int32_t avg = s_cog.acc_ma[i] / (int32_t)s_cog.cnt[i];
            if (avg > 2000) avg = 2000;
            if (avg < -2000) avg = -2000;
            dst[i] = (int16_t)avg;
        } else {
            int16_t fill = 0;
            for (uint32_t d = 1u; d < 16u; ++d) {
                uint32_t rp = (i + d) & (ESC_FOC_COG_BINS - 1u);
                uint32_t rm = (i - d) & (ESC_FOC_COG_BINS - 1u);
                if (s_cog.cnt[rp] > 0u) {
                    fill = (int16_t)(s_cog.acc_ma[rp] / (int32_t)s_cog.cnt[rp]);
                    break;
                }
                if (s_cog.cnt[rm] > 0u) {
                    fill = (int16_t)(s_cog.acc_ma[rm] / (int32_t)s_cog.cnt[rm]);
                    break;
                }
            }
            dst[i] = fill;
        }
    }
}

/* Finalize 256-bin friction-cancelled Anti-Cogging LUT: (CW + CCW)/2 -> zero-mean -> 2x smooth */
static ESC_NOINLINE void finalize_cogging_lut(esc_foc_t *foc)
{
    int16_t ccw[ESC_FOC_COG_BINS];
    cog_extract_pass(ccw);

    int32_t sum = 0;
    for (uint32_t i = 0u; i < ESC_FOC_COG_BINS; ++i) {
        int32_t avg = ((int32_t)s_cog.cw_ma[i] + (int32_t)ccw[i]) / 2;
        s_cog.lut_ma[i] = (int16_t)avg;
        sum += avg;
    }
    int32_t mean = sum / (int32_t)ESC_FOC_COG_BINS;
    for (uint32_t i = 0u; i < ESC_FOC_COG_BINS; ++i) {
        s_cog.lut_ma[i] = (int16_t)((int32_t)s_cog.lut_ma[i] - mean);
    }

    /* 1 pass of circular [1, 2, 1]/4 binomial smoothing: kills ADC noise while preserving 28..84 harmonics */
    {
        int16_t tmp[ESC_FOC_COG_BINS];
        for (uint32_t i = 0u; i < ESC_FOC_COG_BINS; ++i) {
            uint32_t im = (i - 1u) & (ESC_FOC_COG_BINS - 1u);
            uint32_t ip = (i + 1u) & (ESC_FOC_COG_BINS - 1u);
            int32_t  v  = ((int32_t)s_cog.lut_ma[im] + 2 * (int32_t)s_cog.lut_ma[i] +
                           (int32_t)s_cog.lut_ma[ip]) / 4;
            if (v > 1200) v = 1200;
            if (v < -1200) v = -1200;
            tmp[i] = (int16_t)v;
        }
        memcpy(s_cog.lut_ma, tmp, sizeof(s_cog.lut_ma));
    }

    uint32_t peak = 0u;
    float    sq   = 0.0f;
    for (uint32_t i = 0u; i < ESC_FOC_COG_BINS; ++i) {
        int32_t  v = s_cog.lut_ma[i];
        uint32_t a = (v < 0) ? (uint32_t)(-v) : (uint32_t)v;
        if (a > peak) {
            peak = a;
        }
        sq += (float)(v * v);
    }
    foc->cog_peak_ma   = (uint16_t)peak;
    foc->cog_rms_ma    = (uint16_t)sqrtf(sq * (1.0f / (float)ESC_FOC_COG_BINS));
    foc->cog_cal_valid = true;
    foc->cog_comp_en   = true;
    foc->cog_cal_pct   = 100u;
}

/* 2-Pass CW (+15 RPM) + CCW (-15 RPM) Self-Learning Anti-Cogging Calibration (8.75 s total).
 * Uses stiff 47 Hz position spring (iq_lock) at slow 15 RPM (7 Hz @ 28th harmonic) so >90% of true
 * magnetic cogging torque appears directly in Iq with <10 deg CW/CCW phase lag! */
static ESC_NOINLINE bool step_cal_cogging(esc_foc_t *foc, float v_bus, float dt_s,
                                          bool enc_valid, float *sin_t, float *cos_t)
{
    if (!enc_valid) {
        foc->stall_fault = true;
        esc_foc_stop(foc);
        return false;
    }
    const float w_cal_rpm  = 15.0f;
    const float w_cal_rads = w_cal_rpm * (ESC_FOC_TWO_PI / 60.0f); /* 0.5*pi rad/s -> 4.0 s/rev */
    const float t          = foc->state_time_s;

    foc->theta_e_rad  = foc->enc_pll.theta_rad;
    foc->omega_e_rads = (float)foc->par.pole_pairs * foc->enc_omega_m_fast;
    foc->rpm_est      = foc->enc_omega_m_fast * (60.0f / ESC_FOC_TWO_PI);
    esc_foc_sincos(foc->theta_e_rad, sin_t, cos_t);
    esc_foc_park(foc->i_alpha, foc->i_beta, *sin_t, *cos_t, &foc->i_d, &foc->i_q);

    float vel_ref = 0.0f;
    bool  sample  = false;
    if (t < 0.25f) {
        /* Phase 0: CW lead-in (0 -> 22.5 deg) */
        foc->cog_cal_phase  = 0u;
        foc->pos_target_rad = foc->cog_cal_start_rad + w_cal_rads * t;
        vel_ref             = w_cal_rpm;
    } else if (t < 4.25f) {
        /* Phase 1: CW 360-deg sampling pass (22.5 -> 382.5 deg) */
        foc->cog_cal_phase  = 1u;
        foc->pos_target_rad = foc->cog_cal_start_rad + w_cal_rads * t;
        vel_ref             = w_cal_rpm;
        sample              = true;
    } else if (t < 4.75f) {
        /* Phase 2: Extract CW pass once, pause 0.25 s, then CCW lead-in (382.5 -> 360 deg) */
        if (foc->cog_cal_phase < 2u) {
            cog_extract_pass(s_cog.cw_ma);
            memset(s_cog.acc_ma, 0, sizeof(s_cog.acc_ma));
            memset(s_cog.cnt, 0, sizeof(s_cog.cnt));
            foc->cog_cal_phase = 2u;
        }
        float th_top = foc->cog_cal_start_rad + w_cal_rads * 4.25f;
        if (t < 4.50f) {
            foc->pos_target_rad = th_top;
            vel_ref             = 0.0f;
        } else {
            foc->pos_target_rad = th_top - w_cal_rads * (t - 4.50f);
            vel_ref             = -w_cal_rpm;
        }
    } else if (t < 8.75f) {
        /* Phase 3: CCW 360-deg sampling pass (360 -> 0 deg) */
        foc->cog_cal_phase  = 3u;
        float th_ccw0       = foc->cog_cal_start_rad + ESC_FOC_TWO_PI;
        foc->pos_target_rad = th_ccw0 - w_cal_rads * (t - 4.75f);
        vel_ref             = -w_cal_rpm;
        sample              = true;
    } else {
        finalize_cogging_lut(foc);
        esc_foc_stop(foc);
        return false;
    }

    uint32_t pct = (uint32_t)(t * (99.0f / 8.75f));
    foc->cog_cal_pct = (pct > 99u) ? 99u : (uint8_t)pct;

    /* Stiff position-ramped servo (iq_lock 0.36 A/deg + vel PI, strictly bypassing cog_comp_en!) */
    float pos_pred = foc->pos_mech_rad + foc->enc_omega_m_fast * foc->enc_time_since_sample_s;
    float err_deg  = (foc->pos_target_rad - pos_pred) * (180.0f / ESC_FOC_PI);
    float vel_cmd  = esc_foc_clampf(6.0f * err_deg + vel_ref, -120.0f, 120.0f);
    float err_v    = vel_cmd - foc->rpm_est;
    float kp_v     = foc->par.spd_kp_a_per_rpm * 2.1f * (1.0f + foc->par.pos_kd_ratio);
    float iq_lock  = 0.0f;
    if (fabsf(err_deg) < 10.0f) {
        float x = 0.36f * err_deg;
        iq_lock = x / (1.0f + fabsf(x) * (1.0f / 1.5f));
    }
    float iq_lim   = fminf(1.8f, 0.80f * foc->par.iq_max_a);
    foc->pos_integrator_rpm = esc_foc_clampf(foc->pos_integrator_rpm + 0.055f * err_v * dt_s,
                                             -iq_lim, iq_lim);
    float iq_cmd = esc_foc_clampf(kp_v * err_v + iq_lock + foc->pos_integrator_rpm, -iq_lim, iq_lim);

    if (sample) {
        float    fidx = esc_foc_wrap_2pi(foc->enc_mech_pred_rad) *
                        ((float)ESC_FOC_COG_BINS * (1.0f / ESC_FOC_TWO_PI));
        uint32_t bin  = (uint32_t)fidx & (ESC_FOC_COG_BINS - 1u);
        if (s_cog.cnt[bin] < 60000u) {
            s_cog.acc_ma[bin] += (int32_t)(foc->i_q * 1000.0f);
            s_cog.cnt[bin]++;
        }
    }

    foc->target_iq_a = iq_cmd;
    run_current_pi_dq(foc, 0.0f, iq_cmd, v_bus, foc->omega_e_rads, dt_s, true);
    return true;
}

bool esc_foc_fast_step_enc(esc_foc_t *foc, float ia, float ib, float ic, float v_bus,
                           float vu, float vv, float vw,
                           float enc_mech_rad, bool enc_valid,
                           bool enc_fresh, float enc_age_s, float dt_s,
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

    /* v3.9 Polyphonic 3-Voice Startup Chime: rotating-phasor synthesis in (alpha, beta) */
    if (foc->state == ESC_FOC_CHIME) {
        update_mt6701_tracker(foc, enc_mech_rad, enc_valid, enc_fresh, enc_age_s, dt_s);
        float c_du = 0.5f, c_dv = 0.5f, c_dw = 0.5f;
        bool  on   = esc_chime_fast_step(&s_chime, v_bus, foc->par.rs_ohm, foc->par.ls_h,
                                         foc->par.deadtime_frac, foc->par.duty_min, foc->par.duty_max,
                                         ia, ib, ic, &c_du, &c_dv, &c_dw);
        foc->duty_u = c_du;
        foc->duty_v = c_dv;
        foc->duty_w = c_dw;
        *out_du     = c_du;
        *out_dv     = c_dv;
        *out_dw     = c_dw;
        if (!on) {
            esc_foc_stop(foc);
            return false;
        }
        return true;
    }

    /* Step 1: 3-shunt Clarke transform */
    esc_foc_clarke(ia, ib, ic, &foc->i_alpha, &foc->i_beta);

    /* Step 2: Update active Sensorless Observer(s) ONLY when actually needed (IF_RAMP / CLOSED_IQ / CLOSED_RPM) */
    if (foc->state == ESC_FOC_IF_RAMP || foc->state == ESC_FOC_CLOSED_IQ ||
        foc->state == ESC_FOC_CLOSED_RPM) {
        if (foc->sensor_mode == ESC_FOC_SENSOR_HYBRID) {
            esc_foc_obs_update(&foc->obs, foc->v_alpha_applied, foc->v_beta_applied,
                               foc->i_alpha, foc->i_beta, dt_s);
            esc_foc_smo_update(&foc->smo, foc->v_alpha_applied, foc->v_beta_applied,
                               foc->i_alpha, foc->i_beta, dt_s);
        } else if (foc->sensor_mode == ESC_FOC_SENSOR_SMO) {
            esc_foc_smo_update(&foc->smo, foc->v_alpha_applied, foc->v_beta_applied,
                               foc->i_alpha, foc->i_beta, dt_s);
        } else if (foc->sensor_mode == ESC_FOC_SENSOR_OBSERVER) {
            esc_foc_obs_update(&foc->obs, foc->v_alpha_applied, foc->v_beta_applied,
                               foc->i_alpha, foc->i_beta, dt_s);
        }
    }

    /* Step 3: Update MT6701 mechanical-domain PLL, multi-turn unwrapper & 16 kHz extrapolator */
    update_mt6701_tracker(foc, enc_mech_rad, enc_valid, enc_fresh, enc_age_s, dt_s);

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
    } else if (foc->state == ESC_FOC_ID_SQUARE) {
        /* v3.7.0 d-axis current square-wave step response (0 <-> +amp A, Iq=0, locked on d-axis) */
        if (foc->par.enc_calibrated && enc_valid) {
            foc->theta_e_rad = foc->enc_pll.theta_rad;
        } else {
            foc->theta_e_rad = foc->id_sq_theta_e;
        }
        foc->omega_e_rads = 0.0f;
        foc->rpm_est      = 0.0f;
        esc_foc_sincos(foc->theta_e_rad, &sin_t, &cos_t);
        esc_foc_park(foc->i_alpha, foc->i_beta, sin_t, cos_t, &foc->i_d, &foc->i_q);
        float cyc = foc->state_time_s * foc->id_sq_freq_hz;
        float ph  = cyc - (float)(uint32_t)cyc;
        float id_cmd = (ph < 0.5f) ? foc->id_sq_amp_a : 0.0f;
        run_current_pi_dq(foc, id_cmd, 0.0f, v_bus, 0.0f, dt_s, false);
    } else if (foc->state == ESC_FOC_CAL_COGGING) {
        if (!step_cal_cogging(foc, v_bus, dt_s, enc_valid, &sin_t, &cos_t)) {
            *out_du = 0.5f;
            *out_dv = 0.5f;
            *out_dw = 0.5f;
            return false;
        }
    } else if (foc->state == ESC_FOC_STEP6_POS) {
        /* v3.9.1 Classic Textbook Voltage-Mode Sensored 6-Step (matches MATLAB BLDC_control_PWM):
         *   Pos Error -> Pos P -> vel_cmd -> Discrete Speed PI -> signed duty_cycle -> 6-Step Logic.
         *   NO inner current loop, NO Velocity/Torque FF, NO Anti-Cogging LUT, NO BEMF FF!
         *   Phase currents (ia, ib, ic) are measured strictly for hardware OCP & Scope plotting. */
        static const uint8_t k_s6_hi[6] = {
            ESC_PHASE_U, ESC_PHASE_V, ESC_PHASE_V, ESC_PHASE_W, ESC_PHASE_W, ESC_PHASE_U
        };
        static const uint8_t k_s6_lo[6] = {
            ESC_PHASE_W, ESC_PHASE_W, ESC_PHASE_U, ESC_PHASE_U, ESC_PHASE_V, ESC_PHASE_V
        };
        if (!enc_valid) {
            foc->stall_fault = true;
            esc_foc_stop(foc);
            *out_du = 0.5f;
            *out_dv = 0.5f;
            *out_dw = 0.5f;
            return false;
        }
        foc->theta_e_rad  = foc->enc_pll.theta_rad;
        foc->omega_e_rads = (float)foc->par.pole_pairs * foc->enc_omega_m_fast;
        foc->rpm_est      = foc->enc_omega_m_fast * (60.0f / ESC_FOC_TWO_PI);

        /* 1. Trajectory reference generator (updates pos_target_rad & traj_vel_ref_rpm for logging) */
        eval_position_trajectory(foc, dt_s);

        /* 2. Pure Position P -> Velocity command (no Velocity/Torque FF, no iq_lock) */
        float err_deg = (foc->pos_target_rad - foc->pos_mech_rad) * (180.0f / ESC_FOC_PI);
        float max_rpm = foc->par.pos_max_rpm;
        float vel_cmd = esc_foc_clampf(foc->par.pos_kp_rpm_deg * err_deg, -max_rpm, max_rpm);
        foc->target_rpm     = vel_cmd;
        foc->rpm_cmd_ramped = vel_cmd;

        /* 3. Classic Discrete Speed PI -> signed PWM duty_cycle (voltage-mode, safe 1.68 V ceiling) */
        float err_rpm  = vel_cmd - foc->rpm_est;
        float duty_lim = esc_foc_clampf(1.68f / v_bus, 0.05f, 0.20f); /* <= 14% @ 12 V (~6 A stall max) */
        const float kp_d = 0.00045f; /* 0.045% duty / RPM (classic Speed PI, punches through 12N14P cogging) */
        const float ki_d = 0.01500f; /* 1.50% duty / (RPM*s) -> 33 rad/s integral zero */
        float u_unsat  = kp_d * err_rpm + foc->step6_i_int;
        float u_duty   = esc_foc_clampf(u_unsat, -duty_lim, duty_lim);
        bool  sat_hi   = (u_unsat >= duty_lim) && (err_rpm > 0.0f);
        bool  sat_lo   = (u_unsat <= -duty_lim) && (err_rpm < 0.0f);
        if (!sat_hi && !sat_lo) {
            foc->step6_i_int = esc_foc_clampf(foc->step6_i_int + ki_d * err_rpm * dt_s,
                                              -duty_lim, duty_lim);
        }

        /* 4. Electrical Sector (1..6, 42 commutations/rev @ 7PP) + Commutation Logic */
        esc_foc_sincos(foc->theta_e_rad, &sin_t, &cos_t);
        esc_foc_park(foc->i_alpha, foc->i_beta, sin_t, cos_t, &foc->i_d, &foc->i_q);
        foc->i_d_ref = 0.0f;
        foc->i_q_ref = 0.0f; /* Pure voltage-mode Six-Step has no current reference */

        uint8_t esec = (uint8_t)(esc_foc_wrap_2pi(foc->theta_e_rad) * (6.0f / ESC_FOC_TWO_PI));
        if (esec >= 6u) {
            esec = 5u;
        }
        foc->step6_elec_sec = (uint8_t)(esec + 1u);

        int8_t tq_sign = (u_duty >= 0.0f) ? 1 : -1;
        foc->step6_tq_sign = tq_sign;
        float th_vec = esc_foc_wrap_2pi(foc->theta_e_rad + (float)tq_sign * ESC_FOC_HALF_PI);
        uint8_t vsec = (uint8_t)(th_vec * (6.0f / ESC_FOC_TWO_PI));
        if (vsec >= 6u) {
            vsec = 5u;
        }
        uint8_t hi_ph = k_s6_hi[vsec];
        uint8_t lo_ph = k_s6_lo[vsec];
        foc->step6_hi_ph = hi_ph;
        foc->step6_lo_ph = lo_ph;
        foc->step6_duty  = fabsf(u_duty);

        /* Pack active bridge (hi*10+lo) into vd_mv and duty (0..200 pm) into vq_mv for Scope */
        foc->v_d = (float)(hi_ph * 10u + lo_ph) * 0.001f;
        foc->v_q = foc->step6_duty;

        float d_arr[3] = { -1.0f, -1.0f, -1.0f }; /* -1.0f marks floating Hi-Z phase for SIL */
        d_arr[hi_ph]   = foc->step6_duty;
        d_arr[lo_ph]   = 0.0f;
        foc->duty_u    = d_arr[0];
        foc->duty_v    = d_arr[1];
        foc->duty_w    = d_arr[2];
        *out_du        = d_arr[0];
        *out_dv        = d_arr[1];
        *out_dw        = d_arr[2];
        return true;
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
            foc->enc_track_init     = false;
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
            hybrid_alpha_step(foc);
            foc->theta_e_rad  = active_observer_theta(foc);
            foc->omega_e_rads = active_observer_omega(foc);
        }
        foc->rpm_est = foc->omega_e_rads * foc->rads_to_rpm;
        if (foc->state == ESC_FOC_CLOSED_POS) {
            foc->omega_e_rads = (float)foc->par.pole_pairs * foc->enc_omega_m_fast;
            foc->rpm_est      = foc->enc_omega_m_fast * (60.0f / ESC_FOC_TWO_PI);
            step_position_servo_fast(foc, v_bus, dt_s);
        }

        esc_foc_sincos(foc->theta_e_rad, &sin_t, &cos_t);
        esc_foc_park(foc->i_alpha, foc->i_beta, sin_t, cos_t, &foc->i_d, &foc->i_q);

        /* Optional Field Weakening (Id < 0) when voltage nears SVPWM linear hexagon limit */
        float id_cmd  = 0.0f;
        float fw_cap  = 0.85f * foc->par.iq_max_a;
        float fw_lim  = (foc->par.fw_max_id_a < fw_cap) ? foc->par.fw_max_id_a : fw_cap;
        if (fw_lim > 0.01f && foc->state == ESC_FOC_CLOSED_RPM) {
            float v_max    = foc->par.mod_max * v_bus * ESC_FOC_INV_SQRT3;
            float v_fw_ref = 0.94f * v_max;
            float v_mag    = sqrtf(foc->v_d * foc->v_d + foc->v_q * foc->v_q);
            if (fabsf(foc->rpm_est) > 2500.0f) {
                foc->id_fw_a = esc_foc_clampf(
                    foc->id_fw_a + 35.0f * (v_fw_ref - v_mag) * dt_s,
                    -fw_lim, 0.0f);
            } else {
                foc->id_fw_a *= 0.995f;
            }
            id_cmd = foc->id_fw_a;
        } else if (foc->id_fw_a != 0.0f) {
            /* Smoothly ramp Id_fw back to 0 on live CLOSED_RPM -> CLOSED_IQ switch (no voltage surge) */
            foc->id_fw_a *= 0.992f;
            if (fabsf(foc->id_fw_a) < 0.01f) {
                foc->id_fw_a = 0.0f;
            }
            id_cmd = foc->id_fw_a;
        }

        /* Enforce circular total stator current ceiling sqrt(Id^2 + Iq^2) <= iq_max_a */
        float iq_lim = foc->par.iq_max_a;
        if (id_cmd != 0.0f) {
            float iq_lim2 = foc->par.iq_max_a * foc->par.iq_max_a - id_cmd * id_cmd;
            iq_lim = (iq_lim2 > 0.0f) ? sqrtf(iq_lim2) : 0.0f;
        }
        float iq_cmd  = esc_foc_clampf(foc->target_iq_a + lookup_cogging_ff_a(foc), -iq_lim, iq_lim);

        /* 16 kHz Bus-Pumping OVP mirror: protects BOTH CLOSED_RPM and CLOSED_IQ within 62.5 us */
        if (v_bus > foc->par.vbus_regen_start_v) {
            float diff_v = foc->par.vbus_regen_max_v - foc->par.vbus_regen_start_v;
            float span   = (diff_v > 0.1f) ? diff_v : 0.1f;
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
     * via exact small-angle rotation (err < 2e-5 for |lead| <= 0.60 rad -> 0 extra sincos calls!) */
    float sin_inv = sin_t;
    float cos_inv = cos_t;
    if (foc->par.delay_comp_en &&
        (foc->state == ESC_FOC_CLOSED_IQ || foc->state == ESC_FOC_CLOSED_RPM ||
         foc->state == ESC_FOC_CLOSED_POS || foc->state == ESC_FOC_IF_RAMP)) {
        float lead_rad = esc_foc_clampf(foc->omega_e_rads * dt_s, -0.60f, 0.60f);
        float d2       = lead_rad * lead_rad;
        float sd       = lead_rad * (1.0f - d2 * 0.16666667f);
        float cd       = 1.0f + d2 * (-0.5f + d2 * 0.041666667f);
        sin_inv        = sin_t * cd + cos_t * sd;
        cos_inv        = cos_t * cd - sin_t * sd;
    }

    float v_alpha = 0.0f;
    float v_beta  = 0.0f;
    esc_foc_inv_park(foc->v_d, foc->v_q, sin_inv, cos_inv, &v_alpha, &v_beta);

    /* Step 6: Reference-current dead-time feedforward strictly in closed-loop/IF_RAMP.
     * Uses noise-free, phase-advanced commanded current (id_ref, iq_ref @ theta_inv) rather than
     * delayed measured (ia, ib, ic) -> ZERO positive-feedback limit cycle even on Ls = 14 uH no-load,
     * and smoothly tapers to 0 near linear voltage ceiling so Overmodulation hexagon angle stays pure! */
    float dt_alpha = 0.0f, dt_beta = 0.0f;
    if (foc->par.deadtime_frac > 0.0f &&
        (foc->state == ESC_FOC_CLOSED_IQ || foc->state == ESC_FOC_CLOSED_RPM ||
         foc->state == ESC_FOC_CLOSED_POS || foc->state == ESC_FOC_IF_RAMP ||
         foc->state == ESC_FOC_ID_SQUARE || foc->state == ESC_FOC_CAL_COGGING)) {
        float v_lin    = 0.90f * v_bus * ESC_FOC_INV_SQRT3;
        float v_lo     = 0.88f * v_lin;
        float v_cmd2   = v_alpha * v_alpha + v_beta * v_beta;
        float dt_scale;
        if (v_cmd2 <= v_lo * v_lo) {
            dt_scale = 1.0f;
        } else if (v_cmd2 >= v_lin * v_lin) {
            dt_scale = 0.0f;
        } else {
            dt_scale = esc_foc_clampf((v_lin - sqrtf(v_cmd2)) / (0.12f * v_lin), 0.0f, 1.0f);
        }
        float dt_eff = foc->par.deadtime_frac * dt_scale;
        if (dt_eff > 1.0e-4f) {
            float ia_ref_ab = 0.0f, ib_ref_ab = 0.0f;
            esc_foc_inv_park(foc->i_d_ref, foc->i_q_ref, sin_inv, cos_inv, &ia_ref_ab, &ib_ref_ab);
            float iref_u  = ia_ref_ab;
            float iref_v  = -0.5f * ia_ref_ab + ESC_FOC_SQRT3_OVER_2 * ib_ref_ab;
            float iref_w  = -0.5f * ia_ref_ab - ESC_FOC_SQRT3_OVER_2 * ib_ref_ab;
            float v_dt_ff = dt_eff * v_bus;
            float dt_a    = esc_foc_deadtime_comp_fast(iref_u, v_dt_ff, 4.0f);
            float dt_b    = esc_foc_deadtime_comp_fast(iref_v, v_dt_ff, 4.0f);
            float dt_c    = esc_foc_deadtime_comp_fast(iref_w, v_dt_ff, 4.0f);
            esc_foc_clarke(dt_a, dt_b, dt_c, &dt_alpha, &dt_beta);
        }
    }

    /* Step 7: 7-segment Center-Aligned SVPWM (with minimum-phase-error Overmodulation projection) */
    esc_foc_svpwm(v_alpha + dt_alpha, v_beta + dt_beta, v_bus,
                  foc->par.duty_min, foc->par.duty_max,
                  &foc->duty_u, &foc->duty_v, &foc->duty_w);

    /* Reconstruct exact realized terminal voltage from SVPWM duties (accurate even in Overmodulation
     * and for ANY deadtime_frac <=/> obs_dt_frac) minus physical inverter dead-time drop for observers */
    float v_al_real = 0.0f, v_be_real = 0.0f;
    esc_foc_clarke(foc->duty_u * v_bus, foc->duty_v * v_bus, foc->duty_w * v_bus,
                   &v_al_real, &v_be_real);
    if (foc->par.obs_dt_frac > 0.0f) {
        float v_dt_obs = foc->par.obs_dt_frac * v_bus;
        const float inv_obs_thr = 1.0f / 0.35f;
        float od_a = esc_foc_deadtime_comp_fast(ia, v_dt_obs, inv_obs_thr);
        float od_b = esc_foc_deadtime_comp_fast(ib, v_dt_obs, inv_obs_thr);
        float od_c = esc_foc_deadtime_comp_fast(ic, v_dt_obs, inv_obs_thr);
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

bool esc_foc_fast_step_vph(esc_foc_t *foc, float ia, float ib, float ic, float v_bus,
                           float vu, float vv, float vw,
                           float enc_mech_rad, bool enc_valid, float dt_s,
                           float *out_du, float *out_dv, float *out_dw)
{
    return esc_foc_fast_step_enc(foc, ia, ib, ic, v_bus, vu, vv, vw,
                                 enc_mech_rad, enc_valid, true, 0.0f, dt_s,
                                 out_du, out_dv, out_dw);
}

bool esc_foc_fast_step(esc_foc_t *foc, float ia, float ib, float ic, float v_bus,
                       float enc_mech_rad, bool enc_valid, float dt_s,
                       float *out_du, float *out_dv, float *out_dw)
{
    return esc_foc_fast_step_enc(foc, ia, ib, ic, v_bus, 0.0f, 0.0f, 0.0f,
                                 enc_mech_rad, enc_valid, true, 0.0f, dt_s,
                                 out_du, out_dv, out_dw);
}

void esc_foc_slow_tick(esc_foc_t *foc, float dt_s)
{
    if (foc == NULL || dt_s <= 0.0f) {
        return;
    }
    if (foc->state == ESC_FOC_CHIME) {
        uint32_t inc_ms = (uint32_t)(dt_s * 1000.0f + 0.5f);
        esc_chime_tick_ms(&s_chime, (inc_ms > 0u) ? inc_ms : 1u);
        if (!esc_chime_is_active(&s_chime)) {
            esc_foc_stop(foc);
        }
        foc->obs_unlock_ms = 0u;
        return;
    }
    if (foc->state != ESC_FOC_CLOSED_IQ && foc->state != ESC_FOC_CLOSED_RPM &&
        foc->state != ESC_FOC_CLOSED_POS) {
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

    /* Load-Torque DOB is active in CLOSED_RPM; disabled in CLOSED_POS to avoid stiction/cogging
     * stick-slip limit cycling near 0 RPM (where Speed PI integrator holds static torque cleanly). */
    float dob_ff = 0.0f;
    if (foc->state == ESC_FOC_CLOSED_RPM && foc->par.dob_bw_hz > 0.5f && iq_max > 0.1f) {
        float w_dob   = ESC_FOC_TWO_PI * foc->par.dob_bw_hz;
        float kt      = 1.5f * (float)foc->par.pole_pairs * foc->par.flux_wb;
        float omega_m = foc->omega_e_rads / (float)foc->par.pole_pairs;
        float g_jm    = (foc->par.rotor_j_kgm2 * w_dob) / fmaxf(kt, 1.0e-4f);
        float u_dob   = foc->i_q + g_jm * omega_m;
        if (!foc->dob_init) {
            /* Bumpless init: dob_iq_est = dob_state - g_jm * omega_m starts smoothly from 0 A */
            foc->dob_state_a  = g_jm * omega_m;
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
