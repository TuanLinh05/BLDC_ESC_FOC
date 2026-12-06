#include "esc_sensorless.h"

#include <stddef.h>

/* Verified 6-step commutation sequence for ESC_BTL_01122026 + A2212 1000KV (CW = 0->5) */
static const uint8_t k_sl_table[6][3] = {
    /* {hi_phase, lo_phase, float_phase} */
    {ESC_PHASE_U, ESC_PHASE_V, ESC_PHASE_W}, /* Step 0: U+ V-, sense W (CW falling=0) */
    {ESC_PHASE_U, ESC_PHASE_W, ESC_PHASE_V}, /* Step 1: U+ W-, sense V (CW rising=1)  */
    {ESC_PHASE_V, ESC_PHASE_W, ESC_PHASE_U}, /* Step 2: V+ W-, sense U (CW falling=0) */
    {ESC_PHASE_V, ESC_PHASE_U, ESC_PHASE_W}, /* Step 3: V+ U-, sense W (CW rising=1)  */
    {ESC_PHASE_W, ESC_PHASE_U, ESC_PHASE_V}, /* Step 4: W+ U-, sense V (CW falling=0) */
    {ESC_PHASE_W, ESC_PHASE_V, ESC_PHASE_U}, /* Step 5: W+ V-, sense U (CW rising=1)  */
};

#define SL_MIN_STEP_US          100u    /* ~14,285 RPM @ 7 PP */
#define SL_MAX_STEP_US          50000u  /* ~28 RPM @ 7 PP */
#define SL_PWM_SAMPLE_US        50u     /* 20 kHz TIM1_CC4 period */
#define SL_ZCD_LOCK_HANDOVER    4u      /* Consecutive true-edge ZCDs before closing loop */
#define SL_MAX_MISSED_ZCD       8u      /* Consecutive missed ZCDs before stall trip */
#define SL_RAMP_MAX_END_STEPS   48u     /* Max steps spent at ramp_end without ZCD lock */
#define SL_RAMP_MAX_TOTAL_STEPS 350u    /* Hard upper cap on open-loop ramp duration (~1.2 s) */
#define SL_VF_RPM_DIV           20u     /* Lean A2212 V/f: +1 permille per 20 RPM (9% -> 14.1%) */
#define SL_VF_MAX_BOOST_PM      80u     /* Cap V/f ramp boost to +8% above ramp_duty_pm */
#define SL_EARLY_DEMAG_MARGIN_US 150u   /* Extra margin past blanking so long even-step demag ends */
#define SL_EARLY_ALARM_GUARD_US  40u    /* Minimum lead time when pulling TIM2 alarm earlier */

static uint8_t advance_step(uint8_t step_idx, uint8_t dir)
{
    if (dir == 0u) {
        return (uint8_t)((step_idx + 1u) % 6u);
    }
    return (uint8_t)((step_idx + 5u) % 6u);
}

static uint32_t compute_blanking_us(const esc_sl_t *sl)
{
    uint32_t blank = (sl->t_step_us * (uint32_t)sl->par.blanking_pct) / 100u;
    uint32_t floor_us;
    if (sl->t_step_us < 320u) {
        /* Above ~4500 RPM, keep blanking floor compact (<=50 us) so 20 kHz sampling has headroom */
        uint32_t quarter = sl->t_step_us / 4u;
        floor_us = (quarter < 50u) ? quarter : 50u;
    } else {
        uint32_t third = sl->t_step_us / 3u;
        floor_us = (third < 60u) ? third : 60u;
    }
    if (blank < floor_us) {
        blank = floor_us;
    }
    /* Physical demag + 10 nF RC settling on A2212/ESC_BTL is <90 us;
     * cap blanking at 120 us so unloaded/fast-accelerating rotors never hide pre-crossing! */
    uint32_t cap = (sl->t_step_us * 2u) / 5u;
    if (cap > 120u) {
        cap = 120u;
    }
    if (blank > cap) {
        blank = cap;
    }
    return blank;
}

static uint8_t effective_zcd_filter(const esc_sl_t *sl)
{
    uint8_t filt = sl->par.zcd_filter;
    if (filt < 1u) {
        filt = 1u;
    }
    /* At 20 kHz (50 us/sample), steps < 280 us (>5100 RPM @ 7 PP) need 1-sample debounce
     * to maintain clean pre-crossing & crossing headroom up to 8000+ RPM. */
    if (sl->t_step_us < 280u) {
        return 1u;
    }
    if (sl->t_step_us < 420u && filt > 2u) {
        return 2u;
    }
    return filt;
}

static uint32_t compute_early_guard_us(const esc_sl_t *sl, uint32_t blank_us)
{
    uint32_t guard = sl->t_step_us / 3u;
    if (guard < blank_us + SL_EARLY_DEMAG_MARGIN_US) {
        guard = blank_us + SL_EARLY_DEMAG_MARGIN_US;
    }
    uint32_t max_guard = (sl->t_step_us * 2u) / 3u;
    if (guard > max_guard) {
        guard = max_guard;
    }
    return guard;
}

static bool handle_unarmed_early_zcd(esc_sl_t *sl, uint32_t elapsed, uint32_t blank_us,
                                     uint32_t now_us, uint32_t *out_alarm_us)
{
    if (sl->zcd_early_pulled) {
        return false;
    }
    if (elapsed < compute_early_guard_us(sl, blank_us)) {
        return false;
    }

    if (sl->state == ESC_SL_RAMP && sl->t_step_us <= sl->par.ramp_end_us) {
        /* Unloaded rotor leading in open-loop ramp: pull stator forward (~20 deg earlier)
         * without faking zcd_detected or zcd_lock_streak so true edges appear on next steps. */
        sl->zcd_early_pulled = true;
        sl->zcd_lock_streak  = 0u;
        sl->last_zcd_us      = 0u;
        sl->prev2_zcd_us     = 0u;
        uint32_t pull_us = (sl->t_step_us * 2u) / 3u;
        if (pull_us > elapsed + SL_EARLY_ALARM_GUARD_US) {
            sl->next_comm_us   = sl->last_comm_us + pull_us;
            sl->comm_scheduled = true;
            *out_alarm_us      = sl->next_comm_us;
            return true;
        }
        return false;
    }

    if (sl->state == ESC_SL_CLOSED) {
        /* Rotor already crossed before blanking in CLOSED_LOOP (asymmetric offset or fast accel):
         * advance stator to 0.75 * t_step instead of waiting 1.5x late (prevents positive-feedback
         * runaway stall!). Keep zcd_detected=false so on_comm_timer still counts miss -> a stuck
         * comparator or stalled motor still trips FAULT_STALL safely. */
        sl->zcd_early_pulled = true;
        uint32_t pull_us = (sl->t_step_us * 3u) / 4u;
        uint32_t target  = sl->last_comm_us + pull_us;
        if ((int32_t)(target - now_us) < (int32_t)SL_EARLY_ALARM_GUARD_US) {
            target = now_us + SL_EARLY_ALARM_GUARD_US;
        }
        sl->next_comm_us   = target;
        sl->comm_scheduled = true;
        *out_alarm_us      = sl->next_comm_us;
        return true;
    }

    return false;
}

static uint32_t compute_comm_delay_from_zcd(const esc_sl_t *sl, uint32_t filter_lag_us)
{
    uint32_t adv = (sl->par.advance_deg <= 15u) ? (uint32_t)sl->par.advance_deg : 15u;
    uint32_t ideal_delay = (sl->t_step_us * (30u - adv)) / 60u;
    if (ideal_delay > filter_lag_us + 20u) {
        return ideal_delay - filter_lag_us;
    }
    return 20u;
}

void esc_sl_params_default_a2212(esc_sl_params_t *p)
{
    if (p == NULL) {
        return;
    }
    p->pole_pairs      = 7u;     /* A2212 1000KV (12N14P) */
    p->align_duty_pm   = 75u;    /* 7.5% (~2 A alignment on A2212) */
    p->align_ms        = 250u;   /* 250 ms */
    p->ramp_duty_pm    = 90u;    /* 9.0% base duty (Lean V/f -> ~14.1% @ 1020 RPM; CCM+DCM safe) */
    p->ramp_start_us   = 13000u; /* 13 ms/step (~110 RPM; 0.72 s startup, zero step-2 OCP) */
    p->ramp_end_us     = 1400u;  /* 1.4 ms/step (~1020 RPM -> strong BEMF) */
    p->ramp_accel_pm   = 975u;   /* Gentle geometric ramp 0.975 */
    p->blanking_pct    = 10u;    /* 10% demag blanking (capped at 120 us) */
    p->zcd_filter      = 2u;     /* 2 PWM-ON ZCD samples (auto-1 above ~5100 RPM) */
    p->advance_deg     = 10u;    /* Bench-tuned 10 deg (cancels 10nF RC + LM339 + L lag; 20x lock!) */
    p->min_duty_pm     = 80u;    /* 8.0% min closed-loop duty */
    p->slew_pm_per_sec = 200u;   /* 20%/s gentle throttle slew (1 permille / 5 ms tick) */
    p->pi_kp_milli     = 28u;    /* IMC-tuned Kp = 0.028 permille/RPM (lambda=0.25s) */
    p->pi_ki_milli     = 145u;   /* IMC-tuned Ki = 0.145 permille/(RPM*s) */
}

int esc_sl_params_validate(const esc_sl_params_t *p)
{
    if (p == NULL) {
        return -1;
    }
    if (p->pole_pairs < 1u || p->pole_pairs > 24u) {
        return -1;
    }
    if (p->align_duty_pm < 30u || p->align_duty_pm > 350u) {
        return -1;
    }
    if (p->align_ms < 50u || p->align_ms > 2000u) {
        return -1;
    }
    if (p->ramp_duty_pm < 50u || p->ramp_duty_pm > 400u) {
        return -1;
    }
    if (p->ramp_start_us < 2000u || p->ramp_start_us > 50000u) {
        return -1;
    }
    if (p->ramp_end_us < 400u || p->ramp_end_us >= p->ramp_start_us) {
        return -1;
    }
    if (p->ramp_accel_pm < 850u || p->ramp_accel_pm > 995u) {
        return -1;
    }
    if (p->blanking_pct < 5u || p->blanking_pct > 40u) {
        return -1;
    }
    if (p->zcd_filter < 1u || p->zcd_filter > 8u) {
        return -1;
    }
    if (p->advance_deg > 15u) {
        return -1;
    }
    if (p->min_duty_pm < 40u || p->min_duty_pm > 300u) {
        return -1;
    }
    if (p->slew_pm_per_sec < 50u || p->slew_pm_per_sec > 5000u) {
        return -1;
    }
    if (p->pi_kp_milli > 5000u || p->pi_ki_milli > 20000u) {
        return -1;
    }
    return 0;
}

void esc_sl_init(esc_sl_t *sl)
{
    if (sl == NULL) {
        return;
    }
    esc_sl_params_default_a2212(&sl->par);
    sl->dir             = 0u;
    sl->zcd_lock_streak = 0u;
    sl->zcd_miss_streak = 0u;
    esc_sl_stop(sl);
    sl->stall_fault = false;
}

void esc_sl_stop(esc_sl_t *sl)
{
    if (sl == NULL) {
        return;
    }
    sl->state           = ESC_SL_IDLE;
    sl->step_idx        = 0u;
    sl->pi_mode         = false;
    sl->target_duty_pm  = 0u;
    sl->active_duty_pm  = 0u;
    sl->target_rpm      = 0u;
    sl->last_comm_us    = 0u;
    sl->last_zcd_us     = 0u;
    sl->prev2_zcd_us    = 0u;
    sl->t_step_us       = sl->par.ramp_start_us;
    sl->t_step_filt_us  = sl->par.ramp_start_us;
    sl->next_comm_us    = 0u;
    sl->comm_scheduled  = false;
    sl->zcd_armed       = false;
    sl->zcd_detected    = false;
    sl->zcd_early_pulled = false;
    sl->zcd_hit_cnt     = 0u;
    /* Preserve zcd_lock_streak & zcd_miss_streak across stop/stall for post-fault diagnostics;
     * they are reset cleanly on enter_align() when starting a new run. */
    sl->ramp_step_cnt   = 0u;
    sl->pi_integrator   = 0;
}

static void enter_align(esc_sl_t *sl, uint8_t dir, uint16_t max_duty_pm, uint32_t now_us)
{
    uint16_t align_duty = (sl->par.align_duty_pm <= max_duty_pm)
                              ? sl->par.align_duty_pm
                              : max_duty_pm;
    sl->state           = ESC_SL_ALIGN;
    sl->step_idx        = 0u;
    sl->dir             = (dir != 0u) ? 1u : 0u;
    sl->active_duty_pm  = align_duty;
    sl->last_comm_us    = now_us;
    sl->last_zcd_us     = 0u;
    sl->prev2_zcd_us    = 0u;
    sl->t_step_us       = sl->par.ramp_start_us;
    sl->t_step_filt_us  = sl->par.ramp_start_us;
    sl->next_comm_us    = now_us + (uint32_t)sl->par.align_ms * 1000u;
    sl->comm_scheduled  = true;
    sl->zcd_armed       = false;
    sl->zcd_detected    = false;
    sl->zcd_early_pulled = false;
    sl->zcd_hit_cnt     = 0u;
    sl->zcd_lock_streak = 0u;
    sl->zcd_miss_streak = 0u;
    sl->ramp_step_cnt   = 0u;
    sl->pi_integrator   = (int32_t)sl->par.ramp_duty_pm * 1000;
    sl->stall_fault     = false;
}

int esc_sl_start_duty(esc_sl_t *sl, uint16_t duty_pm, uint8_t dir,
                      uint16_t max_duty_pm, uint32_t now_us)
{
    if (sl == NULL) {
        return -1;
    }
    if (duty_pm == 0u) {
        esc_sl_stop(sl);
        return 0;
    }
    if (duty_pm < sl->par.min_duty_pm || duty_pm > max_duty_pm || duty_pm > ESC_ABS_MAX_DUTY_PM) {
        return -1;
    }

    uint8_t norm_dir = (dir != 0u) ? 1u : 0u;
    if (sl->state == ESC_SL_IDLE) {
        sl->pi_mode        = false;
        sl->target_duty_pm = duty_pm;
        sl->target_rpm     = 0u;
        enter_align(sl, norm_dir, max_duty_pm, now_us);
        return 0;
    }

    /* Never reverse direction while spinning without explicit STOP */
    if (norm_dir != sl->dir) {
        return -1;
    }
    sl->pi_mode        = false;
    sl->target_duty_pm = duty_pm;
    sl->target_rpm     = 0u;
    return 0;
}

int esc_sl_start_rpm(esc_sl_t *sl, uint32_t target_rpm, uint8_t dir,
                     uint16_t max_duty_pm, uint32_t now_us)
{
    if (sl == NULL) {
        return -1;
    }
    if (target_rpm == 0u) {
        esc_sl_stop(sl);
        return 0;
    }
    if (target_rpm < 500u || target_rpm > 15000u) {
        return -1;
    }

    uint8_t norm_dir = (dir != 0u) ? 1u : 0u;
    if (sl->state == ESC_SL_IDLE) {
        sl->pi_mode        = true;
        sl->target_rpm     = target_rpm;
        sl->target_duty_pm = sl->par.ramp_duty_pm;
        enter_align(sl, norm_dir, max_duty_pm, now_us);
        return 0;
    }

    if (norm_dir != sl->dir) {
        return -1;
    }
    /* Bumpless transfer from Duty Throttle -> Speed PI */
    if (!sl->pi_mode) {
        sl->pi_integrator = (int32_t)sl->active_duty_pm * 1000;
    }
    sl->pi_mode    = true;
    sl->target_rpm = target_rpm;
    return 0;
}

void esc_sl_get_step_info(uint8_t step_idx, uint8_t dir, esc_sl_step_info_t *out)
{
    if (out == NULL) {
        return;
    }
    uint8_t s = (uint8_t)(step_idx % 6u);
    out->hi_phase    = k_sl_table[s][0];
    out->lo_phase    = k_sl_table[s][1];
    out->float_phase = k_sl_table[s][2];
    /* CW: even steps (0,2,4) watch falling (0), odd steps (1,3,5) watch rising (1).
     * CCW reverses BEMF slope on every step. */
    uint8_t cw_level = (uint8_t)(s & 1u);
    out->expected_zcd_level = (dir == 0u) ? cw_level : (uint8_t)(cw_level ^ 1u);
}

bool esc_sl_on_zcd_sample(esc_sl_t *sl, uint8_t zcd_mask, uint32_t now_us, uint32_t *out_alarm_us)
{
    if (sl == NULL || out_alarm_us == NULL) {
        return false;
    }
    if (sl->state != ESC_SL_RAMP && sl->state != ESC_SL_CLOSED) {
        return false;
    }
    if (sl->zcd_detected) {
        return false;
    }

    uint32_t elapsed = now_us - sl->last_comm_us;
    uint32_t blank   = compute_blanking_us(sl);
    if (elapsed < blank) {
        return false;
    }

    esc_sl_step_info_t info;
    esc_sl_get_step_info(sl->step_idx, sl->dir, &info);
    uint8_t level = (uint8_t)((zcd_mask >> info.float_phase) & 1u);

    if (level != info.expected_zcd_level) {
        sl->zcd_armed   = true;
        sl->zcd_hit_cnt = 0u;
        return false;
    }

    /* Strictly require observing pre-crossing polarity BEFORE crossing (true edge only).
     * If level stays == expected well past demag without ever arming, trigger demag-safe
     * early phase recovery without faking zcd_detected or zcd_lock_streak. */
    if (!sl->zcd_armed) {
        return handle_unarmed_early_zcd(sl, elapsed, blank, now_us, out_alarm_us);
    }

    uint8_t eff_filt = effective_zcd_filter(sl);
    sl->zcd_hit_cnt++;
    if (sl->zcd_hit_cnt < eff_filt) {
        return false;
    }

    /* Valid Zero-Crossing confirmed! */
    sl->zcd_detected    = true;
    sl->zcd_miss_streak = 0u;
    if (sl->zcd_lock_streak < 60000u) {
        sl->zcd_lock_streak++;
    }

    /* Unbiased midpoint timestamp of true zero-crossing between last pre-crossing sample
     * and first post-crossing sample: (eff_filt - 0.5) * 50 us before now_us. */
    uint32_t filter_lag_us = (uint32_t)eff_filt * SL_PWM_SAMPLE_US - (SL_PWM_SAMPLE_US / 2u);
    if (filter_lag_us > elapsed) {
        filter_lag_us = elapsed;
    }
    uint32_t zcd_est_us = now_us - filter_lag_us;
    if (zcd_est_us == 0u) {
        zcd_est_us = 1u; /* Reserve 0u as "invalid/unset" sentinel across 32-bit wrap */
    }

    /* Offset-cancelling 60-deg step period measurement:
     * Prefer the 2-step (120-deg same-slope: falling->falling or rising->rising) interval
     * so DC LM339 offset, divider bias, and rising/falling asymmetry cancel 100%. */
    uint32_t meas_step = 0u;
    if (sl->prev2_zcd_us != 0u) {
        uint32_t span2 = zcd_est_us - sl->prev2_zcd_us;
        meas_step      = (span2 + 1u) / 2u;
    } else if (sl->last_zcd_us != 0u) {
        meas_step = zcd_est_us - sl->last_zcd_us;
    } else {
        meas_step = (zcd_est_us - sl->last_comm_us) * 2u;
    }
    sl->prev2_zcd_us = sl->last_zcd_us;
    sl->last_zcd_us  = zcd_est_us;

    if (sl->state == ESC_SL_RAMP) {
        /* Hand over smoothly from RAMP to CLOSED_LOOP once BEMF is strong and true-edge locked */
        bool speed_ready = (sl->t_step_us <= (sl->par.ramp_end_us * 3u) / 2u);
        bool locked = (sl->zcd_lock_streak >= SL_ZCD_LOCK_HANDOVER) ||
                      (sl->t_step_us <= sl->par.ramp_end_us && sl->zcd_lock_streak >= 3u);
        if (speed_ready && locked) {
            sl->state = ESC_SL_CLOSED;
            /* Clamp handover meas_step within +-25% of ramp t_step_us and blend gently (1/4 weight)
             * so a single asymmetric step never shocks commutation timing at handover. */
            uint32_t lo_h = (sl->t_step_us * 3u) / 4u;
            uint32_t hi_h = (sl->t_step_us * 5u) / 4u;
            if (meas_step < lo_h) {
                meas_step = lo_h;
            } else if (meas_step > hi_h) {
                meas_step = hi_h;
            }
            sl->t_step_us      = (3u * sl->t_step_us + meas_step + 2u) / 4u;
            sl->t_step_filt_us = sl->t_step_us;
            if (sl->pi_mode) {
                sl->pi_integrator = (int32_t)sl->active_duty_pm * 1000;
            }
            uint32_t delay     = compute_comm_delay_from_zcd(sl, filter_lag_us);
            sl->next_comm_us   = now_us + delay;
            sl->comm_scheduled = true;
            *out_alarm_us      = sl->next_comm_us;
            return true;
        }
        return false;
    }

    /* ESC_SL_CLOSED: outlier-clamped IIR step estimator + 30-deg commutation scheduling */
    uint32_t lo_bound = sl->t_step_us / 2u;
    uint32_t hi_bound = sl->t_step_us * 2u;
    if (meas_step < lo_bound) {
        meas_step = lo_bound;
    } else if (meas_step > hi_bound) {
        meas_step = hi_bound;
    }
    uint32_t filt_step = (3u * sl->t_step_us + meas_step + 2u) / 4u;
    if (filt_step < SL_MIN_STEP_US) {
        filt_step = SL_MIN_STEP_US;
    } else if (filt_step > SL_MAX_STEP_US) {
        filt_step = SL_MAX_STEP_US;
    }
    sl->t_step_us = filt_step;
    if (sl->t_step_filt_us == 0u) {
        sl->t_step_filt_us = filt_step;
    } else {
        sl->t_step_filt_us = (3u * sl->t_step_filt_us + filt_step + 2u) / 4u;
    }

    uint32_t delay     = compute_comm_delay_from_zcd(sl, filter_lag_us);
    sl->next_comm_us   = now_us + delay;
    sl->comm_scheduled = true;
    *out_alarm_us      = sl->next_comm_us;
    return true;
}

bool esc_sl_on_comm_timer(esc_sl_t *sl, uint32_t now_us, bool *out_set_alarm, uint32_t *out_alarm_us)
{
    if (sl == NULL || out_set_alarm == NULL || out_alarm_us == NULL) {
        return false;
    }
    *out_set_alarm = false;
    *out_alarm_us  = 0u;

    if (sl->state == ESC_SL_IDLE) {
        return false;
    }

    if (sl->state == ESC_SL_ALIGN) {
        /* Alignment complete -> begin geometric open-loop ramp at step 1 */
        sl->state          = ESC_SL_RAMP;
        sl->step_idx       = advance_step(sl->step_idx, sl->dir);
        sl->active_duty_pm = sl->par.ramp_duty_pm;
        sl->t_step_us      = sl->par.ramp_start_us;
        sl->t_step_filt_us = sl->par.ramp_start_us;
        sl->last_comm_us     = now_us;
        sl->last_zcd_us      = 0u;
        sl->prev2_zcd_us     = 0u;
        sl->zcd_armed        = false;
        sl->zcd_detected     = false;
        sl->zcd_early_pulled = false;
        sl->zcd_hit_cnt      = 0u;
        sl->zcd_lock_streak = 0u;
        sl->zcd_miss_streak = 0u;
        sl->ramp_step_cnt  = 0u;

        sl->next_comm_us   = now_us + sl->t_step_us;
        sl->comm_scheduled = true;
        *out_set_alarm     = true;
        *out_alarm_us      = sl->next_comm_us;
        return true;
    }

    if (sl->state == ESC_SL_RAMP) {
        if (!sl->zcd_detected) {
            sl->zcd_lock_streak = 0u;
            sl->last_zcd_us     = 0u;
            sl->prev2_zcd_us    = 0u;
        }
        sl->step_idx         = advance_step(sl->step_idx, sl->dir);
        sl->last_comm_us     = now_us;
        sl->zcd_armed        = false;
        sl->zcd_detected     = false;
        sl->zcd_early_pulled = false;
        sl->zcd_hit_cnt      = 0u;
        sl->ramp_step_cnt++;

        if (sl->t_step_us > sl->par.ramp_end_us) {
            uint32_t next_t = (sl->t_step_us * (uint32_t)sl->par.ramp_accel_pm) / 1000u;
            if (next_t >= sl->t_step_us) {
                next_t = sl->t_step_us - 1u;
            }
            if (next_t < sl->par.ramp_end_us) {
                next_t = sl->par.ramp_end_us;
            }
            sl->t_step_us      = next_t;
            sl->t_step_filt_us = next_t;
        } else {
            /* Reached ramp_end speed: if rotor never produced ZCD or stayed in ramp too long, stall-protect! */
            sl->zcd_miss_streak++;
            if (sl->zcd_miss_streak >= SL_RAMP_MAX_END_STEPS ||
                sl->ramp_step_cnt >= SL_RAMP_MAX_TOTAL_STEPS) {
                sl->stall_fault    = true;
                sl->state          = ESC_SL_IDLE;
                sl->active_duty_pm = 0u;
                sl->comm_scheduled = false;
                return false;
            }
        }

        /* V/f BEMF feed-forward during open-loop ramp:
         * keeps winding current low (~2 A) at slow start while raising voltage cleanly
         * to overcome BEMF as speed climbs toward 1000+ RPM! */
        uint32_t vf_rpm   = esc_sl_get_rpm(sl);
        uint32_t vf_boost = vf_rpm / SL_VF_RPM_DIV;
        if (vf_boost > SL_VF_MAX_BOOST_PM) {
            vf_boost = SL_VF_MAX_BOOST_PM;
        }
        uint32_t vf_duty = (uint32_t)sl->par.ramp_duty_pm + vf_boost;
        if (vf_duty > ESC_ABS_MAX_DUTY_PM) {
            vf_duty = ESC_ABS_MAX_DUTY_PM;
        }
        sl->active_duty_pm = (uint16_t)vf_duty;

        sl->next_comm_us   = now_us + sl->t_step_us;
        sl->comm_scheduled = true;
        *out_set_alarm     = true;
        *out_alarm_us      = sl->next_comm_us;
        return true;
    }

    /* ESC_SL_CLOSED: commutate to next step and set safety fallback timeout */
    if (!sl->zcd_detected) {
        /* Shift 1-step ZCD into prev2 slot (preserves exact 120-deg same-slope span across
         * a single missed step, while 2 consecutive misses clear both sentinels to 0). */
        sl->prev2_zcd_us    = sl->last_zcd_us;
        sl->last_zcd_us     = 0u;
        sl->zcd_lock_streak = 0u;
        sl->zcd_miss_streak++;
        /* If 2+ consecutive steps crossed early, rotor is accelerating faster than t_step_us */
        if (sl->zcd_early_pulled && sl->zcd_miss_streak >= 2u && sl->t_step_us > SL_MIN_STEP_US + 20u) {
            sl->t_step_us      = (sl->t_step_us * 15u) / 16u;
            sl->t_step_filt_us = (3u * sl->t_step_filt_us + sl->t_step_us + 2u) / 4u;
        }
        if (sl->zcd_miss_streak >= SL_MAX_MISSED_ZCD) {
            sl->stall_fault    = true;
            sl->state          = ESC_SL_IDLE;
            sl->active_duty_pm = 0u;
            sl->comm_scheduled = false;
            return false;
        }
    }

    sl->step_idx         = advance_step(sl->step_idx, sl->dir);
    sl->last_comm_us     = now_us;
    sl->zcd_armed        = false;
    sl->zcd_detected     = false;
    sl->zcd_early_pulled = false;
    sl->zcd_hit_cnt      = 0u;

    /* Program a 1.5x fallback alarm so asymmetric comparator offsets or sudden load drops
     * still catch late ZCDs cleanly without prematurely timing out. */
    uint32_t fallback_us = (sl->t_step_us * 3u) / 2u;
    if (fallback_us < 300u) {
        fallback_us = 300u;
    }
    sl->next_comm_us   = now_us + fallback_us;
    sl->comm_scheduled = true;
    *out_set_alarm     = true;
    *out_alarm_us      = sl->next_comm_us;
    return true;
}

void esc_sl_tick_ms(esc_sl_t *sl, uint32_t now_us, uint32_t dt_ms, uint16_t max_duty_pm)
{
    if (sl == NULL || sl->state == ESC_SL_IDLE) {
        return;
    }

    uint16_t eff_max = (max_duty_pm <= ESC_ABS_MAX_DUTY_PM)
                           ? max_duty_pm
                           : (uint16_t)ESC_ABS_MAX_DUTY_PM;

    /* Enforce duty cap during ALIGN & RAMP as well */
    if (sl->state == ESC_SL_ALIGN || sl->state == ESC_SL_RAMP) {
        if (sl->active_duty_pm > eff_max) {
            sl->active_duty_pm = eff_max;
        }
        return;
    }

    /* ESC_SL_CLOSED stall watchdog: no commutation for > max(4 * t_step, 25 ms) */
    uint32_t stall_limit_us = sl->t_step_us * 4u;
    if (stall_limit_us < 25000u) {
        stall_limit_us = 25000u;
    }
    if ((uint32_t)(now_us - sl->last_comm_us) > stall_limit_us) {
        sl->stall_fault    = true;
        sl->state          = ESC_SL_IDLE;
        sl->active_duty_pm = 0u;
        sl->comm_scheduled = false;
        return;
    }

    uint16_t min_d = (sl->par.min_duty_pm <= eff_max) ? sl->par.min_duty_pm : eff_max;
    uint16_t desired_duty = min_d;

    if (!sl->pi_mode) {
        desired_duty = sl->target_duty_pm;
    } else {
        int32_t cur_rpm = (int32_t)esc_sl_get_rpm(sl);
        int32_t err     = (int32_t)sl->target_rpm - cur_rpm;

        int64_t p_milli  = (int64_t)err * (int64_t)sl->par.pi_kp_milli;
        int64_t di_milli = ((int64_t)err * (int64_t)sl->par.pi_ki_milli * (int64_t)dt_ms) / 1000LL;

        int64_t min_i    = (int64_t)min_d * 1000LL;
        int64_t max_i    = (int64_t)eff_max * 1000LL;
        int64_t raw_out  = p_milli + (int64_t)sl->pi_integrator;

        /* Conditional anti-windup: only integrate when not pushing deeper into saturation */
        bool sat_hi = (raw_out >= max_i) && (err > 0);
        bool sat_lo = (raw_out <= min_i) && (err < 0);
        if (!sat_hi && !sat_lo) {
            int64_t next_i = (int64_t)sl->pi_integrator + di_milli;
            if (next_i < min_i) {
                next_i = min_i;
            } else if (next_i > max_i) {
                next_i = max_i;
            }
            sl->pi_integrator = (int32_t)next_i;
        }

        int64_t out_pm = (p_milli + (int64_t)sl->pi_integrator + 500LL) / 1000LL;
        if (out_pm < (int64_t)min_d) {
            out_pm = (int64_t)min_d;
        } else if (out_pm > (int64_t)eff_max) {
            out_pm = (int64_t)eff_max;
        }
        desired_duty = (uint16_t)out_pm;
    }

    if (desired_duty < min_d) {
        desired_duty = min_d;
    } else if (desired_duty > eff_max) {
        desired_duty = eff_max;
    }

    /* Smooth slew-rate limiter so throttle jumps never desync rotor or spike bus current */
    uint32_t max_step = ((uint32_t)sl->par.slew_pm_per_sec * dt_ms + 999u) / 1000u;
    if (max_step == 0u) {
        max_step = 1u;
    }
    if (desired_duty > sl->active_duty_pm) {
        uint32_t diff = (uint32_t)(desired_duty - sl->active_duty_pm);
        sl->active_duty_pm = (uint16_t)(sl->active_duty_pm + ((diff > max_step) ? max_step : diff));
    } else if (desired_duty < sl->active_duty_pm) {
        uint32_t diff = (uint32_t)(sl->active_duty_pm - desired_duty);
        sl->active_duty_pm = (uint16_t)(sl->active_duty_pm - ((diff > max_step) ? max_step : diff));
    }
}

uint32_t esc_sl_get_erpm(const esc_sl_t *sl)
{
    if (sl == NULL || sl->state == ESC_SL_IDLE || sl->state == ESC_SL_ALIGN || sl->t_step_us == 0u) {
        return 0u;
    }
    uint32_t step_us = (sl->state == ESC_SL_CLOSED && sl->t_step_filt_us > 0u)
                           ? sl->t_step_filt_us
                           : sl->t_step_us;
    /* 6 steps per electrical revolution -> eRPM = 60,000,000 / (6 * step_us) = 10,000,000 / step_us */
    return (10000000u + (step_us / 2u)) / step_us;
}

uint32_t esc_sl_get_rpm(const esc_sl_t *sl)
{
    if (sl == NULL || sl->par.pole_pairs == 0u) {
        return 0u;
    }
    uint32_t erpm = esc_sl_get_erpm(sl);
    return (erpm + (uint32_t)(sl->par.pole_pairs / 2u)) / (uint32_t)sl->par.pole_pairs;
}
