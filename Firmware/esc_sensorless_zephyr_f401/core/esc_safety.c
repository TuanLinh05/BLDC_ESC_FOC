#include "esc_safety.h"

#include <stddef.h>

/* Standard 6-step BLDC commutation table: {HI phase, LO phase} (guaranteed hi != lo) */
static const uint8_t k_step6_table[6][2] = {
    {ESC_PHASE_U, ESC_PHASE_V},
    {ESC_PHASE_U, ESC_PHASE_W},
    {ESC_PHASE_V, ESC_PHASE_W},
    {ESC_PHASE_V, ESC_PHASE_U},
    {ESC_PHASE_W, ESC_PHASE_U},
    {ESC_PHASE_W, ESC_PHASE_V},
};

static uint32_t abs_i32(int32_t v)
{
    return (v < 0) ? (uint32_t)(-v) : (uint32_t)v;
}

static void clear_active_outputs(esc_safety_t *sm)
{
    for (uint8_t i = 0u; i < ESC_PHASE_COUNT; ++i) {
        sm->static_phase[i] = ESC_DRIVE_OFF;
    }
    sm->pwm_phase_mask    = 0u;
    sm->pwm_duty_permille = 0u;
    sm->pulse_active      = false;
    sm->pulse_rem_ms      = 0u;
    sm->step6_elapsed_ms  = 0u;
    sm->ocp_total_cnt     = 0u;
    sm->ocp_phase_cnt     = 0u;
    esc_sl_stop(&sm->sl);
}

static void latch_fault(esc_safety_t *sm, uint32_t fault_bit)
{
    clear_active_outputs(sm);
    sm->fault_mask |= fault_bit;
    sm->mode        = ESC_MODE_FAULT;
}

static bool is_power_active(esc_mode_t mode)
{
    return (mode == ESC_MODE_STATIC ||
            mode == ESC_MODE_PWM ||
            mode == ESC_MODE_STEP6 ||
            mode == ESC_MODE_SENSORLESS);
}

/* Immediate (non-debounced) safety pre-check used before starting power or clearing faults */
static uint32_t check_meas_faults_immediate(const esc_safety_t *sm, const esc_meas_t *meas,
                                            bool check_uvp)
{
    if (meas == NULL) {
        return ESC_FAULT_NONE;
    }

    uint32_t faults = ESC_FAULT_NONE;
    if (abs_i32(meas->i_total_ma) > sm->limits.imax_ma) {
        faults |= ESC_FAULT_OCP_TOTAL;
    }
    for (uint8_t ph = 0u; ph < ESC_PHASE_COUNT; ++ph) {
        if (abs_i32(meas->i_phase_ma[ph]) > sm->limits.imax_ma) {
            faults |= ESC_FAULT_OCP_PHASE;
        }
    }
    if (meas->v_bus_mv > sm->limits.vmax_mv) {
        faults |= ESC_FAULT_OVP;
    }
    if (check_uvp && meas->v_bus_mv < sm->limits.vmin_mv) {
        faults |= ESC_FAULT_UVP;
    }
    return faults;
}

/* Runtime 2-tier OCP + instant OVP/UVP check:
 * - Tier 1 (Hard Short): >= max(2.5 * I_max, 18 A) trips immediately in 1 single sample.
 * - Tier 2 (Continuous OCP): > I_max trips after ESC_OCP_DEBOUNCE_TICKS consecutive ticks. */
static uint32_t check_meas_faults_runtime(esc_safety_t *sm, const esc_meas_t *meas, bool check_uvp)
{
    if (meas == NULL) {
        return ESC_FAULT_NONE;
    }

    uint32_t faults = ESC_FAULT_NONE;
    uint32_t hard_short_ma = (sm->limits.imax_ma * 5u) / 2u;
    if (hard_short_ma < ESC_HARD_SHORT_MIN_MA) {
        hard_short_ma = ESC_HARD_SHORT_MIN_MA;
    }

    uint32_t abs_tot = abs_i32(meas->i_total_ma);
    if (abs_tot >= hard_short_ma) {
        faults |= ESC_FAULT_OCP_TOTAL;
    } else if (abs_tot > sm->limits.imax_ma) {
        if (sm->ocp_total_cnt < 255u) {
            sm->ocp_total_cnt++;
        }
        if (sm->ocp_total_cnt >= ESC_OCP_DEBOUNCE_TICKS) {
            faults |= ESC_FAULT_OCP_TOTAL;
        }
    } else {
        sm->ocp_total_cnt = 0u;
    }

    uint32_t max_ph = 0u;
    for (uint8_t ph = 0u; ph < ESC_PHASE_COUNT; ++ph) {
        uint32_t ap = abs_i32(meas->i_phase_ma[ph]);
        if (ap > max_ph) {
            max_ph = ap;
        }
    }
    if (max_ph >= hard_short_ma) {
        faults |= ESC_FAULT_OCP_PHASE;
    } else if (max_ph > sm->limits.imax_ma) {
        if (sm->ocp_phase_cnt < 255u) {
            sm->ocp_phase_cnt++;
        }
        if (sm->ocp_phase_cnt >= ESC_OCP_DEBOUNCE_TICKS) {
            faults |= ESC_FAULT_OCP_PHASE;
        }
    } else {
        sm->ocp_phase_cnt = 0u;
    }

    if (meas->v_bus_mv > sm->limits.vmax_mv) {
        faults |= ESC_FAULT_OVP;
    }
    if (check_uvp && meas->v_bus_mv < sm->limits.vmin_mv) {
        faults |= ESC_FAULT_UVP;
    }
    return faults;
}

static bool any_static_phase_on(const esc_safety_t *sm)
{
    for (uint8_t i = 0u; i < ESC_PHASE_COUNT; ++i) {
        if (sm->static_phase[i] != ESC_DRIVE_OFF) {
            return true;
        }
    }
    return false;
}

void esc_safety_init(esc_safety_t *sm, uint32_t now_ms)
{
    if (sm == NULL) {
        return;
    }
    sm->mode                     = ESC_MODE_IDLE;
    sm->fault_mask               = ESC_FAULT_NONE;
    sm->limits.imax_ma           = ESC_DEFAULT_IMAX_MA;
    sm->limits.vmin_mv           = ESC_DEFAULT_VMIN_MV;
    sm->limits.vmax_mv           = ESC_DEFAULT_VMAX_MV;
    sm->limits.max_duty_permille = ESC_DEFAULT_MAX_DUTY_PM;
    sm->limits.hb_timeout_ms     = ESC_DEFAULT_HB_TIMEOUT_MS;

    esc_sl_init(&sm->sl);
    clear_active_outputs(sm);
    sm->pwm_freq_hz     = ESC_PWM_DEFAULT_FREQ_HZ;
    sm->pwm_dt_ns       = ESC_PWM_DEFAULT_DT_NS;
    sm->step6_idx       = 0u;
    sm->step6_dir       = 0u;
    sm->step6_period_ms = 50u;
    sm->last_hb_ms      = now_ms;
    sm->hb_seen         = false;
}

void esc_safety_heartbeat(esc_safety_t *sm, uint32_t now_ms)
{
    if (sm == NULL) {
        return;
    }
    sm->last_hb_ms = now_ms;
    sm->hb_seen    = true;
}

void esc_safety_estop(esc_safety_t *sm)
{
    if (sm == NULL) {
        return;
    }
    clear_active_outputs(sm);
    if (sm->mode != ESC_MODE_FAULT) {
        sm->mode = ESC_MODE_IDLE;
    }
}

int esc_safety_clear_fault(esc_safety_t *sm, const esc_meas_t *meas, uint32_t now_ms)
{
    if (sm == NULL) {
        return -1;
    }
    uint32_t active_faults = check_meas_faults_immediate(sm, meas, false);
    if (active_faults != ESC_FAULT_NONE) {
        sm->fault_mask |= active_faults;
        return -1;
    }

    clear_active_outputs(sm);
    sm->sl.stall_fault = false;
    sm->fault_mask     = ESC_FAULT_NONE;
    sm->mode           = ESC_MODE_IDLE;
    sm->last_hb_ms     = now_ms;
    sm->hb_seen        = true;
    return 0;
}

int esc_safety_set_limits(esc_safety_t *sm, const esc_limits_t *lim)
{
    if (sm == NULL || lim == NULL) {
        return -1;
    }
    if (lim->imax_ma < 200u || lim->imax_ma > 30000u) {
        return -1;
    }
    if (lim->vmin_mv < 4000u || lim->vmax_mv > 17000u || lim->vmin_mv >= lim->vmax_mv) {
        return -1;
    }
    if (lim->max_duty_permille < 50u || lim->max_duty_permille > ESC_ABS_MAX_DUTY_PM) {
        return -1;
    }
    if (lim->hb_timeout_ms < 200u || lim->hb_timeout_ms > 5000u) {
        return -1;
    }

    sm->limits = *lim;
    return 0;
}

int esc_safety_cmd_phase(esc_safety_t *sm, esc_phase_id_t phase, esc_phase_drive_t drive,
                         uint32_t pulse_ms, const esc_meas_t *meas, uint32_t now_ms)
{
    if (sm == NULL || phase >= ESC_PHASE_COUNT) {
        return -1;
    }
    if (drive != ESC_DRIVE_OFF && drive != ESC_DRIVE_HI && drive != ESC_DRIVE_LO) {
        latch_fault(sm, ESC_FAULT_SHOOT_THROUGH_REQ);
        return -1;
    }
    if (sm->mode == ESC_MODE_FAULT) {
        return -1;
    }

    if (drive == ESC_DRIVE_OFF) {
        if (sm->mode != ESC_MODE_STATIC) {
            clear_active_outputs(sm);
            sm->mode = ESC_MODE_IDLE;
            return 0;
        }
        sm->static_phase[phase] = ESC_DRIVE_OFF;
        if (!any_static_phase_on(sm)) {
            clear_active_outputs(sm);
            sm->mode = ESC_MODE_IDLE;
        }
        return 0;
    }

    if (check_meas_faults_immediate(sm, meas, true) != ESC_FAULT_NONE) {
        return -1;
    }

    if (sm->mode != ESC_MODE_STATIC) {
        clear_active_outputs(sm);
    }

    sm->static_phase[phase] = drive;
    sm->mode                = ESC_MODE_STATIC;
    sm->pulse_active        = (pulse_ms > 0u);
    sm->pulse_rem_ms        = pulse_ms;
    sm->last_hb_ms          = now_ms;
    sm->hb_seen             = true;
    return 0;
}

int esc_safety_cmd_pair(esc_safety_t *sm, esc_phase_id_t hi_phase, esc_phase_id_t lo_phase,
                        uint32_t pulse_ms, const esc_meas_t *meas, uint32_t now_ms)
{
    if (sm == NULL || hi_phase >= ESC_PHASE_COUNT || lo_phase >= ESC_PHASE_COUNT) {
        return -1;
    }
    if (hi_phase == lo_phase) {
        latch_fault(sm, ESC_FAULT_SHOOT_THROUGH_REQ);
        return -1;
    }
    if (sm->mode == ESC_MODE_FAULT) {
        return -1;
    }
    if (check_meas_faults_immediate(sm, meas, true) != ESC_FAULT_NONE) {
        return -1;
    }

    clear_active_outputs(sm);
    sm->static_phase[hi_phase] = ESC_DRIVE_HI;
    sm->static_phase[lo_phase] = ESC_DRIVE_LO;
    sm->mode                   = ESC_MODE_STATIC;
    sm->pulse_active           = (pulse_ms > 0u);
    sm->pulse_rem_ms           = pulse_ms;
    sm->last_hb_ms             = now_ms;
    sm->hb_seen                = true;
    return 0;
}

int esc_safety_cmd_pwm(esc_safety_t *sm, uint8_t phase_mask, uint16_t duty_permille,
                       uint32_t freq_hz, uint16_t dt_ns, const esc_meas_t *meas, uint32_t now_ms)
{
    if (sm == NULL || sm->mode == ESC_MODE_FAULT) {
        return -1;
    }

    uint8_t masked = (uint8_t)(phase_mask & 0x07u);
    if (masked == 0u || duty_permille == 0u) {
        clear_active_outputs(sm);
        sm->mode = ESC_MODE_IDLE;
        return 0;
    }

    if (duty_permille > sm->limits.max_duty_permille || duty_permille > ESC_ABS_MAX_DUTY_PM) {
        return -1;
    }
    if (freq_hz < ESC_PWM_MIN_FREQ_HZ || freq_hz > ESC_PWM_MAX_FREQ_HZ) {
        return -1;
    }
    if (dt_ns < ESC_PWM_MIN_DT_NS || dt_ns > ESC_PWM_MAX_DT_NS) {
        return -1;
    }
    if (check_meas_faults_immediate(sm, meas, true) != ESC_FAULT_NONE) {
        return -1;
    }

    clear_active_outputs(sm);
    sm->mode              = ESC_MODE_PWM;
    sm->pwm_phase_mask    = masked;
    sm->pwm_duty_permille = duty_permille;
    sm->pwm_freq_hz       = freq_hz;
    sm->pwm_dt_ns         = dt_ns;
    sm->last_hb_ms        = now_ms;
    sm->hb_seen           = true;
    return 0;
}

int esc_safety_cmd_step6(esc_safety_t *sm, uint16_t duty_permille, uint16_t step_ms,
                         uint8_t dir, const esc_meas_t *meas, uint32_t now_ms)
{
    if (sm == NULL || sm->mode == ESC_MODE_FAULT) {
        return -1;
    }
    if (duty_permille == 0u) {
        clear_active_outputs(sm);
        sm->mode = ESC_MODE_IDLE;
        return 0;
    }
    if (duty_permille > sm->limits.max_duty_permille || duty_permille > ESC_ABS_MAX_DUTY_PM) {
        return -1;
    }
    if (step_ms < ESC_STEP6_MIN_STEP_MS || step_ms > ESC_STEP6_MAX_STEP_MS) {
        return -1;
    }
    if (check_meas_faults_immediate(sm, meas, true) != ESC_FAULT_NONE) {
        return -1;
    }

    clear_active_outputs(sm);
    sm->mode              = ESC_MODE_STEP6;
    sm->pwm_duty_permille = duty_permille;
    sm->pwm_freq_hz       = ESC_PWM_DEFAULT_FREQ_HZ;
    sm->pwm_dt_ns         = ESC_PWM_DEFAULT_DT_NS;
    sm->step6_period_ms   = step_ms;
    sm->step6_dir         = (dir != 0u) ? 1u : 0u;
    sm->step6_elapsed_ms  = 0u;
    sm->last_hb_ms        = now_ms;
    sm->hb_seen           = true;
    return 0;
}

int esc_safety_cmd_sl_duty(esc_safety_t *sm, uint16_t duty_pm, uint8_t dir,
                           const esc_meas_t *meas, uint32_t now_ms, uint32_t now_us)
{
    if (sm == NULL || sm->mode == ESC_MODE_FAULT) {
        return -1;
    }
    if (duty_pm == 0u) {
        clear_active_outputs(sm);
        sm->mode = ESC_MODE_IDLE;
        return 0;
    }
    if (check_meas_faults_immediate(sm, meas, true) != ESC_FAULT_NONE) {
        return -1;
    }
    if (sm->mode != ESC_MODE_SENSORLESS && sm->mode != ESC_MODE_IDLE) {
        clear_active_outputs(sm);
    }

    if (esc_sl_start_duty(&sm->sl, duty_pm, dir, sm->limits.max_duty_permille, now_us) != 0) {
        return -1;
    }
    sm->mode       = ESC_MODE_SENSORLESS;
    sm->last_hb_ms = now_ms;
    sm->hb_seen    = true;
    return 0;
}

int esc_safety_cmd_sl_rpm(esc_safety_t *sm, uint32_t target_rpm, uint8_t dir,
                          const esc_meas_t *meas, uint32_t now_ms, uint32_t now_us)
{
    if (sm == NULL || sm->mode == ESC_MODE_FAULT) {
        return -1;
    }
    if (target_rpm == 0u) {
        clear_active_outputs(sm);
        sm->mode = ESC_MODE_IDLE;
        return 0;
    }
    if (check_meas_faults_immediate(sm, meas, true) != ESC_FAULT_NONE) {
        return -1;
    }
    if (sm->mode != ESC_MODE_SENSORLESS && sm->mode != ESC_MODE_IDLE) {
        clear_active_outputs(sm);
    }

    if (esc_sl_start_rpm(&sm->sl, target_rpm, dir, sm->limits.max_duty_permille, now_us) != 0) {
        return -1;
    }
    sm->mode       = ESC_MODE_SENSORLESS;
    sm->last_hb_ms = now_ms;
    sm->hb_seen    = true;
    return 0;
}

void esc_safety_tick(esc_safety_t *sm, const esc_meas_t *meas,
                     uint32_t now_ms, uint32_t now_us, uint32_t dt_ms)
{
    if (sm == NULL) {
        return;
    }

    bool     active = is_power_active(sm->mode);
    uint32_t faults = check_meas_faults_runtime(sm, meas, active);
    if (faults != ESC_FAULT_NONE) {
        latch_fault(sm, faults);
        return;
    }

    if (!active) {
        return;
    }

    if (sm->hb_seen && (uint32_t)(now_ms - sm->last_hb_ms) > sm->limits.hb_timeout_ms) {
        latch_fault(sm, ESC_FAULT_WATCHDOG);
        return;
    }

    if (sm->mode == ESC_MODE_STATIC && sm->pulse_active) {
        if (dt_ms >= sm->pulse_rem_ms) {
            clear_active_outputs(sm);
            sm->mode = ESC_MODE_IDLE;
            return;
        }
        sm->pulse_rem_ms -= dt_ms;
    }

    if (sm->mode == ESC_MODE_STEP6) {
        uint32_t next_elapsed = (uint32_t)sm->step6_elapsed_ms + dt_ms;
        if (next_elapsed >= (uint32_t)sm->step6_period_ms) {
            sm->step6_elapsed_ms = (uint16_t)(next_elapsed % (uint32_t)sm->step6_period_ms);
            if (sm->step6_dir == 0u) {
                sm->step6_idx = (uint8_t)((sm->step6_idx + 1u) % 6u);
            } else {
                sm->step6_idx = (uint8_t)((sm->step6_idx + 5u) % 6u);
            }
        } else {
            sm->step6_elapsed_ms = (uint16_t)next_elapsed;
        }
    }

    if (sm->mode == ESC_MODE_SENSORLESS) {
        esc_sl_tick_ms(&sm->sl, now_us, dt_ms, sm->limits.max_duty_permille);
        if (sm->sl.stall_fault) {
            latch_fault(sm, ESC_FAULT_STALL);
            return;
        }
    }
}

void esc_safety_get_hw_cmd(const esc_safety_t *sm, esc_hw_cmd_t *out)
{
    if (out == NULL) {
        return;
    }

    out->mode              = ESC_MODE_IDLE;
    out->static_phase[0]   = ESC_DRIVE_OFF;
    out->static_phase[1]   = ESC_DRIVE_OFF;
    out->static_phase[2]   = ESC_DRIVE_OFF;
    out->pwm_phase_mask    = 0u;
    out->pwm_duty_permille = 0u;
    out->pwm_freq_hz       = ESC_PWM_DEFAULT_FREQ_HZ;
    out->pwm_dt_ns         = ESC_PWM_DEFAULT_DT_NS;
    out->step6_idx         = 0u;
    out->step6_hi_phase    = ESC_PHASE_U;
    out->step6_lo_phase    = ESC_PHASE_V;
    out->fet_mask          = 0u;

    if (sm == NULL || sm->mode == ESC_MODE_FAULT || sm->mode == ESC_MODE_IDLE) {
        if (sm != NULL) {
            out->mode = sm->mode;
        }
        return;
    }

    out->mode = sm->mode;
    if (sm->mode == ESC_MODE_STATIC) {
        uint8_t mask = 0u;
        for (uint8_t ph = 0u; ph < ESC_PHASE_COUNT; ++ph) {
            out->static_phase[ph] = sm->static_phase[ph];
            if (sm->static_phase[ph] == ESC_DRIVE_HI) {
                mask |= ESC_FET_BIT_HI(ph);
            } else if (sm->static_phase[ph] == ESC_DRIVE_LO) {
                mask |= ESC_FET_BIT_LO(ph);
            }
        }
        out->fet_mask = mask;
    } else if (sm->mode == ESC_MODE_PWM) {
        out->pwm_phase_mask    = sm->pwm_phase_mask;
        out->pwm_duty_permille = sm->pwm_duty_permille;
        out->pwm_freq_hz       = sm->pwm_freq_hz;
        out->pwm_dt_ns         = sm->pwm_dt_ns;
        uint8_t mask           = 0u;
        for (uint8_t ph = 0u; ph < ESC_PHASE_COUNT; ++ph) {
            if ((sm->pwm_phase_mask & (uint8_t)(1u << ph)) != 0u) {
                mask |= (uint8_t)(ESC_FET_BIT_HI(ph) | ESC_FET_BIT_LO(ph));
            }
        }
        out->fet_mask = mask;
    } else if (sm->mode == ESC_MODE_STEP6) {
        uint8_t idx            = (uint8_t)(sm->step6_idx % 6u);
        uint8_t hi_ph          = k_step6_table[idx][0];
        uint8_t lo_ph          = k_step6_table[idx][1];
        out->step6_idx         = idx;
        out->step6_hi_phase    = hi_ph;
        out->step6_lo_phase    = lo_ph;
        out->pwm_duty_permille = sm->pwm_duty_permille;
        out->pwm_freq_hz       = sm->pwm_freq_hz;
        out->pwm_dt_ns         = sm->pwm_dt_ns;
        out->fet_mask          = (uint8_t)(ESC_FET_BIT_HI(hi_ph) | ESC_FET_BIT_LO(lo_ph));
    } else if (sm->mode == ESC_MODE_SENSORLESS) {
        esc_sl_step_info_t info;
        esc_sl_get_step_info(sm->sl.step_idx, sm->sl.dir, &info);
        out->step6_idx         = (uint8_t)(sm->sl.step_idx % 6u);
        out->step6_hi_phase    = info.hi_phase;
        out->step6_lo_phase    = info.lo_phase;
        out->pwm_duty_permille = sm->sl.active_duty_pm;
        out->pwm_freq_hz       = ESC_PWM_DEFAULT_FREQ_HZ;
        out->pwm_dt_ns         = sm->pwm_dt_ns;
        out->fet_mask          = (sm->sl.state != ESC_SL_IDLE)
                                     ? (uint8_t)(ESC_FET_BIT_HI(info.hi_phase) |
                                                 ESC_FET_BIT_LO(info.lo_phase))
                                     : 0u;
    }
}
