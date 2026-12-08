/*
 * esc_app.c — Zephyr RTOS 3-thread + 16 kHz HW-triggered DMA FOC ISR coordinator (v3.5):
 *   - TIM1 OC4REF -> TIM2 One-Pulse -> ADC1 (0 ns jitter, 0 TIM1_CC ISRs in FOC mode)
 *   - DMA2_Stream0 ISR (16 kHz, Zephyr prio 0 > OTG_FS prio 5): Hard OCP/OVP -> FOC -> SVPWM -> Scope
 *   - esc_ctrl thread (1 kHz MT6701 poll / 200 Hz safety + outer Speed PI, prio 2)
 *   - usb_rx thread (event, prio 4): USB CDC framing + zero-latency bare STOP bypass
 *   - telem_led thread (20-50 Hz, prio 6): Lock-free Scope dump + TEL/FOC telemetry & PC13 LED
 */

#include "esc_app.h"

#include <math.h>
#include <stdio.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>

#include "esc_chime.h"
#include "esc_foc_ctrl.h"
#include "esc_foc_math.h"
#include "esc_foc_scope.h"
#include "esc_nvm.h"
#include "esc_protocol.h"
#include "esc_safety.h"
#include "esc_sensors_math.h"
#include "hw_esc_sensors.h"
#include "hw_flash_nvm.h"
#include "hw_foc_power.h"
#include "hw_mt6701.h"
#include "usb_link.h"

#define FAST_FOC_DT_S       62.5e-6f /* 16.000 kHz Center-Aligned SVPWM (1202 ns hardware BDTR dead-time) */
#define CTRL_LOOP_TICKS     1        /* 2.000 kHz (500 us) MT6701 I2C1 poll @ SYS_CLOCK_TICKS_PER_SEC=2000 */
#define SAFETY_DECIM        10u      /* 2 kHz / 10 = 200 Hz (5.0 ms) safety & outer Speed PI */
#define SAFETY_PERIOD_MS    5u       /* Exact safety & outer Speed PI tick period (ms) */
#define ENC_RETRY_TICKS     200u     /* 200 * 500 us = 100 ms (10 Hz) probe when encoder absent */
#define CAL_ZERO_SAMPLES    64u      /* 64 * 5 ms = 320 ms zero-current average */
#define IWDG_TIMEOUT_MS     8000u    /* >= 5.4 s even at 47 kHz LSI > 4.0 s Sector-5 erase max */

#define PRIO_CTRL           2
#define PRIO_RX             4
#define PRIO_TELEM          6

#define STACK_CTRL_SZ       2560
#define STACK_RX_SZ         1280
#define STACK_TELEM_SZ      2048

typedef struct {
    char line[128];
} app_cmd_msg_t;

typedef struct {
    uint32_t         t_ms;
    esc_safety_t     sm;
    esc_raw_sample_t raw;
    esc_meas_t       meas;
    uint16_t         stream_ms;
} app_telem_snap_t;

K_MSGQ_DEFINE(g_cmd_q, sizeof(app_cmd_msg_t), 20, 4);
K_THREAD_STACK_DEFINE(g_ctrl_stack,  STACK_CTRL_SZ);
K_THREAD_STACK_DEFINE(g_rx_stack,    STACK_RX_SZ);
K_THREAD_STACK_DEFINE(g_telem_stack, STACK_TELEM_SZ);

static struct k_thread  g_ctrl_tcb;
static struct k_thread  g_rx_tcb;
static struct k_thread  g_telem_tcb;

static esc_safety_t      g_sm;
static esc_cal_t         g_cal;
static esc_cal_accum_t   g_cal_acc;
static esc_foc_scope_t   g_scope;
static esc_nvm_backend_t g_nvm_be;
static uint8_t           g_nvm_req      = 0u; /* 0=none, 1=save, 2=load, 3=reset (deferred outside irq_lock) */
static uint16_t          g_stream_ms    = 50u;
static uint32_t          g_last_enc_seq = 0u; /* ISR-only fresh MT6701 I2C sample sequence tracker */
static app_telem_snap_t  g_snap;
static atomic_t          g_estop_fast  = ATOMIC_INIT(0);
static atomic_t          g_dump_req_id = ATOMIC_INIT(0);
K_MUTEX_DEFINE(g_snap_mutex);

static const struct device *const g_wdt_dev = DEVICE_DT_GET(DT_NODELABEL(iwdg));
static int                        g_wdt_ch  = -1;

/* v3.9 Board-wiring phase swap (V <-> W): aligns positive FOC/6-Step rotation (+theta, +pos, +rpm)
 * to physical CCW matching the 3D-printed 0->90->180->270 deg demo dial without touching PCB wires
 * or Stage 1-3 hardware bring-up PHASE/PAIR diagnostics. */
static inline uint8_t swap_vw_ph(uint8_t ph)
{
    return (ph == ESC_PHASE_V) ? ESC_PHASE_W : ((ph == ESC_PHASE_W) ? ESC_PHASE_V : ESC_PHASE_U);
}

/* Active 16 kHz FOC ISR body (separated with noinline so IDLE never triggers lazy FPU stacking!) */
static __attribute__((noinline)) void on_foc_dma_isr_active(const uint16_t raw8[ESC_ADC_NUM_CH],
                                                            uint16_t vdda_mv)
{
    if (hw_esc_sensors_consume_hard_overrun()) {
        hw_foc_power_all_off();
        esc_foc_stop(&g_sm.foc);
        g_sm.mode        = ESC_MODE_FAULT;
        g_sm.fault_mask |= ESC_FAULT_SENSOR;
        return;
    }

    /* Fast single-precision physical conversion matching INA240 (-40 mV/A phase, +40 mV/A total) */
    const float mv_per_lsb = (float)vdda_mv * (1.0f / (float)ESC_ADC_MAX_RAW);
    const float inv_sens   = 1.0f / (float)ESC_CURR_SENS_MV_PER_A;

    float ia   = ((float)g_cal.zero_mv[0] - (float)raw8[ESC_ADC_CH_IU] * mv_per_lsb) * inv_sens;
    float ib   = ((float)g_cal.zero_mv[1] - (float)raw8[ESC_ADC_CH_IV] * mv_per_lsb) * inv_sens;
    float ic   = ((float)g_cal.zero_mv[2] - (float)raw8[ESC_ADC_CH_IW] * mv_per_lsb) * inv_sens;
    float itot = ((float)raw8[ESC_ADC_CH_ITOTAL] * mv_per_lsb - (float)g_cal.zero_mv[3]) * inv_sens;

    /* U_12V (PA4) uses pure 10k/2.4k divider (124/24 = 5.1667).
     * U_U/V/W (PA5..PA7) also see R39/R40/R41 = 10k star to virtual neutral V_N -> AC diff scale 148/24 = 6.1667! */
    const float vbus_scale = mv_per_lsb * ((float)ESC_VDIV_NUM / ((float)ESC_VDIV_DEN * 1000.0f));
    const float vph_scale  = mv_per_lsb * (148.0f / (24.0f * 1000.0f));
    float vb = (float)raw8[ESC_ADC_CH_U12V] * vbus_scale;
    float vu = (float)raw8[ESC_ADC_CH_UU] * vph_scale;
    float vv = (float)raw8[ESC_ADC_CH_UV] * vph_scale;
    float vw = (float)raw8[ESC_ADC_CH_UW] * vph_scale;

    /* Instant 16 kHz (62.5 us) hardware-protective cutoff for hard short (>20 A) or hard OVP (>18 V) */
    float lim_i_cfg = (float)g_sm.limits.imax_ma * 0.0015f;
    float lim_v_cfg = (float)g_sm.limits.vmax_mv * 0.001f + 1.0f;
    const float hard_i_lim = (lim_i_cfg > 20.0f) ? lim_i_cfg : 20.0f;
    const float hard_v_lim = (lim_v_cfg > 18.0f) ? lim_v_cfg : 18.0f;
    if (fabsf(ia) > hard_i_lim || fabsf(ib) > hard_i_lim ||
        fabsf(ic) > hard_i_lim || fabsf(itot) > hard_i_lim || vb > hard_v_lim) {
        hw_foc_power_all_off();
        esc_foc_stop(&g_sm.foc);
        g_sm.mode = ESC_MODE_FAULT;
        if (vb > hard_v_lim) {
            g_sm.fault_mask |= ESC_FAULT_OVP;
        } else {
            g_sm.fault_mask |= (fabsf(itot) > hard_i_lim) ? ESC_FAULT_OCP_TOTAL : ESC_FAULT_OCP_PHASE;
        }
        return;
    }

    hw_mt6701_sample_t enc;
    hw_mt6701_get_latest_isr(&enc);
    bool  enc_fresh = false;
    float enc_age_s = 0.0f;
    if (enc.present) {
        enc_fresh = (enc.seq != g_last_enc_seq);
        if (enc_fresh) {
            g_last_enc_seq   = enc.seq;
            uint32_t age_cyc = hw_esc_sensors_get_cycles() - enc.stamp_cyc;
            /* 55 us nominal 400 kHz I2C register-latch-to-STOP transfer lag + ISR latency */
            enc_age_s = (float)age_cyc * (1.0f / 84.0e6f) + 55.0e-6f;
            if (enc_age_s < 0.0f || enc_age_s > 0.002f) {
                enc_age_s = 55.0e-6f;
            }
        }
    }

    bool  prev_id_hi = (g_sm.foc.state == ESC_FOC_ID_SQUARE) && (g_sm.foc.i_d_ref > 0.05f);
    float ib_foc = ic;
    float ic_foc = ib;
    float vv_foc = vw;
    float vw_foc = vv;
    float du = 0.5f, dv = 0.5f, dw = 0.5f;
    bool alive = esc_foc_fast_step_enc(&g_sm.foc, ia, ib_foc, ic_foc, vb,
                                       vu, vv_foc, vw_foc,
                                       enc.mech_rad, enc.present, enc_fresh, enc_age_s,
                                       FAST_FOC_DT_S, &du, &dv, &dw);
    /* Update TIM1 SVPWM or Sensored 6-Step outputs FIRST (minimal control latency), then Scope. */
    if (alive) {
        if (g_sm.foc.state == ESC_FOC_STEP6_POS) {
            hw_foc_power_set_step6_isr(swap_vw_ph(g_sm.foc.step6_hi_ph),
                                       swap_vw_ph(g_sm.foc.step6_lo_ph),
                                       g_sm.foc.step6_duty);
        } else {
            hw_foc_power_set_svpwm_isr(du, dw, dv);
        }
    } else if (g_sm.foc.state == ESC_FOC_IDLE || g_sm.mode != ESC_MODE_FOC) {
        hw_foc_power_all_off();
    }
    if (g_sm.foc.state == ESC_FOC_ID_SQUARE && !prev_id_hi && g_sm.foc.i_d_ref > 0.05f) {
        esc_foc_scope_notify_step(&g_scope);
    }
    esc_scope_state_t sc_st = g_scope.state;
    if (sc_st == ESC_SCOPE_ARMED || sc_st == ESC_SCOPE_CAPTURING) {
        float sc_rpm_or_idref = (g_sm.foc.state == ESC_FOC_ID_SQUARE)
                                    ? (g_sm.foc.i_d_ref * 1000.0f)
                                    : g_sm.foc.rpm_est;
        esc_foc_scope_push_isr(&g_scope, ia, ib_foc, ic_foc,
                               g_sm.foc.i_d, g_sm.foc.i_q,
                               g_sm.foc.v_d, g_sm.foc.v_q,
                               g_sm.foc.theta_e_rad, vb, sc_rpm_or_idref);
    }
}

/* Fast 16 kHz ISR (DMA2_Stream0 TC, Zephyr prio 0): integer-only guard in IDLE */
static void on_foc_dma_isr(const uint16_t raw8[ESC_ADC_NUM_CH], uint16_t vdda_mv)
{
    if (g_sm.mode != ESC_MODE_FOC || !hw_foc_power_is_foc_active()) {
        return;
    }
    on_foc_dma_isr_active(raw8, vdda_mv);
}

static void init_iwdg(void)
{
    if (!device_is_ready(g_wdt_dev)) {
        return;
    }
    struct wdt_timeout_cfg cfg = {
        .window.min = 0u,
        .window.max = IWDG_TIMEOUT_MS,
        .callback   = NULL,
        .flags      = WDT_FLAG_RESET_SOC,
    };
    g_wdt_ch = wdt_install_timeout(g_wdt_dev, &cfg);
    if (g_wdt_ch >= 0) {
        (void)wdt_setup(g_wdt_dev, WDT_OPT_PAUSE_HALTED_BY_DBG);
    }
}

static void on_cal_zero_req(void *ctx)
{
    ARG_UNUSED(ctx);
    esc_cal_accum_start(&g_cal_acc, CAL_ZERO_SAMPLES);
}

static void on_stream_period_set(void *ctx, uint16_t period_ms)
{
    ARG_UNUSED(ctx);
    g_stream_ms = period_ms;
}

static void app_feed_wdt(void)
{
    if (g_wdt_ch >= 0) {
        (void)wdt_feed(g_wdt_dev, g_wdt_ch);
    }
}

static void pack_nvm_record(esc_nvm_record_t *rec)
{
    memset(rec, 0, sizeof(*rec));
    uint16_t bcode = (g_sm.boot_song_id < 0)
                         ? ESC_NVM_BOOTSONG_MUTE
                         : (uint16_t)((uint8_t)g_sm.boot_song_id + 1u);
    rec->flags = (g_cal.calibrated ? ESC_NVM_FLAG_CAL_VALID : 0u) |
                 (g_sm.foc.ident_done ? ESC_NVM_FLAG_IDENT_RS : 0u) |
                 (g_sm.foc.ident_ls_done ? ESC_NVM_FLAG_IDENT_LS : 0u) |
                 (g_sm.foc.ident_flux_done ? ESC_NVM_FLAG_IDENT_FLUX : 0u) |
                 (g_sm.foc.par.enc_calibrated ? ESC_NVM_FLAG_ENC_CAL : 0u) |
                 (g_sm.foc.par.home_calibrated ? ESC_NVM_FLAG_HOME_CAL : 0u) |
                 (uint16_t)((bcode << ESC_NVM_BOOTSONG_SHIFT) & ESC_NVM_BOOTSONG_MASK);
    for (uint8_t i = 0u; i < 4u; ++i) {
        rec->cal_zero_mv[i] = g_cal.zero_mv[i];
    }
    rec->pole_pairs         = g_sm.foc.par.pole_pairs;
    rec->fly_en             = g_sm.foc.par.flying_start_en ? 1u : 0u;
    rec->delay_comp_en      = g_sm.foc.par.delay_comp_en ? 1u : 0u;
    rec->enc_dir            = g_sm.foc.par.enc_dir;
    rec->rs_ohm             = g_sm.foc.par.rs_ohm;
    rec->ls_h               = g_sm.foc.par.ls_h;
    rec->flux_wb            = g_sm.foc.par.flux_wb;
    rec->obs_dt_frac        = g_sm.foc.par.obs_dt_frac;
    rec->curr_bw_hz         = g_sm.foc.par.curr_bw_hz;
    rec->obs_bw_rads        = g_sm.foc.par.obs_bw_rads;
    rec->iq_max_a           = g_sm.foc.par.iq_max_a;
    rec->spd_kp_a_per_rpm   = g_sm.foc.par.spd_kp_a_per_rpm;
    rec->spd_ki_a_per_rpms  = g_sm.foc.par.spd_ki_a_per_rpms;
    rec->rpm_slew_rate      = g_sm.foc.par.rpm_slew_rate;
    rec->fw_max_id_a        = g_sm.foc.par.fw_max_id_a;
    rec->vbus_regen_start_v = g_sm.foc.par.vbus_regen_start_v;
    rec->vbus_regen_max_v   = g_sm.foc.par.vbus_regen_max_v;
    rec->dob_bw_hz          = g_sm.foc.par.dob_bw_hz;
    rec->rotor_j_kgm2       = g_sm.foc.par.rotor_j_kgm2;
    rec->mod_max            = g_sm.foc.par.mod_max;
    rec->enc_zero_rad       = g_sm.foc.par.enc_zero_rad;
    rec->imax_ma            = g_sm.limits.imax_ma;
    rec->vmin_mv            = g_sm.limits.vmin_mv;
    rec->vmax_mv            = g_sm.limits.vmax_mv;
    rec->max_duty_permille  = g_sm.limits.max_duty_permille;
    rec->pos_kd_milli       = (uint16_t)(g_sm.foc.par.pos_kd_ratio * 1000.0f + 0.5f);
    rec->deadtime_x10000    = (uint16_t)(g_sm.foc.par.deadtime_frac * 10000.0f + 0.5f);
    rec->home_zero_u16      = (uint16_t)((uint32_t)(esc_foc_wrap_2pi(g_sm.foc.par.home_zero_rad) *
                                                    (65536.0f / ESC_FOC_TWO_PI) + 0.5f) & 0xFFFFu);
    rec->h6_kr_ohm          = g_sm.foc.par.h6_kr_ohm;
    rec->pos_kp_rpm_deg     = g_sm.foc.par.pos_kp_rpm_deg;
    rec->pos_ki_mrpm_degs   = (uint16_t)(g_sm.foc.par.pos_ki_rpm_degs * 1000.0f + 0.5f);
    rec->pos_max_rpm        = (uint16_t)(g_sm.foc.par.pos_max_rpm + 0.5f);
}

static bool apply_nvm_record(const esc_nvm_record_t *rec)
{
    if (rec->version < 4u) {
        /* Reject pre-v3.9 layout (pre-CCW V<->W phase swap & old deadtime_frac float) safely! */
        return false;
    }
    esc_foc_params_t par = g_sm.foc.par;
    par.pole_pairs         = rec->pole_pairs;
    par.flying_start_en    = (rec->fly_en != 0u);
    par.delay_comp_en      = (rec->delay_comp_en != 0u);
    par.enc_dir            = (rec->enc_dir < 0) ? -1 : 1;
    par.rs_ohm             = rec->rs_ohm;
    par.ls_h               = rec->ls_h;
    par.flux_wb            = rec->flux_wb;
    par.obs_dt_frac        = rec->obs_dt_frac;
    par.curr_bw_hz         = rec->curr_bw_hz;
    par.obs_bw_rads        = rec->obs_bw_rads;
    par.iq_max_a           = rec->iq_max_a;
    par.spd_kp_a_per_rpm   = rec->spd_kp_a_per_rpm;
    par.spd_ki_a_per_rpms  = rec->spd_ki_a_per_rpms;
    par.rpm_slew_rate      = rec->rpm_slew_rate;
    par.fw_max_id_a        = rec->fw_max_id_a;
    par.vbus_regen_start_v = rec->vbus_regen_start_v;
    par.vbus_regen_max_v   = rec->vbus_regen_max_v;
    par.dob_bw_hz          = rec->dob_bw_hz;
    par.rotor_j_kgm2       = rec->rotor_j_kgm2;
    par.mod_max            = rec->mod_max;
    par.enc_zero_rad       = rec->enc_zero_rad;
    par.enc_calibrated     = ((rec->flags & ESC_NVM_FLAG_ENC_CAL) != 0u);
    par.deadtime_frac      = (float)rec->deadtime_x10000 * 0.0001f;
    par.home_zero_rad      = (float)rec->home_zero_u16 * (ESC_FOC_TWO_PI / 65536.0f);
    par.home_calibrated    = ((rec->flags & ESC_NVM_FLAG_HOME_CAL) != 0u);
    par.h6_kr_ohm          = rec->h6_kr_ohm;
    par.pos_kp_rpm_deg     = rec->pos_kp_rpm_deg;
    par.pos_ki_rpm_degs    = (float)rec->pos_ki_mrpm_degs * 0.001f;
    par.pos_kd_ratio       = (float)rec->pos_kd_milli * 0.001f;
    par.pos_max_rpm        = (float)rec->pos_max_rpm;
    if (esc_foc_params_validate(&par) != 0) {
        return false;
    }
    esc_foc_apply_params(&g_sm.foc, &par);
    g_sm.foc.ident_done      = ((rec->flags & ESC_NVM_FLAG_IDENT_RS) != 0u);
    g_sm.foc.ident_ls_done   = ((rec->flags & ESC_NVM_FLAG_IDENT_LS) != 0u);
    g_sm.foc.ident_flux_done = ((rec->flags & ESC_NVM_FLAG_IDENT_FLUX) != 0u);

    uint16_t bcode = (uint16_t)((rec->flags & ESC_NVM_BOOTSONG_MASK) >> ESC_NVM_BOOTSONG_SHIFT);
    if (bcode == ESC_NVM_BOOTSONG_MUTE) {
        (void)esc_safety_set_boot_song(&g_sm, -1);
    } else if (bcode >= 1u && bcode <= ESC_CHIME_SONG_COUNT) {
        (void)esc_safety_set_boot_song(&g_sm, (int8_t)(bcode - 1u));
    } else {
        (void)esc_safety_set_boot_song(&g_sm, (int8_t)ESC_CHIME_DEFAULT_SONG);
    }

    if ((rec->flags & ESC_NVM_FLAG_CAL_VALID) != 0u) {
        bool cal_ok = true;
        for (uint8_t i = 0u; i < 4u; ++i) {
            if (rec->cal_zero_mv[i] < ESC_CAL_ZERO_MIN_MV || rec->cal_zero_mv[i] > ESC_CAL_ZERO_MAX_MV) {
                cal_ok = false;
            }
        }
        if (cal_ok) {
            for (uint8_t i = 0u; i < 4u; ++i) {
                g_cal.zero_mv[i] = rec->cal_zero_mv[i];
            }
            g_cal.calibrated = true;
        }
    }

    esc_limits_t lim = g_sm.limits;
    lim.imax_ma           = rec->imax_ma;
    lim.vmin_mv           = rec->vmin_mv;
    lim.vmax_mv           = rec->vmax_mv;
    lim.max_duty_permille = rec->max_duty_permille;
    (void)esc_safety_set_limits(&g_sm, &lim);
    return true;
}

static void on_scope_dump_req(void *ctx)
{
    ARG_UNUSED(ctx);
    (void)atomic_inc(&g_dump_req_id);
}

static int on_nvm_save_req(void *ctx, uint32_t *out_seq, uint32_t *out_slot)
{
    ARG_UNUSED(ctx);
    ARG_UNUSED(out_seq);
    ARG_UNUSED(out_slot);
    g_nvm_req = 1u;
    return 1; /* Deferred outside irq_lock */
}

static int on_nvm_load_req(void *ctx, uint32_t *out_seq, uint32_t *out_slot)
{
    ARG_UNUSED(ctx);
    ARG_UNUSED(out_seq);
    ARG_UNUSED(out_slot);
    g_nvm_req = 2u;
    return 1;
}

static int on_nvm_reset_req(void *ctx)
{
    ARG_UNUSED(ctx);
    g_nvm_req = 3u;
    return 1;
}

static void on_get_enc_status(void *ctx, esc_enc_status_t *out)
{
    ARG_UNUSED(ctx);
    hw_mt6701_sample_t s;
    hw_mt6701_get_latest(&s);
    out->present  = s.present;
    out->raw_14b  = s.raw_14b;
    out->mech_rad = s.mech_rad;
}

static void on_get_perf(void *ctx, bool reset, esc_perf_stats_t *out)
{
    ARG_UNUSED(ctx);
    hw_esc_sensors_get_perf(reset, out);
}

/* Zero-volt IDLE-only on-chip benchmark (FOC_PERF,2..5):
 *   mode=2: HYBRID   (Ortega+SMO) + Ref-DT + H6-PR + Scope -> (avg_x10, max_x10, ovr>40us, FLASH->ACR)
 *   mode=3: OBSERVER (Ortega)     + Ref-DT + H6-PR + Scope -> (avg_x10, max_x10, ovr>40us, FLASH->ACR)
 *   mode=4: SMO                   + Ref-DT + H6-PR + Scope -> (avg_x10, max_x10, ovr>40us, FLASH->ACR)
 *   mode=5: Stage breakdown (obs_x10, smo_x10, fast_step_no_scope_x10, scope_x10) */
static bool on_run_perf_bench(void *ctx, uint8_t mode, esc_perf_stats_t *out)
{
    ARG_UNUSED(ctx);
    if (out == NULL || g_sm.mode != ESC_MODE_IDLE || g_sm.foc.state != ESC_FOC_IDLE ||
        hw_foc_power_is_any_active()) {
        return false;
    }

    static esc_foc_t bench_foc;
    esc_foc_init(&bench_foc);
    bench_foc.par.deadtime_frac = 0.012f;
    bench_foc.par.h6_kr_ohm     = 0.70f;
    bench_foc.par.delay_comp_en = true;
    esc_foc_apply_params(&bench_foc, &bench_foc.par);

    const float w_test = 3000.0f * (ESC_FOC_TWO_PI / 60.0f) * 7.0f;
    bench_foc.sensor_mode  = (mode == 3u) ? ESC_FOC_SENSOR_OBSERVER
                           : (mode == 4u) ? ESC_FOC_SENSOR_SMO
                                          : ESC_FOC_SENSOR_HYBRID;
    bench_foc.state        = ESC_FOC_CLOSED_RPM;
    bench_foc.target_rpm   = 3000.0f;
    bench_foc.target_iq_a  = 1.5f;
    bench_foc.dir_sign     = 1;
    bench_foc.hybrid_alpha = 0.5f;
    esc_foc_obs_reset(&bench_foc.obs, 0.25f, w_test, 0.0f, 1.5f);
    esc_foc_smo_reset(&bench_foc.smo, 0.25f, w_test, 0.0f, 1.5f);
    bench_foc.obs.locked     = true;
    bench_foc.obs.lock_ticks = 160u;
    bench_foc.smo.locked     = true;
    bench_foc.smo.lock_ticks = 160u;
    bench_foc.v_alpha_applied = -2.0f;
    bench_foc.v_beta_applied  =  2.0f;

    /* Preserve g_scope metadata & slot 0 cleanly so existing captures are untouched */
    esc_scope_state_t      saved_st    = g_scope.state;
    uint16_t               saved_cnt   = g_scope.count;
    uint8_t                saved_decim = g_scope.decim;
    uint8_t                saved_dcnt  = g_scope.decim_cnt;
    uint8_t                saved_atgt  = g_scope.avg_target;
    uint8_t                saved_adone = g_scope.avg_done;
    esc_foc_scope_sample_t saved_s0    = g_scope.buf[0];

    g_scope.state      = ESC_SCOPE_CAPTURING;
    g_scope.decim      = 1u;
    g_scope.decim_cnt  = 0u;
    g_scope.avg_target = 1u;
    g_scope.avg_done   = 0u;

    uint64_t sum_cyc   = 0ULL;
    uint64_t sum_obs   = 0ULL;
    uint64_t sum_smo   = 0ULL;
    uint64_t sum_step  = 0ULL;
    uint64_t sum_scope = 0ULL;
    uint32_t max_cyc   = 0u;
    uint32_t ovr_cnt   = 0u;
    float    th_sim    = 0.25f;

    for (uint32_t k = 0u; k < 64u; ++k) {
        th_sim = esc_foc_wrap_2pi(th_sim + w_test * FAST_FOC_DT_S);
        float s = 0.0f, c = 1.0f;
        esc_foc_sincos(th_sim, &s, &c);
        float ia = -1.5f * s;
        float ib =  1.5f * (0.5f * s + ESC_FOC_SQRT3_OVER_2 * c);
        float ic = -(ia + ib);
        float du = 0.5f, dv = 0.5f, dw = 0.5f;

        g_scope.state     = ESC_SCOPE_CAPTURING;
        g_scope.count     = 0u;
        g_scope.decim_cnt = 0u;

        unsigned int key = irq_lock();
        if (mode == 5u) {
            uint32_t t0 = hw_esc_sensors_get_cycles();
            esc_foc_obs_update(&bench_foc.obs, bench_foc.v_alpha_applied, bench_foc.v_beta_applied,
                               bench_foc.i_alpha, bench_foc.i_beta, FAST_FOC_DT_S);
            uint32_t t1 = hw_esc_sensors_get_cycles();
            esc_foc_smo_update(&bench_foc.smo, bench_foc.v_alpha_applied, bench_foc.v_beta_applied,
                               bench_foc.i_alpha, bench_foc.i_beta, FAST_FOC_DT_S);
            uint32_t t2 = hw_esc_sensors_get_cycles();
            (void)esc_foc_fast_step_vph(&bench_foc, ia, ib, ic, 12.0f,
                                        6.0f, 6.0f, 6.0f,
                                        0.0f, false, FAST_FOC_DT_S,
                                        &du, &dv, &dw);
            uint32_t t3 = hw_esc_sensors_get_cycles();
            esc_foc_scope_push_isr(&g_scope, ia, ib, ic,
                                   bench_foc.i_d, bench_foc.i_q,
                                   bench_foc.v_d, bench_foc.v_q,
                                   bench_foc.theta_e_rad, 12.0f, bench_foc.rpm_est);
            uint32_t t4 = hw_esc_sensors_get_cycles();
            irq_unlock(key);
            sum_obs   += (uint64_t)(t1 - t0);
            sum_smo   += (uint64_t)(t2 - t1);
            sum_step  += (uint64_t)(t3 - t2);
            sum_scope += (uint64_t)(t4 - t3);
        } else {
            uint32_t t0 = hw_esc_sensors_get_cycles();
            (void)esc_foc_fast_step_vph(&bench_foc, ia, ib, ic, 12.0f,
                                        6.0f, 6.0f, 6.0f,
                                        0.0f, false, FAST_FOC_DT_S,
                                        &du, &dv, &dw);
            esc_foc_scope_push_isr(&g_scope, ia, ib, ic,
                                   bench_foc.i_d, bench_foc.i_q,
                                   bench_foc.v_d, bench_foc.v_q,
                                   bench_foc.theta_e_rad, 12.0f, bench_foc.rpm_est);
            uint32_t dt = hw_esc_sensors_get_cycles() - t0;
            irq_unlock(key);

            sum_cyc += (uint64_t)dt;
            if (dt > max_cyc) {
                max_cyc = dt;
            }
            if (dt > 3360u) { /* > 40.0 us @ 84 MHz */
                ovr_cnt++;
            }
        }
    }

    /* Restore g_scope cleanly */
    g_scope.buf[0]     = saved_s0;
    g_scope.decim      = saved_decim;
    g_scope.decim_cnt  = saved_dcnt;
    g_scope.avg_target = saved_atgt;
    g_scope.avg_done   = saved_adone;
    g_scope.count      = saved_cnt;
    g_scope.state      = saved_st;

    if (mode == 5u) {
        out->isr_last_us_x10 = (uint16_t)(((uint32_t)(sum_obs   / 64ULL) * 10u + 42u) / 84u);
        out->isr_max_us_x10  = (uint16_t)(((uint32_t)(sum_smo   / 64ULL) * 10u + 42u) / 84u);
        out->isr_overruns    = (uint32_t)(((uint32_t)(sum_step  / 64ULL) * 10u + 42u) / 84u);
        out->dma_rate_hz     = (uint32_t)(((uint32_t)(sum_scope / 64ULL) * 10u + 42u) / 84u);
        return true;
    }

    uint32_t avg_cyc = (uint32_t)(sum_cyc / 64ULL);
    out->isr_last_us_x10 = (uint16_t)((avg_cyc * 10u + 42u) / 84u);
    out->isr_max_us_x10  = (uint16_t)((max_cyc * 10u + 42u) / 84u);
    out->isr_overruns    = ovr_cnt;
    out->dma_rate_hz     = hw_esc_sensors_get_flash_acr();
    return true;
}

static bool cmd_is_lockfree_query(const char *line)
{
    /* Read-only / scope / perf commands that run snprintf() without mutating FOC control state */
    return (strncmp(line, "FOC_CAP", 7u) == 0) ||
           (strncmp(line, "FOC_PERF", 8u) == 0) ||
           (strncmp(line, "FOC_GET_ID", 10u) == 0) ||
           (strncmp(line, "FOC_POS_INFO", 12u) == 0) ||
           (strncmp(line, "FOC_HOME_INFO", 13u) == 0) ||
           (strncmp(line, "FOC_COG_INFO", 12u) == 0) ||
           (strncmp(line, "FOC_COG_GET", 11u) == 0) ||
           (strncmp(line, "INFO", 4u) == 0) ||
           (strncmp(line, "ENC_INFO", 8u) == 0);
}

static void publish_snapshot(uint32_t now_ms, const esc_raw_sample_t *raw, const esc_meas_t *meas)
{
    (void)k_mutex_lock(&g_snap_mutex, K_FOREVER);
    g_snap.t_ms      = now_ms;
    /* Copy live FOC telemetry scalars cleanly without stalling 16 kHz ISR for full struct copy */
    unsigned int key = irq_lock();
    g_snap.sm.mode       = g_sm.mode;
    g_snap.sm.fault_mask = g_sm.fault_mask;
    for (uint8_t i = 0u; i < ESC_PHASE_COUNT; ++i) {
        g_snap.sm.static_phase[i] = g_sm.static_phase[i];
    }
    g_snap.sm.pwm_phase_mask     = g_sm.pwm_phase_mask;
    g_snap.sm.step6_idx          = g_sm.step6_idx;
    g_snap.sm.foc.state          = g_sm.foc.state;
    g_snap.sm.foc.sensor_mode    = g_sm.foc.sensor_mode;
    g_snap.sm.foc.theta_e_rad    = g_sm.foc.theta_e_rad;
    g_snap.sm.foc.rpm_est        = g_sm.foc.rpm_est;
    g_snap.sm.foc.i_d            = g_sm.foc.i_d;
    g_snap.sm.foc.i_q            = g_sm.foc.i_q;
    g_snap.sm.foc.i_q_ref        = g_sm.foc.i_q_ref;
    g_snap.sm.foc.v_d            = g_sm.foc.v_d;
    g_snap.sm.foc.v_q            = g_sm.foc.v_q;
    g_snap.sm.foc.obs.locked     = g_sm.foc.obs.locked;
    g_snap.sm.foc.smo.locked     = g_sm.foc.smo.locked;
    g_snap.sm.foc.par.enc_calibrated = g_sm.foc.par.enc_calibrated;
    irq_unlock(key);
    g_snap.raw       = *raw;
    g_snap.meas      = *meas;
    g_snap.stream_ms = g_stream_ms;
    (void)k_mutex_unlock(&g_snap_mutex);
}

static void read_snapshot(app_telem_snap_t *out)
{
    (void)k_mutex_lock(&g_snap_mutex, K_FOREVER);
    *out = g_snap;
    (void)k_mutex_unlock(&g_snap_mutex);
}

static void ctrl_thread_entry(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);

    const esc_proto_hooks_t hooks = {
        .on_cal_zero_req      = on_cal_zero_req,
        .on_stream_period_set = on_stream_period_set,
        .on_get_enc_status    = on_get_enc_status,
        .scope                = &g_scope,
        .on_scope_dump_req    = on_scope_dump_req,
        .on_nvm_save          = on_nvm_save_req,
        .on_nvm_load          = on_nvm_load_req,
        .on_nvm_reset         = on_nvm_reset_req,
        .on_get_perf          = on_get_perf,
        .on_run_perf_bench    = on_run_perf_bench,
        .ctx                  = NULL,
    };

    esc_raw_sample_t raw  = {0};
    esc_meas_t       meas = {0};
    esc_hw_cmd_t     hw   = {0};
    app_cmd_msg_t    msg;
    char             resp[192];
    uint32_t         fast_ticks      = 0u;
    uint32_t         enc_retry_ticks = 0u;
    int64_t          next_wake_ticks = k_uptime_ticks();

    for (;;) {
        /* 2 kHz (500 us) MT6701 polling when encoder is present; 10 Hz background probe when absent */
        if (enc_retry_ticks == 0u) {
            hw_mt6701_sample_t enc_s;
            if (!hw_mt6701_poll(&enc_s)) {
                enc_retry_ticks = ENC_RETRY_TICKS;
            } else if (g_sm.mode == ESC_MODE_IDLE && g_sm.foc.state == ESC_FOC_IDLE) {
                unsigned int ekey = irq_lock();
                esc_foc_sync_encoder_idle(&g_sm.foc, enc_s.mech_rad, enc_s.present);
                irq_unlock(ekey);
            }
        } else {
            enc_retry_ticks--;
        }
        fast_ticks++;

        if (atomic_cas(&g_estop_fast, 1, 0)) {
            unsigned int key = irq_lock();
            esc_safety_estop(&g_sm);
            irq_unlock(key);
            hw_foc_power_all_off();
        }

        if ((fast_ticks % SAFETY_DECIM) == 0u) {
            uint32_t now_ms = k_uptime_get_32();

            int sens_rc = hw_esc_sensors_sample(&raw);
            if (sens_rc == 0) {
                if (g_cal_acc.active) {
                    if (g_sm.mode != ESC_MODE_IDLE) {
                        g_cal_acc.active = false;
                    } else {
                        int cal_rc = esc_cal_accum_feed(&g_cal_acc, &raw, &g_cal);
                        if (cal_rc == 1) {
                            char done[96];
                            (void)snprintf(done, sizeof(done), "OK,CAL_DONE,%u,%u,%u,%u",
                                           (unsigned)g_cal.zero_mv[0], (unsigned)g_cal.zero_mv[1],
                                           (unsigned)g_cal.zero_mv[2], (unsigned)g_cal.zero_mv[3]);
                            if (esc_proto_wrap_frame(done, resp, sizeof(resp)) > 0u) {
                                usb_link_write_str(resp);
                            }
                        } else if (cal_rc < 0) {
                            if (esc_proto_wrap_frame("ERR,CAL_RANGE", resp, sizeof(resp)) > 0u) {
                                usb_link_write_str(resp);
                            }
                        }
                    }
                }
                esc_sensors_convert(&raw, &g_cal, &meas);
            } else {
                /* ADC1 OVR or stalled DMA chain: immediately cut all power stages & latch SENSOR fault! */
                hw_foc_power_all_off();
                unsigned int fkey = irq_lock();
                esc_foc_stop(&g_sm.foc);
                g_sm.mode        = ESC_MODE_FAULT;
                g_sm.fault_mask |= ESC_FAULT_SENSOR;
                irq_unlock(fkey);
            }

            while (k_msgq_get(&g_cmd_q, &msg, K_NO_WAIT) == 0) {
                size_t rn = 0u;
                if (cmd_is_lockfree_query(msg.line)) {
                    /* Zero irq_lock() for snprintf-heavy Scope/Perf/Info queries -> zero motor stutter! */
                    rn = esc_proto_handle_line(msg.line, &g_sm, &meas, &g_cal,
                                               now_ms, &hooks, resp, sizeof(resp));
                } else {
                    unsigned int key = irq_lock();
                    rn = esc_proto_handle_line(msg.line, &g_sm, &meas, &g_cal,
                                               now_ms, &hooks, resp, sizeof(resp));
                    irq_unlock(key);
                }
                if (rn > 0u) {
                    (void)usb_link_write_str(resp);
                }
                if (g_nvm_req != 0u) {
                    uint8_t op = g_nvm_req;
                    g_nvm_req  = 0u;
                    char msg_out[96];
                    if (g_sm.mode != ESC_MODE_IDLE || g_sm.foc.state != ESC_FOC_IDLE) {
                        (void)snprintf(msg_out, sizeof(msg_out), "ERR,NVM_BUSY");
                    } else {
                        /* Force every power stage (FOC, STATIC, PWM, STEP6) physically OFF before Flash */
                        hw_foc_power_all_off();
                        if (hw_foc_power_is_any_active()) {
                            (void)snprintf(msg_out, sizeof(msg_out), "ERR,NVM_BUSY");
                        } else if (op == 1u) {
                            esc_nvm_record_t rec;
                            esc_nvm_status_t nst;
                            pack_nvm_record(&rec);
                            if (esc_nvm_save(&g_nvm_be, &rec, &nst) == 0) {
                                (void)snprintf(msg_out, sizeof(msg_out), "OK,FOC_SAVE,%u,%u",
                                               (unsigned)nst.seq, (unsigned)nst.slot_idx);
                            } else {
                                (void)snprintf(msg_out, sizeof(msg_out), "ERR,NVM_SAVE_FAIL");
                            }
                        } else if (op == 2u) {
                            esc_nvm_record_t rec;
                            esc_nvm_status_t nst;
                            if (esc_nvm_load(&g_nvm_be, &rec, &nst) == 0 && apply_nvm_record(&rec)) {
                                (void)snprintf(msg_out, sizeof(msg_out), "OK,FOC_LOAD,%u,%u",
                                               (unsigned)nst.seq, (unsigned)nst.slot_idx);
                            } else {
                                (void)snprintf(msg_out, sizeof(msg_out), "ERR,NVM_EMPTY");
                            }
                        } else {
                            if (esc_nvm_reset(&g_nvm_be) == 0) {
                                esc_foc_params_t def_p;
                                esc_foc_params_default_a2212(&def_p);
                                esc_foc_apply_params(&g_sm.foc, &def_p);
                                g_sm.foc.ident_done      = false;
                                g_sm.foc.ident_ls_done   = false;
                                g_sm.foc.ident_flux_done = false;
                                (void)esc_safety_set_boot_song(&g_sm, (int8_t)ESC_CHIME_DEFAULT_SONG);
                                esc_cal_init_default(&g_cal, raw.vdda_mv);
                                esc_limits_t def_lim = {
                                    .imax_ma           = ESC_DEFAULT_IMAX_MA,
                                    .vmin_mv           = ESC_DEFAULT_VMIN_MV,
                                    .vmax_mv           = ESC_DEFAULT_VMAX_MV,
                                    .max_duty_permille = ESC_DEFAULT_MAX_DUTY_PM,
                                    .hb_timeout_ms     = ESC_DEFAULT_HB_TIMEOUT_MS,
                                };
                                (void)esc_safety_set_limits(&g_sm, &def_lim);
                                (void)snprintf(msg_out, sizeof(msg_out), "OK,FOC_NVM_RESET");
                            } else {
                                (void)snprintf(msg_out, sizeof(msg_out), "ERR,NVM_RESET_FAIL");
                            }
                        }
                    }
                    if (esc_proto_wrap_frame(msg_out, resp, sizeof(resp)) > 0u) {
                        usb_link_write_str(resp);
                    }
                }
            }

            bool need_all_off = false;
            bool need_foc_on  = false;
            bool foc_en_out   = true;
            bool apply_normal = false;

            unsigned int key = irq_lock();
            esc_safety_tick(&g_sm, &meas, now_ms, SAFETY_PERIOD_MS);

            if (atomic_get(&g_estop_fast) != 0) {
                esc_safety_estop(&g_sm);
                need_all_off = true;
            } else if (g_sm.mode == ESC_MODE_FOC) {
                if (!hw_foc_power_is_foc_active()) {
                    need_foc_on = true;
                    foc_en_out  = (g_sm.foc.state != ESC_FOC_FLYING_START);
                }
            } else {
                if (hw_foc_power_is_foc_active()) {
                    need_all_off = true;
                }
                esc_safety_get_hw_cmd(&g_sm, &hw);
                apply_normal = true;
            }
            irq_unlock(key);

            if (need_all_off) {
                hw_foc_power_all_off();
            }
            if (need_foc_on) {
                hw_foc_power_foc_start(foc_en_out);
            } else if (apply_normal) {
                hw_foc_power_apply(&hw);
            }

            publish_snapshot(now_ms, &raw, &meas);
            if (g_sm.mode == ESC_MODE_FOC &&
                (g_sm.foc.traj_type != 0u || g_sm.foc.state == ESC_FOC_STEP6_POS)) {
                char trj_line[144];
                if (esc_proto_format_traj(now_ms, &g_sm.foc, trj_line, sizeof(trj_line)) > 0u) {
                    (void)usb_link_write_str(trj_line);
                }
            }
            if (g_wdt_ch >= 0) {
                (void)wdt_feed(g_wdt_dev, g_wdt_ch);
            }
        }

        next_wake_ticks += CTRL_LOOP_TICKS;
        int64_t sleep_ticks = next_wake_ticks - k_uptime_ticks();
        if (sleep_ticks > 0) {
            (void)k_sleep(K_TICKS(sleep_ticks));
        } else {
            next_wake_ticks = k_uptime_ticks();
        }
    }
}

static void rx_thread_entry(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);

    app_cmd_msg_t msg;
    size_t        len = 0u;

    for (;;) {
        uint8_t ch = 0u;
        while (usb_link_read_byte(&ch)) {
            if (ch == '\r' || ch == '\n') {
                if (len > 0u) {
                    msg.line[len] = '\0';
                    if (strncmp(msg.line, "STOP", 4u) == 0) {
                        /* Arm atomic E-STOP flag BEFORE cutting power so prio-2 ctrl_thread
                         * can never preempt mid-shutdown and re-start FOC power stage! */
                        atomic_set(&g_estop_fast, 1);
                        hw_foc_power_all_off();
                    }
                    (void)k_msgq_put(&g_cmd_q, &msg, K_NO_WAIT);
                    len = 0u;
                }
            } else if (ch >= 0x20u && ch <= 0x7Eu && len < sizeof(msg.line) - 1u) {
                msg.line[len++] = (char)ch;
            }
        }
        (void)usb_link_wait_rx(20);
    }
}

static void update_led(esc_mode_t mode, esc_foc_state_t foc_st, uint32_t now_ms)
{
    uint8_t on = 0u;
    if (mode == ESC_MODE_FAULT) {
        on = (((now_ms / 50u) & 1u) != 0u) ? 1u : 0u;
    } else if (mode == ESC_MODE_FOC &&
               (foc_st == ESC_FOC_CLOSED_IQ || foc_st == ESC_FOC_CLOSED_RPM ||
                foc_st == ESC_FOC_CLOSED_POS)) {
        on = 1u;
    } else if (mode != ESC_MODE_IDLE) {
        on = (((now_ms / 125u) & 1u) != 0u) ? 1u : 0u;
    } else if (usb_link_is_open()) {
        on = (((now_ms / 500u) & 1u) != 0u) ? 1u : 0u;
    } else if (usb_link_is_configured()) {
        uint32_t p = now_ms % 1000u;
        on         = (p < 60u || (p >= 140u && p < 200u)) ? 1u : 0u;
    } else {
        on = (((now_ms / 1000u) & 1u) != 0u) ? 1u : 0u;
    }
    hw_esc_led_set(on);
}

static void telem_thread_entry(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);

    static app_telem_snap_t snap;
    char                    line[256];
    uint32_t                last_tx_ms    = 0u;
    uint32_t                last_snap_ms  = 0u;
    atomic_val_t            served_id     = 0;
    bool                    dump_in_prog  = false;
    uint16_t                dump_idx      = 0u;
    uint16_t                dump_total    = 0u;
    uint32_t                dump_gen      = 0u;
    uint16_t                dump_stall_ms = 0u;

    for (;;) {
        atomic_val_t req_id = atomic_get(&g_dump_req_id);
        if (req_id != served_id) {
            served_id     = req_id;
            dump_idx      = 0u;
            dump_gen      = g_scope.gen;
            dump_total    = (g_scope.state == ESC_SCOPE_READY) ? g_scope.count : 0u;
            dump_stall_ms = 0u;
            dump_in_prog  = (dump_total > 0u);
        }

        if (dump_in_prog) {
            if (g_scope.state != ESC_SCOPE_READY || g_scope.gen != dump_gen) {
                dump_in_prog = false;
                dump_idx     = 0u;
                dump_total   = 0u;
            } else {
                /* Lock-free, zero-drop paced dump: 0 irq_lock() calls & USB TX backpressure! */
                bool aborted = false;
                bool wrote   = false;
                for (uint8_t k = 0u; k < 8u && dump_idx < dump_total; ++k) {
                    if (usb_link_tx_space() < 128u) {
                        break; /* Backpressure: wait 4 ms instead of dropping a CAP sample! */
                    }
                    esc_foc_scope_sample_t s;
                    if (g_scope.state != ESC_SCOPE_READY || g_scope.gen != dump_gen ||
                        !esc_foc_scope_get(&g_scope, dump_idx, &s) ||
                        g_scope.gen != dump_gen) {
                        aborted = true;
                        break;
                    }
                    if (esc_proto_format_scope_sample(dump_idx, &s, line, sizeof(line)) > 0u) {
                        if (!usb_link_write_str(line)) {
                            break;
                        }
                        dump_idx++;
                        wrote = true;
                    } else {
                        dump_idx++;
                    }
                }
                if (wrote) {
                    dump_stall_ms = 0u;
                } else {
                    dump_stall_ms += 4u;
                    if (dump_stall_ms >= 3000u) {
                        aborted = true; /* Host disconnected mid-dump */
                    }
                }
                if (aborted) {
                    dump_in_prog = false;
                    dump_idx     = 0u;
                    dump_total   = 0u;
                } else if (dump_idx >= dump_total && usb_link_tx_space() >= 64u) {
                    char done[48];
                    (void)snprintf(done, sizeof(done), "OK,CAP_DONE,%u", (unsigned)dump_total);
                    if (esc_proto_wrap_frame(done, line, sizeof(line)) > 0u) {
                        (void)usb_link_write_str(line);
                    }
                    dump_in_prog = false;
                    dump_idx     = 0u;
                    dump_total   = 0u;
                }
                k_msleep(4);
            }
        } else {
            k_msleep(20);
        }

        uint32_t now_ms = k_uptime_get_32();
        if ((now_ms - last_snap_ms) >= 20u) {
            last_snap_ms = now_ms;
            read_snapshot(&snap);
            update_led(snap.sm.mode, snap.sm.foc.state, now_ms);

            if (snap.stream_ms > 0u && (now_ms - last_tx_ms) >= (uint32_t)snap.stream_ms) {
                last_tx_ms = now_ms;
                if (esc_proto_format_telemetry(snap.t_ms, &snap.sm, &snap.raw, &snap.meas,
                                               line, sizeof(line)) > 0u) {
                    (void)usb_link_write_str(line);
                }
                if (esc_proto_format_foc(snap.t_ms, &snap.sm.foc, line, sizeof(line)) > 0u) {
                    (void)usb_link_write_str(line);
                }
            }
        }
    }
}

void esc_app_start(void)
{
    uint32_t now_ms = k_uptime_get_32();

    (void)hw_foc_power_init();
    (void)hw_esc_sensors_init(on_foc_dma_isr);
    (void)hw_mt6701_init();

    esc_raw_sample_t init_raw = {0};
    (void)hw_esc_sensors_sample(&init_raw);
    esc_cal_init_default(&g_cal, init_raw.vdda_mv);
    esc_safety_init(&g_sm, now_ms);
    esc_foc_scope_init(&g_scope);
    hw_flash_nvm_init(&g_nvm_be, app_feed_wdt);

    /* Auto-load saved calibration & motor ID from Sector 5 Flash if a valid v4 CRC-32 record exists */
    esc_nvm_record_t boot_rec;
    if (esc_nvm_load(&g_nvm_be, &boot_rec, NULL) == 0) {
        (void)apply_nvm_record(&boot_rec);
    }

    /* Arm 12V plug-in polyphonic boot melody (Mario Intro default, or saved FOC_BOOTSONG) */
    esc_safety_enable_boot_chime(&g_sm, true, g_sm.boot_song_id);

    (void)usb_link_init();
    init_iwdg();

    k_thread_create(&g_ctrl_tcb, g_ctrl_stack, K_THREAD_STACK_SIZEOF(g_ctrl_stack),
                    ctrl_thread_entry, NULL, NULL, NULL, PRIO_CTRL, K_FP_REGS, K_NO_WAIT);
    k_thread_name_set(&g_ctrl_tcb, "esc_ctrl");

    k_thread_create(&g_rx_tcb, g_rx_stack, K_THREAD_STACK_SIZEOF(g_rx_stack),
                    rx_thread_entry, NULL, NULL, NULL, PRIO_RX, 0, K_NO_WAIT);
    k_thread_name_set(&g_rx_tcb, "usb_rx");

    k_thread_create(&g_telem_tcb, g_telem_stack, K_THREAD_STACK_SIZEOF(g_telem_stack),
                    telem_thread_entry, NULL, NULL, NULL, PRIO_TELEM, K_FP_REGS, K_NO_WAIT);
    k_thread_name_set(&g_telem_tcb, "telem_led");
}
