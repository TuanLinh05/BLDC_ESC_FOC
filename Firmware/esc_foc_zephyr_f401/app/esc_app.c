/*
 * esc_app.c — Zephyr RTOS 3-thread + 16 kHz DMA-synchronized FOC ISR coordinator for ESC_BTL_01122026 v3.3:
 *   - TIM1_CC4 ISR (16 kHz, prio 1): Triggers 8-rank 15-cycle ADC1 scan inside quiet (0,0,0) zero-vector
 *   - DMA2_Stream0 ISR (16 kHz, prio 1): Hard OCP/OVP cut -> Clarke -> Observer/SMO/MT6701 -> Park -> d-q PI -> SVPWM
 *   - esc_ctrl thread (1 kHz MT6701 poll / 200 Hz safety + outer Speed PI, prio 2)
 *   - usb_rx thread (event, prio 4): USB CDC framing + zero-latency bare STOP bypass
 *   - telem_led thread (20–50 Hz, prio 6): TEL + FOC telemetry streaming & PC13 LED indicator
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

#include "esc_foc_ctrl.h"
#include "esc_protocol.h"
#include "esc_safety.h"
#include "esc_sensors_math.h"
#include "hw_esc_sensors.h"
#include "hw_foc_power.h"
#include "hw_mt6701.h"
#include "usb_link.h"

#define FAST_FOC_DT_S       62.5e-6f /* 16.000 kHz Center-Aligned SVPWM (1202 ns hardware BDTR dead-time) */
#define CTRL_LOOP_MS        1u       /* 1 kHz MT6701 poll */
#define SAFETY_DECIM        5u       /* 1 kHz / 5 = 200 Hz (5 ms) safety & Speed PI */
#define CAL_ZERO_SAMPLES    64u      /* 64 * 5 ms = 320 ms zero-current average */
#define IWDG_TIMEOUT_MS     2500u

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

K_MSGQ_DEFINE(g_cmd_q, sizeof(app_cmd_msg_t), 8, 4);
K_THREAD_STACK_DEFINE(g_ctrl_stack,  STACK_CTRL_SZ);
K_THREAD_STACK_DEFINE(g_rx_stack,    STACK_RX_SZ);
K_THREAD_STACK_DEFINE(g_telem_stack, STACK_TELEM_SZ);

static struct k_thread  g_ctrl_tcb;
static struct k_thread  g_rx_tcb;
static struct k_thread  g_telem_tcb;

static esc_safety_t     g_sm;
static esc_cal_t        g_cal;
static esc_cal_accum_t  g_cal_acc;
static uint16_t         g_stream_ms  = 50u;
static app_telem_snap_t g_snap;
static atomic_t         g_estop_fast = ATOMIC_INIT(0);

static const struct device *const g_wdt_dev = DEVICE_DT_GET(DT_NODELABEL(iwdg));
static int                        g_wdt_ch  = -1;

/* Fast 16 kHz ISR (DMA2_Stream0 TC, prio 1): runs complete single-precision FPU FOC step */
static void on_foc_dma_isr(const uint16_t raw8[ESC_ADC_NUM_CH], uint16_t vdda_mv)
{
    if (g_sm.mode != ESC_MODE_FOC || !hw_foc_power_is_foc_active()) {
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
    const float hard_i_lim = fmaxf(20.0f, (float)g_sm.limits.imax_ma * 0.0015f);
    const float hard_v_lim = fmaxf(18.0f, (float)g_sm.limits.vmax_mv * 0.001f + 1.0f);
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
    hw_mt6701_get_latest(&enc);

    float du = 0.5f, dv = 0.5f, dw = 0.5f;
    bool alive = esc_foc_fast_step_vph(&g_sm.foc, ia, ib, ic, vb,
                                       vu, vv, vw,
                                       enc.mech_rad, enc.present, FAST_FOC_DT_S,
                                       &du, &dv, &dw);
    if (alive) {
        hw_foc_power_set_svpwm_isr(du, dv, dw);
    } else if (g_sm.foc.state != ESC_FOC_FLYING_START) {
        /* Keep TIM1+CC4 running with MOE=0 during passive Flying Start; cut immediately on IDLE/FAULT */
        hw_foc_power_all_off();
    }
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

static void on_get_enc_status(void *ctx, esc_enc_status_t *out)
{
    ARG_UNUSED(ctx);
    hw_mt6701_sample_t s;
    hw_mt6701_get_latest(&s);
    out->present  = s.present;
    out->raw_14b  = s.raw_14b;
    out->mech_rad = s.mech_rad;
}

static void publish_snapshot(uint32_t now_ms, const esc_raw_sample_t *raw, const esc_meas_t *meas)
{
    unsigned int key = irq_lock();
    g_snap.t_ms      = now_ms;
    g_snap.sm        = g_sm;
    g_snap.raw       = *raw;
    g_snap.meas      = *meas;
    g_snap.stream_ms = g_stream_ms;
    irq_unlock(key);
}

static void read_snapshot(app_telem_snap_t *out)
{
    unsigned int key = irq_lock();
    *out             = g_snap;
    irq_unlock(key);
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
        .ctx                  = NULL,
    };

    esc_raw_sample_t raw  = {0};
    esc_meas_t       meas = {0};
    esc_hw_cmd_t     hw   = {0};
    app_cmd_msg_t    msg;
    char             resp[192];
    uint32_t         fast_ticks   = 0u;
    uint32_t         enc_retry_ms = 0u;
    int64_t          next_wake    = k_uptime_get();

    for (;;) {
        /* 1 kHz MT6701 polling when encoder is present; 10 Hz background probe when absent */
        if (enc_retry_ms == 0u) {
            if (!hw_mt6701_poll(NULL)) {
                enc_retry_ms = 100u;
            }
        } else {
            enc_retry_ms--;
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

            if (hw_esc_sensors_sample(&raw) == 0) {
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
            }

            while (k_msgq_get(&g_cmd_q, &msg, K_NO_WAIT) == 0) {
                unsigned int key = irq_lock();
                size_t       rn  = esc_proto_handle_line(msg.line, &g_sm, &meas, &g_cal,
                                                         now_ms, &hooks, resp, sizeof(resp));
                irq_unlock(key);
                if (rn > 0u) {
                    usb_link_write_str(resp);
                }
            }

            bool need_all_off = false;
            bool need_foc_on  = false;
            bool foc_en_out   = true;
            bool apply_normal = false;

            unsigned int key = irq_lock();
            esc_safety_tick(&g_sm, &meas, now_ms, SAFETY_DECIM);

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
            if (g_wdt_ch >= 0) {
                (void)wdt_feed(g_wdt_dev, g_wdt_ch);
            }
        }

        next_wake += CTRL_LOOP_MS;
        int64_t sleep_ms = next_wake - k_uptime_get();
        if (sleep_ms > 0) {
            k_msleep((int32_t)sleep_ms);
        } else {
            next_wake = k_uptime_get();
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
                        hw_foc_power_all_off();
                        atomic_set(&g_estop_fast, 1);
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
               (foc_st == ESC_FOC_CLOSED_IQ || foc_st == ESC_FOC_CLOSED_RPM)) {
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
    uint32_t                last_tx_ms = 0u;

    for (;;) {
        k_msleep(20);
        read_snapshot(&snap);
        uint32_t now_ms = k_uptime_get_32();
        update_led(snap.sm.mode, snap.sm.foc.state, now_ms);

        if (snap.stream_ms > 0u && (now_ms - last_tx_ms) >= (uint32_t)snap.stream_ms) {
            last_tx_ms = now_ms;
            if (esc_proto_format_telemetry(snap.t_ms, &snap.sm, &snap.raw, &snap.meas,
                                           line, sizeof(line)) > 0u) {
                usb_link_write_str(line);
            }
            if (esc_proto_format_foc(snap.t_ms, &snap.sm.foc, line, sizeof(line)) > 0u) {
                usb_link_write_str(line);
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
