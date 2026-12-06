/*
 * esc_app.c — Zephyr RTOS 3-thread coordinator for ESC_BTL_01122026 Bring-Up:
 *   1. esc_ctrl  (prio 2, 200 Hz / 5 ms): ADC+ZCD sampling, safety interlock, TIM1/GPIO output, IWDG
 *   2. usb_rx    (prio 4, event-driven) : USB CDC ASCII line framing + instant E-STOP bypass
 *   3. telem_led (prio 6, 50 Hz max)    : Telemetry streaming + PC13 status LED heartbeat
 */

#include "esc_app.h"

#include <stdio.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>

#include "esc_protocol.h"
#include "esc_safety.h"
#include "esc_sensors_math.h"
#include "hw_esc_power.h"
#include "hw_esc_sensors.h"
#include "usb_link.h"

#define CTRL_PERIOD_MS      5u
#define VDDA_REFRESH_TICKS  100u  /* Every 500 ms */
#define CAL_ZERO_SAMPLES    64u   /* 64 * 5 ms = 320 ms zero-current average */
#define IWDG_TIMEOUT_MS     2500u

#define PRIO_CTRL           2
#define PRIO_RX             4
#define PRIO_TELEM          6

#define STACK_CTRL_SZ       2048
#define STACK_RX_SZ         1280
#define STACK_TELEM_SZ      2048

typedef struct {
    char line[96];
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
static uint16_t         g_stream_ms = 50u; /* Default 20 Hz telemetry */
static app_telem_snap_t g_snap;
static atomic_t         g_estop_fast = ATOMIC_INIT(0);

static const struct device *const g_wdt_dev = DEVICE_DT_GET(DT_NODELABEL(iwdg));
static int                        g_wdt_ch  = -1;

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

/* Thread 1: 200 Hz sensor sampling, safety interlock, and gate driver update */
static void ctrl_thread_entry(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);

    const esc_proto_hooks_t hooks = {
        .on_cal_zero_req      = on_cal_zero_req,
        .on_stream_period_set = on_stream_period_set,
        .ctx                  = NULL,
    };

    esc_raw_sample_t raw  = {0};
    esc_meas_t       meas = {0};
    esc_hw_cmd_t     hw   = {0};
    app_cmd_msg_t    msg;
    char             resp[192];
    uint32_t         tick_count = 0u;
    int64_t          next_wake  = k_uptime_get();

    for (;;) {
        uint32_t now_ms      = k_uptime_get_32();
        bool     refresh_vdd = ((tick_count % VDDA_REFRESH_TICKS) == 0u);
        tick_count++;

        if (atomic_cas(&g_estop_fast, 1, 0)) {
            esc_safety_estop(&g_sm);
            hw_esc_power_all_off();
        }

        if (hw_esc_sensors_sample(&raw, refresh_vdd) == 0) {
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

        /* Drain pending commands from USB RX thread */
        while (k_msgq_get(&g_cmd_q, &msg, K_NO_WAIT) == 0) {
            if (esc_proto_handle_line(msg.line, &g_sm, &meas, &g_cal, now_ms, &hooks,
                                      resp, sizeof(resp)) > 0u) {
                usb_link_write_str(resp);
            }
        }

        /* Run 5 ms safety tick (OCP/UVP/OVP, heartbeat watchdog, pulse expiry, 6-step) */
        esc_safety_tick(&g_sm, &meas, now_ms, CTRL_PERIOD_MS);
        if (atomic_get(&g_estop_fast) != 0) {
            esc_safety_estop(&g_sm);
            hw_esc_power_all_off();
        } else {
            esc_safety_get_hw_cmd(&g_sm, &hw);
            hw_esc_power_apply(&hw);
        }

        publish_snapshot(now_ms, &raw, &meas);

        if (g_wdt_ch >= 0) {
            (void)wdt_feed(g_wdt_dev, g_wdt_ch);
        }

        next_wake += CTRL_PERIOD_MS;
        int64_t sleep_ms = next_wake - k_uptime_get();
        if (sleep_ms > 0) {
            k_msleep((int32_t)sleep_ms);
        } else {
            next_wake = k_uptime_get();
        }
    }
}

/* Thread 2: USB CDC RX line assembly + immediate E-STOP bypass */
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
                    /* Instant hardware cut-off if STOP received (zero queue latency) */
                    if (strncmp(msg.line, "STOP", 4u) == 0) {
                        hw_esc_power_all_off();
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

/* Thread 3: Telemetry streamer & PC13 LED status indicator */
static void update_led(esc_mode_t mode, uint32_t now_ms)
{
    uint8_t on = 0u;
    if (mode == ESC_MODE_FAULT) {
        on = (((now_ms / 50u) & 1u) != 0u) ? 1u : 0u;     /* 10 Hz fast blink = FAULT */
    } else if (mode != ESC_MODE_IDLE) {
        on = (((now_ms / 125u) & 1u) != 0u) ? 1u : 0u;    /* 4 Hz = Power active */
    } else if (usb_link_is_open()) {
        on = (((now_ms / 500u) & 1u) != 0u) ? 1u : 0u;    /* 1 Hz = GUI connected */
    } else if (usb_link_is_configured()) {
        uint32_t p = now_ms % 1000u;
        on = (p < 60u || (p >= 140u && p < 200u)) ? 1u : 0u; /* Double-blink = USB idle */
    } else {
        on = (((now_ms / 1000u) & 1u) != 0u) ? 1u : 0u;   /* 0.5 Hz = No USB */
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
        update_led(snap.sm.mode, now_ms);

        if (snap.stream_ms > 0u && (now_ms - last_tx_ms) >= (uint32_t)snap.stream_ms) {
            last_tx_ms = now_ms;
            if (esc_proto_format_telemetry(snap.t_ms, &snap.sm, &snap.raw, &snap.meas,
                                           line, sizeof(line)) > 0u) {
                usb_link_write_str(line);
            }
        }
    }
}

void esc_app_start(void)
{
    uint32_t now_ms = k_uptime_get_32();

    /* Step 1: Safe power stage init FIRST (all 6 gates forced LOW = OFF) */
    (void)hw_esc_power_init();
    (void)hw_esc_sensors_init();

    /* Step 2: Init safety FSM & default calibration from measured VDDA */
    esc_raw_sample_t init_raw = {0};
    (void)hw_esc_sensors_sample(&init_raw, true);
    esc_cal_init_default(&g_cal, init_raw.vdda_mv);
    esc_safety_init(&g_sm, now_ms);

    /* Step 3: Init native USB-C CDC ACM & hardware IWDG */
    (void)usb_link_init();
    init_iwdg();

    /* Step 4: Launch 3 Zephyr RTOS threads */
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
