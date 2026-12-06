#include <assert.h>
#include <stdio.h>

#include "esc_safety.h"

static esc_meas_t make_safe_meas(void)
{
    esc_meas_t m = {0};
    m.v_bus_mv      = 12000u;
    m.i_total_ma    = 20;
    m.i_phase_ma[0] = 0;
    m.i_phase_ma[1] = 0;
    m.i_phase_ma[2] = 0;
    return m;
}

static void test_boot_safe_and_usb_only_sensor_read(void)
{
    esc_safety_t sm;
    esc_safety_init(&sm, 100u);
    assert(sm.mode == ESC_MODE_IDLE);
    assert(sm.fault_mask == ESC_FAULT_NONE);

    esc_hw_cmd_t hw;
    esc_safety_get_hw_cmd(&sm, &hw);
    assert(hw.mode == ESC_MODE_IDLE);
    assert(hw.fet_mask == 0u);

    /* USB-only (V_bus = 0 mV) while IDLE must NOT trip UVP so Stage 1 sensor reading works! */
    esc_meas_t usb_only = make_safe_meas();
    usb_only.v_bus_mv   = 0u;
    esc_safety_tick(&sm, &usb_only, 1000u, 5u);
    assert(sm.mode == ESC_MODE_IDLE);
    assert(sm.fault_mask == ESC_FAULT_NONE);

    /* Attempting to energize a FET while V_bus = 0 mV MUST be rejected with UVP */
    int rc = esc_safety_cmd_phase(&sm, ESC_PHASE_U, ESC_DRIVE_HI, 500u, &usb_only, 1000u);
    assert(rc < 0);
    assert(sm.mode == ESC_MODE_IDLE);
}

static void test_static_phase_and_pulse_auto_off(void)
{
    esc_safety_t sm;
    esc_meas_t   m = make_safe_meas();
    esc_safety_init(&sm, 0u);

    assert(esc_safety_cmd_phase(&sm, ESC_PHASE_U, ESC_DRIVE_HI, 200u, &m, 100u) == 0);
    assert(sm.mode == ESC_MODE_STATIC);

    esc_hw_cmd_t hw;
    esc_safety_get_hw_cmd(&sm, &hw);
    assert(hw.static_phase[ESC_PHASE_U] == ESC_DRIVE_HI);
    assert(hw.static_phase[ESC_PHASE_V] == ESC_DRIVE_OFF);
    assert(hw.fet_mask == ESC_FET_BIT_HI(ESC_PHASE_U));

    /* Advance 195 ms (with heartbeat) -> still active */
    for (uint32_t t = 105u; t <= 295u; t += 5u) {
        esc_safety_heartbeat(&sm, t);
        esc_safety_tick(&sm, &m, t, 5u);
    }
    assert(sm.mode == ESC_MODE_STATIC);

    /* Advance 10 ms more -> pulse expires and automatically shuts ALL_OFF */
    esc_safety_tick(&sm, &m, 305u, 10u);
    assert(sm.mode == ESC_MODE_IDLE);
    esc_safety_get_hw_cmd(&sm, &hw);
    assert(hw.fet_mask == 0u);
}

static void test_shoot_through_pair_rejected_and_latched(void)
{
    esc_safety_t sm;
    esc_meas_t   m = make_safe_meas();
    esc_safety_init(&sm, 0u);

    /* Valid cross-phase pair: HI_U + LO_V */
    assert(esc_safety_cmd_pair(&sm, ESC_PHASE_U, ESC_PHASE_V, 500u, &m, 50u) == 0);
    esc_hw_cmd_t hw;
    esc_safety_get_hw_cmd(&sm, &hw);
    assert(hw.fet_mask == (ESC_FET_BIT_HI(ESC_PHASE_U) | ESC_FET_BIT_LO(ESC_PHASE_V)));

    /* Illegal same-phase pair (HI_U + LO_U) MUST trip FAULT immediately and force ALL_OFF */
    assert(esc_safety_cmd_pair(&sm, ESC_PHASE_U, ESC_PHASE_U, 500u, &m, 60u) < 0);
    assert(sm.mode == ESC_MODE_FAULT);
    assert((sm.fault_mask & ESC_FAULT_SHOOT_THROUGH_REQ) != 0u);
    esc_safety_get_hw_cmd(&sm, &hw);
    assert(hw.fet_mask == 0u);

    /* While faulted, further commands MUST be refused until CLEAR */
    assert(esc_safety_cmd_phase(&sm, ESC_PHASE_V, ESC_DRIVE_HI, 500u, &m, 70u) < 0);
    assert(sm.mode == ESC_MODE_FAULT);

    /* Clear fault restores IDLE */
    assert(esc_safety_clear_fault(&sm, &m, 80u) == 0);
    assert(sm.mode == ESC_MODE_IDLE);
    assert(sm.fault_mask == ESC_FAULT_NONE);
}

static void test_heartbeat_watchdog_trips_when_active(void)
{
    esc_safety_t sm;
    esc_meas_t   m = make_safe_meas();
    esc_safety_init(&sm, 0u);

    /* Hold mode (pulse_ms == 0) */
    assert(esc_safety_cmd_phase(&sm, ESC_PHASE_W, ESC_DRIVE_LO, 0u, &m, 100u) == 0);
    assert(sm.mode == ESC_MODE_STATIC);

    /* Before 600 ms timeout -> stays active */
    esc_safety_tick(&sm, &m, 650u, 5u);
    assert(sm.mode == ESC_MODE_STATIC);

    /* Past 600 ms without PING -> trips ESC_FAULT_WATCHDOG and cuts ALL_OFF */
    esc_safety_tick(&sm, &m, 705u, 5u);
    assert(sm.mode == ESC_MODE_FAULT);
    assert((sm.fault_mask & ESC_FAULT_WATCHDOG) != 0u);

    esc_hw_cmd_t hw;
    esc_safety_get_hw_cmd(&sm, &hw);
    assert(hw.fet_mask == 0u);
}

static void test_ocp_and_ovp_protection(void)
{
    esc_safety_t sm;
    esc_meas_t   m = make_safe_meas();
    esc_safety_init(&sm, 0u);

    assert(esc_safety_cmd_pair(&sm, ESC_PHASE_U, ESC_PHASE_V, 0u, &m, 10u) == 0);

    /* Over-current on I_Total (> 2000 mA default) */
    m.i_total_ma = 2500;
    esc_safety_tick(&sm, &m, 15u, 5u);
    assert(sm.mode == ESC_MODE_FAULT);
    assert((sm.fault_mask & ESC_FAULT_OCP_TOTAL) != 0u);

    /* Cannot clear fault while current is STILL above limit */
    assert(esc_safety_clear_fault(&sm, &m, 20u) < 0);
    assert(sm.mode == ESC_MODE_FAULT);

    /* Once current drops, clear succeeds */
    m.i_total_ma = 20;
    assert(esc_safety_clear_fault(&sm, &m, 25u) == 0);

    /* Over-voltage (> 15500 mV) trips even while IDLE */
    m.v_bus_mv = 16000u;
    esc_safety_tick(&sm, &m, 30u, 5u);
    assert(sm.mode == ESC_MODE_FAULT);
    assert((sm.fault_mask & ESC_FAULT_OVP) != 0u);

    /* Phase negative over-current (-2300 mA) also trips OCP_PHASE */
    m.v_bus_mv = 12000u;
    assert(esc_safety_clear_fault(&sm, &m, 35u) == 0);
    assert(esc_safety_cmd_pair(&sm, ESC_PHASE_V, ESC_PHASE_W, 0u, &m, 40u) == 0);
    m.i_phase_ma[ESC_PHASE_W] = -2300;
    esc_safety_tick(&sm, &m, 45u, 5u);
    assert(sm.mode == ESC_MODE_FAULT);
    assert((sm.fault_mask & ESC_FAULT_OCP_PHASE) != 0u);
}

static void test_pwm_and_step6_bounds_and_commutation(void)
{
    esc_safety_t sm;
    esc_meas_t   m = make_safe_meas();
    esc_safety_init(&sm, 0u);

    /* Duty > 300 permille (30% bring-up cap) rejected */
    assert(esc_safety_cmd_pwm(&sm, 0x01u, 350u, 16000u, 1000u, &m, 10u) < 0);
    /* Dead-time < 500 ns rejected */
    assert(esc_safety_cmd_pwm(&sm, 0x01u, 200u, 16000u, 400u, &m, 10u) < 0);
    /* Freq out of [5k..25k] rejected */
    assert(esc_safety_cmd_pwm(&sm, 0x01u, 200u, 40000u, 1000u, &m, 10u) < 0);

    /* Valid PWM command */
    assert(esc_safety_cmd_pwm(&sm, 0x07u, 200u, 16000u, 1000u, &m, 20u) == 0);
    assert(sm.mode == ESC_MODE_PWM);
    esc_hw_cmd_t hw;
    esc_safety_get_hw_cmd(&sm, &hw);
    assert(hw.pwm_phase_mask == 0x07u);
    assert(hw.pwm_duty_permille == 200u);
    assert(hw.pwm_dt_ns == 1000u);

    /* Step-6 open-loop commutation advances cleanly across all 6 steps and never shoots through */
    assert(esc_safety_cmd_step6(&sm, 150u, 50u, 0u, &m, 100u) == 0);
    assert(sm.mode == ESC_MODE_STEP6);

    uint8_t seen_steps = 0u;
    for (int step = 0; step < 6; ++step) {
        esc_safety_get_hw_cmd(&sm, &hw);
        assert(hw.step6_hi_phase != hw.step6_lo_phase);
        assert(hw.step6_hi_phase < 3u && hw.step6_lo_phase < 3u);
        seen_steps |= (uint8_t)(1u << hw.step6_idx);
        /* Tick 50 ms with heartbeat */
        uint32_t t_base = 100u + (uint32_t)step * 50u;
        for (uint32_t dt = 5u; dt <= 50u; dt += 5u) {
            esc_safety_heartbeat(&sm, t_base + dt);
            esc_safety_tick(&sm, &m, t_base + dt, 5u);
        }
    }
    assert(seen_steps == 0x3Fu);

    /* Duty == 0 stops STEP6 to IDLE */
    assert(esc_safety_cmd_step6(&sm, 0u, 50u, 0u, &m, 500u) == 0);
    assert(sm.mode == ESC_MODE_IDLE);
}

int main(void)
{
    test_boot_safe_and_usb_only_sensor_read();
    test_static_phase_and_pulse_auto_off();
    test_shoot_through_pair_rejected_and_latched();
    test_heartbeat_watchdog_trips_when_active();
    test_ocp_and_ovp_protection();
    test_pwm_and_step6_bounds_and_commutation();
    printf("PASS: test_esc_safety (6 suites)\n");
    return 0;
}
