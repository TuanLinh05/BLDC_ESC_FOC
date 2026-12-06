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

static void test_two_tier_ocp_debounce_and_hard_short(void)
{
    esc_safety_t sm;
    esc_meas_t   m = make_safe_meas();
    esc_safety_init(&sm, 0u);

    /* Default imax = 10000 mA. Energize pair U->V */
    assert(esc_safety_cmd_pair(&sm, ESC_PHASE_U, ESC_PHASE_V, 0u, &m, 10u) == 0);

    /* Single-sample switching spike (11500 mA > 10000 mA, < 25000 mA hard short):
     * MUST NOT false-trip on 1 or 2 ticks! */
    m.i_phase_ma[ESC_PHASE_U] = 11500;
    esc_safety_tick(&sm, &m, 15u, 15000u, 5u);
    assert(sm.mode == ESC_MODE_STATIC);
    esc_safety_tick(&sm, &m, 20u, 20000u, 5u);
    assert(sm.mode == ESC_MODE_STATIC);

    /* Spike clears -> debounce counter resets! */
    m.i_phase_ma[ESC_PHASE_U] = 1000;
    esc_safety_tick(&sm, &m, 25u, 25000u, 5u);
    assert(sm.mode == ESC_MODE_STATIC);
    assert(sm.ocp_phase_cnt == 0u);

    /* 3 consecutive ticks > 10000 mA -> MUST trip OCP_PHASE! */
    m.i_phase_ma[ESC_PHASE_U] = 12000;
    esc_safety_tick(&sm, &m, 30u, 30000u, 5u);
    esc_safety_tick(&sm, &m, 35u, 35000u, 5u);
    assert(sm.mode == ESC_MODE_STATIC);
    esc_safety_tick(&sm, &m, 40u, 40000u, 5u);
    assert(sm.mode == ESC_MODE_FAULT);
    assert((sm.fault_mask & ESC_FAULT_OCP_PHASE) != 0u);

    /* Clear and verify Tier-1 HARD SHORT (>= 25000 mA) trips in 1 SINGLE sample! */
    m.i_phase_ma[ESC_PHASE_U] = 0;
    assert(esc_safety_clear_fault(&sm, &m, 50u) == 0);
    assert(esc_safety_cmd_pair(&sm, ESC_PHASE_U, ESC_PHASE_V, 0u, &m, 55u) == 0);
    m.i_phase_ma[ESC_PHASE_W] = -26000;
    esc_safety_tick(&sm, &m, 60u, 60000u, 5u);
    assert(sm.mode == ESC_MODE_FAULT);
    assert((sm.fault_mask & ESC_FAULT_OCP_PHASE) != 0u);
}

static void test_sensorless_safety_integration_and_watchdog(void)
{
    esc_safety_t sm;
    esc_meas_t   m = make_safe_meas();
    esc_safety_init(&sm, 0u);

    /* UVP blocks starting sensorless */
    m.v_bus_mv = 5000u;
    assert(esc_safety_cmd_sl_duty(&sm, 200u, 0u, &m, 10u, 10000u) < 0);
    assert(sm.mode == ESC_MODE_IDLE);

    /* Valid start */
    m.v_bus_mv = 12000u;
    assert(esc_safety_cmd_sl_duty(&sm, 200u, 0u, &m, 20u, 20000u) == 0);
    assert(sm.mode == ESC_MODE_SENSORLESS);
    assert(sm.sl.state == ESC_SL_ALIGN);

    /* Watchdog timeout (>600 ms without PING) trips FAULT and stops sensorless! */
    esc_safety_tick(&sm, &m, 700u, 700000u, 5u);
    assert(sm.mode == ESC_MODE_FAULT);
    assert((sm.fault_mask & ESC_FAULT_WATCHDOG) != 0u);
    assert(sm.sl.state == ESC_SL_IDLE);

    /* Stall fault propagated from esc_sl -> ESC_FAULT_STALL */
    assert(esc_safety_clear_fault(&sm, &m, 800u) == 0);
    assert(esc_safety_cmd_sl_duty(&sm, 200u, 0u, &m, 810u, 810000u) == 0);
    sm.sl.stall_fault = true;
    esc_safety_heartbeat(&sm, 815u);
    esc_safety_tick(&sm, &m, 815u, 815000u, 5u);
    assert(sm.mode == ESC_MODE_FAULT);
    assert((sm.fault_mask & ESC_FAULT_STALL) != 0u);
}

static void test_shoot_through_still_blocked(void)
{
    esc_safety_t sm;
    esc_meas_t   m = make_safe_meas();
    esc_safety_init(&sm, 0u);

    assert(esc_safety_cmd_pair(&sm, ESC_PHASE_V, ESC_PHASE_V, 500u, &m, 10u) < 0);
    assert(sm.mode == ESC_MODE_FAULT);
    assert((sm.fault_mask & ESC_FAULT_SHOOT_THROUGH_REQ) != 0u);
}

int main(void)
{
    test_two_tier_ocp_debounce_and_hard_short();
    test_sensorless_safety_integration_and_watchdog();
    test_shoot_through_still_blocked();
    printf("PASS: test_esc_safety (3 suites, incl. 2-tier OCP & Sensorless)\n");
    return 0;
}
