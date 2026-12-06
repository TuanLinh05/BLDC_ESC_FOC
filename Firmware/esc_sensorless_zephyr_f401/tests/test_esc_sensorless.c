#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "esc_sensorless.h"

static void test_step_table_and_zcd_polarity(void)
{
    esc_sl_step_info_t info;

    /* CW: even steps (0,2,4) watch FALLING (0), odd steps (1,3,5) watch RISING (1) */
    for (uint8_t s = 0u; s < 6u; ++s) {
        esc_sl_get_step_info(s, 0u, &info);
        assert(info.hi_phase != info.lo_phase);
        assert(info.hi_phase != info.float_phase);
        assert(info.lo_phase != info.float_phase);
        assert(info.expected_zcd_level == (s & 1u));

        /* CCW reverses expected BEMF slope on every step */
        esc_sl_step_info_t ccw;
        esc_sl_get_step_info(s, 1u, &ccw);
        assert(ccw.hi_phase == info.hi_phase && ccw.lo_phase == info.lo_phase);
        assert(ccw.expected_zcd_level == ((s & 1u) ^ 1u));
    }
}

/* Virtual A2212 1000KV plant: simulates electrical angle, trapezoidal BEMF & LM339 ZCD */
static void test_virtual_a2212_align_ramp_to_closed_loop_and_speed_pi(void)
{
    esc_sl_t sl;
    esc_sl_init(&sl);
    assert(sl.state == ESC_SL_IDLE);
    assert(sl.par.pole_pairs == 7u);

    uint32_t now_us   = 0u;
    uint32_t alarm_us = 0u;
    bool     has_alarm = false;

    /* Start A2212 in Duty Throttle mode: 25% duty (250 permille), CW */
    assert(esc_sl_start_duty(&sl, 250u, 0u, 600u, now_us) == 0);
    assert(sl.state == ESC_SL_ALIGN);
    alarm_us  = sl.next_comm_us;
    has_alarm = sl.comm_scheduled;
    assert(has_alarm && alarm_us == (uint32_t)sl.par.align_ms * 1000u);

    /* Simulate 1.2 seconds in 50 us (20 kHz PWM) steps!
     * During RAMP, rotor tracks forced electrical field; once BEMF develops,
     * ZCD flips cleanly halfway (50%) through each 60-deg step! */
    uint32_t ms_acc_us     = 0u;
    bool     reached_closed = false;

    for (uint32_t step50 = 0u; step50 < 38000u; ++step50) {
        now_us += 50u;
        ms_acc_us += 50u;

        /* Fire TIM2 commutation alarm when due */
        if (has_alarm && (int32_t)(now_us - alarm_us) >= 0) {
            bool set_next = false;
            uint32_t next_a = 0u;
            bool alive = esc_sl_on_comm_timer(&sl, now_us, &set_next, &next_a);
            assert(alive);
            has_alarm = set_next;
            alarm_us  = next_a;
        }

        /* Synthesize ideal LM339 ZCD signal for current step:
         * - First 15% of step: demag spike (noise -> opposite or active, must be blanked!)
         * - 15%..50%: pre-crossing polarity (!expected)
         * - >= 50% of true motor step: post-crossing polarity (expected)
         * In CLOSED_LOOP, motor speeds up toward ~2500 RPM (t_true ~ 570 us @ 25% duty on A2212) */
        if (sl.state == ESC_SL_RAMP || sl.state == ESC_SL_CLOSED) {
            esc_sl_step_info_t info;
            esc_sl_get_step_info(sl.step_idx, sl.dir, &info);
            uint32_t true_step_us = (sl.state == ESC_SL_RAMP) ? sl.t_step_us : 600u;
            if (sl.state == ESC_SL_CLOSED && sl.t_step_us > 600u) {
                /* Gradual mechanical inertia toward 600 us/step */
                true_step_us = sl.t_step_us - (sl.t_step_us - 600u) / 8u;
            }
            uint32_t elapsed = now_us - sl.last_comm_us;
            uint8_t  bit_val;
            if (elapsed < true_step_us / 8u) {
                /* Inject demag flyback glitch (already matches expected -> MUST BE IGNORED by blanking!) */
                bit_val = info.expected_zcd_level;
            } else if (elapsed < true_step_us / 2u) {
                bit_val = (uint8_t)(info.expected_zcd_level ^ 1u);
            } else {
                bit_val = info.expected_zcd_level;
            }
            uint8_t zcd_mask = (uint8_t)(bit_val << info.float_phase);

            uint32_t zcd_alarm = 0u;
            if (esc_sl_on_zcd_sample(&sl, zcd_mask, now_us, &zcd_alarm)) {
                has_alarm = true;
                alarm_us  = zcd_alarm;
            }
        }

        if (ms_acc_us >= 5000u) {
            ms_acc_us -= 5000u;
            esc_sl_tick_ms(&sl, now_us, 5u, 600u);
        }

        if (sl.state == ESC_SL_CLOSED) {
            reached_closed = true;
        }
    }

    assert(reached_closed);
    assert(sl.state == ESC_SL_CLOSED);
    assert(!sl.stall_fault);
    /* Duty must have slewed cleanly to 250 permille (25%) */
    assert(sl.active_duty_pm == 250u);
    /* Mechanical RPM at t_step ~ 600 us on 7-PP A2212: 60e6 / (6 * 600 * 7) = 2380 RPM */
    uint32_t rpm = esc_sl_get_rpm(&sl);
    assert(rpm >= 1800u && rpm <= 3200u);

    /* Now switch live to Closed-Loop Speed PI targeting 3500 RPM (> current ~2380 RPM)
     * -> PI must smoothly increase active_duty_pm above 250! */
    assert(esc_sl_start_rpm(&sl, 3500u, 0u, 600u, now_us) == 0);
    assert(sl.state == ESC_SL_CLOSED); /* No restart needed when already closed-loop same dir! */
    for (int i = 0; i < 40; ++i) {
        now_us += 5000u;
        sl.last_comm_us = now_us - 200u;
        esc_sl_tick_ms(&sl, now_us, 5u, 600u);
    }
    assert(sl.active_duty_pm > 260u && sl.active_duty_pm <= 600u);
}

static void test_stall_desync_detection(void)
{
    esc_sl_t sl;
    esc_sl_init(&sl);
    assert(esc_sl_start_duty(&sl, 200u, 0u, 600u, 0u) == 0);

    /* Force into CLOSED_LOOP and freeze rotor (no ZCD crossings arrive) */
    sl.state        = ESC_SL_CLOSED;
    sl.t_step_us    = 1000u;
    sl.last_comm_us = 10000u;

    /* After 50 ms with zero commutations -> stall_fault MUST trip and stop to IDLE */
    esc_sl_tick_ms(&sl, 60000u, 5u, 600u);
    assert(sl.stall_fault);
    assert(sl.state == ESC_SL_IDLE);
}

static void test_ccw_wraparound_reverse_block_and_param_bounds(void)
{
    esc_sl_t sl;
    esc_sl_init(&sl);

    /* Parameter bounds validation */
    esc_sl_params_t p;
    esc_sl_params_default_a2212(&p);
    assert(esc_sl_params_validate(&p) == 0);
    p.pole_pairs = 0u;
    assert(esc_sl_params_validate(&p) < 0);
    esc_sl_params_default_a2212(&p);
    p.advance_deg = 20u;
    assert(esc_sl_params_validate(&p) < 0);
    esc_sl_params_default_a2212(&p);
    p.ramp_end_us = p.ramp_start_us;
    assert(esc_sl_params_validate(&p) < 0);

    /* Start CCW near 32-bit TIM2 wrap-around (0xFFFF0000 -> crosses 0x00000000!) */
    uint32_t now_us   = 0xFFFF0000u;
    assert(esc_sl_start_duty(&sl, 220u, 1u, 600u, now_us) == 0);
    assert(sl.dir == 1u);
    /* Attempting to reverse to CW while running MUST be rejected! */
    assert(esc_sl_start_duty(&sl, 220u, 0u, 600u, now_us + 100u) < 0);
    assert(esc_sl_start_rpm(&sl, 2500u, 0u, 600u, now_us + 100u) < 0);

    uint32_t alarm_us = sl.next_comm_us;
    bool has_alarm    = sl.comm_scheduled;
    uint32_t ms_acc   = 0u;
    for (uint32_t k = 0u; k < 28000u; ++k) {
        now_us += 50u;
        ms_acc += 50u;
        if (has_alarm && (int32_t)(now_us - alarm_us) >= 0) {
            bool set_next = false;
            uint32_t na   = 0u;
            assert(esc_sl_on_comm_timer(&sl, now_us, &set_next, &na));
            has_alarm = set_next;
            alarm_us  = na;
        }
        if (sl.state == ESC_SL_RAMP || sl.state == ESC_SL_CLOSED) {
            esc_sl_step_info_t info;
            esc_sl_get_step_info(sl.step_idx, sl.dir, &info);
            uint32_t true_step = (sl.state == ESC_SL_RAMP) ? sl.t_step_us : 650u;
            uint32_t elapsed   = now_us - sl.last_comm_us;
            uint8_t bit_val    = (elapsed < true_step / 2u)
                                     ? (uint8_t)(info.expected_zcd_level ^ 1u)
                                     : info.expected_zcd_level;
            uint32_t za = 0u;
            if (esc_sl_on_zcd_sample(&sl, (uint8_t)(bit_val << info.float_phase), now_us, &za)) {
                has_alarm = true;
                alarm_us  = za;
            }
        }
        if (ms_acc >= 5000u) {
            ms_acc -= 5000u;
            esc_sl_tick_ms(&sl, now_us, 5u, 600u);
        }
    }
    assert(sl.state == ESC_SL_CLOSED);
    assert(!sl.stall_fault);
    assert(esc_sl_get_rpm(&sl) >= 1600u);

    /* Consecutive missed ZCD fallback alarms must trip stall_fault */
    bool alive = true;
    for (int m = 0; m < 12 && alive; ++m) {
        bool sn = false;
        uint32_t na = 0u;
        now_us += 2000u;
        alive = esc_sl_on_comm_timer(&sl, now_us, &sn, &na);
    }
    assert(!alive && sl.stall_fault && sl.state == ESC_SL_IDLE);
}

static void test_missed_zcd_must_not_double_t_step_or_fake_lock(void)
{
    esc_sl_t sl;
    esc_sl_init(&sl);
    assert(esc_sl_start_duty(&sl, 180u, 0u, 600u, 0u) == 0);

    /* Put into CLOSED_LOOP at t_step = 1000 us with a prior ZCD timestamp */
    sl.state        = ESC_SL_CLOSED;
    sl.step_idx     = 0u;
    sl.t_step_us    = 1000u;
    sl.last_comm_us = 10000u;
    sl.last_zcd_us  = 9500u;

    /* 1. Static stuck ZCD (already == expected without ever seeing pre-crossing polarity)
     *    MUST NEVER fake-confirm a ZCD lock! Early-ZCD recovery may pull the alarm once
     *    to 0.75 * t_step, while keeping zcd_detected=false & zcd_lock_streak=0 so repeated
     *    stuck steps still trip stall_fault cleanly! */
    esc_sl_step_info_t info;
    esc_sl_get_step_info(sl.step_idx, sl.dir, &info);
    uint8_t stuck_mask = (uint8_t)(info.expected_zcd_level << info.float_phase);
    uint32_t alarm_us  = 0u;
    uint32_t pull_cnt  = 0u;
    for (uint32_t dt = 250u; dt <= 800u; dt += 50u) {
        if (esc_sl_on_zcd_sample(&sl, stuck_mask, sl.last_comm_us + dt, &alarm_us)) {
            pull_cnt++;
            assert(alarm_us == sl.last_comm_us + 750u);
        }
    }
    assert(pull_cnt == 1u);
    assert(!sl.zcd_detected);
    assert(sl.zcd_lock_streak == 0u);

    /* 2. Now simulate a missed-ZCD commutation -> shifts last_zcd_us -> prev2_zcd_us and
     *    clears last_zcd_us so the NEXT valid ZCD measures an exact 120-deg/2 period (NOT 2x)! */
    bool set_next = false;
    uint32_t na   = 0u;
    assert(esc_sl_on_comm_timer(&sl, 11250u, &set_next, &na));
    assert(sl.last_zcd_us == 0u && sl.prev2_zcd_us == 9500u);

    esc_sl_get_step_info(sl.step_idx, sl.dir, &info);
    uint8_t pre_mask  = (uint8_t)((info.expected_zcd_level ^ 1u) << info.float_phase);
    uint8_t post_mask = (uint8_t)(info.expected_zcd_level << info.float_phase);

    /* Pre-crossing at 350 us arms edge detector; post-crossing at 500, 550 us confirms ZCD (filter=2) */
    assert(!esc_sl_on_zcd_sample(&sl, pre_mask, sl.last_comm_us + 350u, &alarm_us));
    assert(sl.zcd_armed);
    assert(!esc_sl_on_zcd_sample(&sl, post_mask, sl.last_comm_us + 500u, &alarm_us));
    assert(esc_sl_on_zcd_sample(&sl, post_mask, sl.last_comm_us + 550u, &alarm_us));

    /* t_step_us MUST remain ~1000 us (NOT inflated to 1250+ us by 2-step span!) */
    assert(sl.t_step_us >= 900u && sl.t_step_us <= 1080u);

    /* 3. Verify V/f Duty Ramp boosts duty smoothly from ramp_duty_pm across ramp */
    esc_sl_init(&sl);
    assert(esc_sl_start_duty(&sl, 200u, 0u, 600u, 0u) == 0);
    bool sa = false;
    uint32_t t = (uint32_t)sl.par.align_ms * 1000u;
    assert(esc_sl_on_comm_timer(&sl, t, &sa, &na));
    assert(sl.state == ESC_SL_RAMP && sl.active_duty_pm == sl.par.ramp_duty_pm);
    uint16_t start_ramp_duty = sl.active_duty_pm;
    for (int step = 0; step < 110 && sl.t_step_us > sl.par.ramp_end_us; ++step) {
        t += sl.t_step_us;
        assert(esc_sl_on_comm_timer(&sl, t, &sa, &na));
    }
    assert(sl.t_step_us == sl.par.ramp_end_us);
    assert(sl.active_duty_pm >= start_ramp_duty + 40u && sl.active_duty_pm <= 170u);
}

/* Reproduces real unloaded A2212 CSV behavior: during open-loop RAMP, unloaded rotor
 * leads optimal 90-deg angle by ~35 deg so ZCD falls before blanking -> Phase-Pull
 * must advance stator into 90-deg alignment and lock CLOSED_LOOP cleanly! */
static void test_unloaded_leading_rotor_phase_pull_handover(void)
{
    esc_sl_t sl;
    esc_sl_init(&sl);
    assert(esc_sl_start_duty(&sl, 160u, 0u, 600u, 0u) == 0);

    /* Fast-forward to ramp_end (1400 us/step) with physical rotor angle leading by 25 deg
     * (so BEMF ZCD occurs only 5 deg = 117 us into step, right inside blanking!) */
    sl.state          = ESC_SL_RAMP;
    sl.step_idx       = 0u;
    sl.t_step_us      = sl.par.ramp_end_us;
    sl.last_comm_us   = 500000u;
    sl.next_comm_us   = 500000u + sl.t_step_us;
    sl.comm_scheduled = true;

    /* Continuous physical rotor angle (degrees, 60 deg per 1400 us = 0.04286 deg/us).
     * Ideal ZCD for step s is at theta_r == s * 60 + 30 deg.
     * Start rotor 25 deg AHEAD of ideal (at +25 deg instead of 0 deg) so ZCD happens at +5 deg! */
    double theta_r_deg = 25.0;
    uint32_t now_us    = 500000u;
    uint32_t alarm_us  = sl.next_comm_us;
    bool has_alarm     = true;
    int32_t step_total = 0;

    for (uint32_t k = 0u; k < 2000u; ++k) {
        now_us += 50u;
        theta_r_deg += (60.0 / 1400.0) * 50.0;

        if (has_alarm && (int32_t)(now_us - alarm_us) >= 0) {
            bool sn = false;
            uint32_t na = 0u;
            assert(esc_sl_on_comm_timer(&sl, now_us, &sn, &na));
            has_alarm = sn;
            alarm_us  = na;
            step_total++;
        }

        /* Compute true BEMF polarity from continuous rotor angle vs current step's ZCD angle */
        esc_sl_step_info_t info;
        esc_sl_get_step_info(sl.step_idx, sl.dir, &info);
        double zcd_angle = (double)step_total * 60.0 + 30.0;
        uint8_t bit_val  = (theta_r_deg >= zcd_angle)
                               ? info.expected_zcd_level
                               : (uint8_t)(info.expected_zcd_level ^ 1u);
        uint32_t za = 0u;
        if (esc_sl_on_zcd_sample(&sl, (uint8_t)(bit_val << info.float_phase), now_us, &za)) {
            has_alarm = true;
            alarm_us  = za;
        }
        if (sl.state == ESC_SL_CLOSED && sl.zcd_lock_streak >= 6u) {
            break;
        }
    }

    assert(sl.state == ESC_SL_CLOSED);
    assert(!sl.stall_fault);
    assert(sl.zcd_lock_streak >= 6u);
}

static double wrap_deg_180(double d)
{
    while (d > 180.0) {
        d -= 360.0;
    }
    while (d < -180.0) {
        d += 360.0;
    }
    return d;
}

typedef struct {
    esc_sl_state_t final_state;
    bool           stall_fault;
    uint32_t       closed_steps;
    uint32_t       est_rpm;
    double         true_rpm;
} a2212_sim_res_t;

static a2212_sim_res_t run_a2212_plant(double demag_even_us, double demag_odd_us,
                                       double off_u_mv, double off_v_mv, double off_w_mv,
                                       uint16_t target_duty_pm, bool stuck_zcd, uint32_t max_ticks)
{
    esc_sl_t sl;
    esc_sl_init(&sl);
    assert(esc_sl_start_duty(&sl, target_duty_pm, 0u, 600u, 0u) == 0);

    const double pi     = 3.14159265358979323846;
    const double vbus   = 12.07;
    const double vf     = 0.85;
    const double kv     = 1000.0;
    const double kt     = 60.0 / (2.0 * pi * kv);
    const double j_bell = 2.5e-6;
    const double r_loop = 0.25;
    const double rc_a   = 50.0 / (50.0 + 16.2);

    double   theta_e = 40.0;
    double   omega_m = 0.0;
    double   rc_mv   = 0.0;
    uint32_t now_us  = 0u;
    uint32_t alarm   = sl.next_comm_us;
    bool     has_a   = sl.comm_scheduled;
    uint32_t ms_acc  = 0u;
    uint32_t c_steps = 0u;

    for (uint32_t tk = 0u; tk < max_ticks; ++tk) {
        now_us += 50u;
        ms_acc += 50u;

        if (has_a && (int32_t)(now_us - alarm) >= 0) {
            bool sn = false;
            uint32_t na = 0u;
            if (!esc_sl_on_comm_timer(&sl, now_us, &sn, &na)) {
                break;
            }
            if (sl.state == ESC_SL_CLOSED) {
                c_steps++;
            }
            has_a = sn;
            alarm = na;
        }

        double duty  = (double)sl.active_duty_pm / 1000.0;
        double v_eff = (sl.state != ESC_SL_IDLE) ? (duty * vbus - (1.0 - duty) * vf) : 0.0;
        if (v_eff < 0.0) {
            v_eff = 0.0;
        }
        double stator_deg = (double)sl.step_idx * 60.0 + 120.0;
        for (int sub = 0; sub < 5; ++sub) {
            const double h = 10e-6;
            double dth = wrap_deg_180(stator_deg - theta_e) * (pi / 180.0);
            double rpm_t = omega_m * 60.0 / (2.0 * pi);
            double i_ph = (v_eff - (rpm_t / kv) * sin(dth)) / r_loop;
            if (i_ph > 25.0) {
                i_ph = 25.0;
            } else if (i_ph < -25.0) {
                i_ph = -25.0;
            }
            double drag = 1.5e-6 * omega_m + (omega_m > 0.1 ? 0.0008 : 0.0);
            omega_m += ((kt * i_ph * sin(dth) - drag) / j_bell) * h;
            theta_e += (omega_m * 7.0 * (180.0 / pi)) * h;
            while (theta_e >= 360.0) {
                theta_e -= 360.0;
            }
            while (theta_e < 0.0) {
                theta_e += 360.0;
            }
        }

        if (sl.state == ESC_SL_RAMP || sl.state == ESC_SL_CLOSED) {
            esc_sl_step_info_t info;
            esc_sl_get_step_info(sl.step_idx, sl.dir, &info);
            uint32_t el  = now_us - sl.last_comm_us;
            double demag = ((sl.step_idx & 1u) == 0u) ? demag_even_us : demag_odd_us;
            double phi   = wrap_deg_180(theta_e - ((double)sl.step_idx * 60.0 + 30.0));
            double ep    = fabs(omega_m * 60.0 / (2.0 * pi)) / (2.0 * kv);
            double frac  = phi / 30.0;
            if (frac > 1.0) {
                frac = 1.0;
            } else if (frac < -1.0) {
                frac = -1.0;
            }
            double e_fl = ((sl.step_idx & 1u) == 1u) ? (ep * frac) : (-ep * frac);
            double off  = (info.float_phase == 0u) ? off_u_mv
                          : ((info.float_phase == 1u) ? off_v_mv : off_w_mv);
            double raw  = e_fl * 108.0 + off;
            if ((double)el < demag) {
                raw = (info.expected_zcd_level == 1u) ? +400.0 : -400.0;
            }
            rc_mv += rc_a * (raw - rc_mv);
            uint8_t bit = stuck_zcd ? 1u : ((rc_mv >= 0.0) ? 1u : 0u);
            uint32_t za = 0u;
            if (esc_sl_on_zcd_sample(&sl, (uint8_t)(bit << info.float_phase), now_us, &za)) {
                has_a = true;
                alarm = za;
            }
        }

        if (ms_acc >= 5000u) {
            ms_acc -= 5000u;
            esc_sl_tick_ms(&sl, now_us, 5u, 600u);
            if (sl.stall_fault) {
                break;
            }
        }
    }

    a2212_sim_res_t res;
    res.final_state  = sl.state;
    res.stall_fault  = sl.stall_fault;
    res.closed_steps = c_steps;
    res.est_rpm      = esc_sl_get_rpm(&sl);
    res.true_rpm     = omega_m * 60.0 / (2.0 * pi);
    return res;
}

/* Reproduces real-board v2.3 failure: +/-25 mV LM339/divider asymmetry or 220 us even-step demag
 * caused handover t_step corruption + early-ZCD positive-feedback Miss:8 stall. */
static void test_closed_loop_asymmetric_offset_and_demag_resilience(void)
{
    /* 1. +25 mV comparator offset -> must stay locked in CLOSED_LOOP with accurate RPM */
    a2212_sim_res_t r_pos = run_a2212_plant(120.0, 40.0, +25.0, +25.0, +25.0, 160u, false, 40000u);
    assert(r_pos.final_state == ESC_SL_CLOSED && !r_pos.stall_fault);
    assert(r_pos.closed_steps >= 800u);
    assert(fabs((double)r_pos.est_rpm - r_pos.true_rpm) < 120.0);

    /* 2. -25 mV comparator offset -> must stay locked in CLOSED_LOOP with accurate RPM */
    a2212_sim_res_t r_neg = run_a2212_plant(120.0, 40.0, -25.0, -25.0, -25.0, 160u, false, 40000u);
    assert(r_neg.final_state == ESC_SL_CLOSED && !r_neg.stall_fault);
    assert(r_neg.closed_steps >= 800u);
    assert(fabs((double)r_neg.est_rpm - r_neg.true_rpm) < 120.0);

    /* 3. Long even-step demag (220 us) -> Phase-Pull must NOT false-trigger before demag ends */
    a2212_sim_res_t r_dem = run_a2212_plant(220.0, 50.0, 0.0, 0.0, 0.0, 160u, false, 40000u);
    assert(r_dem.final_state == ESC_SL_CLOSED && !r_dem.stall_fault);
    assert(r_dem.closed_steps >= 800u);

    /* 4. Per-phase C17/C22/C23 mismatch (+20/-18/+12 mV) + 25% unloaded acceleration */
    a2212_sim_res_t r_cap = run_a2212_plant(140.0, 50.0, +20.0, -18.0, +12.0, 250u, false, 40000u);
    assert(r_cap.final_state == ESC_SL_CLOSED && !r_cap.stall_fault);
    assert(r_cap.closed_steps >= 1200u);
    assert(fabs((double)r_cap.est_rpm - r_cap.true_rpm) < 150.0);

    /* 5. Safety negative check: permanently stuck ZCD pin MUST trip stall_fault! */
    a2212_sim_res_t r_stk = run_a2212_plant(120.0, 40.0, 0.0, 0.0, 0.0, 160u, true, 40000u);
    assert(r_stk.stall_fault && r_stk.final_state == ESC_SL_IDLE);
}

static void test_v25_optimal_defaults_and_high_rpm_headroom(void)
{
    esc_sl_params_t p;
    esc_sl_params_default_a2212(&p);
    assert(p.pole_pairs == 7u);
    assert(p.align_duty_pm == 75u);
    assert(p.ramp_duty_pm == 90u);
    assert(p.ramp_start_us == 13000u);
    assert(p.ramp_end_us == 1400u);
    assert(p.advance_deg == 10u);
    assert(p.pi_kp_milli == 28u);
    assert(p.pi_ki_milli == 145u);

    /* High-RPM stability test (~6800 RPM, t_step ~ 210 us @ 20 kHz 50 us polling):
     * Must smoothly drop zcd_filter to 1 below 280 us and stay locked without stalling! */
    a2212_sim_res_t r_hi = run_a2212_plant(40.0, 20.0, +10.0, -8.0, +6.0, 600u, false, 70000u);
    assert(r_hi.final_state == ESC_SL_CLOSED && !r_hi.stall_fault);
    assert(r_hi.est_rpm >= 6000u);
}

int main(void)
{
    test_step_table_and_zcd_polarity();
    test_virtual_a2212_align_ramp_to_closed_loop_and_speed_pi();
    test_stall_desync_detection();
    test_ccw_wraparound_reverse_block_and_param_bounds();
    test_missed_zcd_must_not_double_t_step_or_fake_lock();
    test_unloaded_leading_rotor_phase_pull_handover();
    test_closed_loop_asymmetric_offset_and_demag_resilience();
    test_v25_optimal_defaults_and_high_rpm_headroom();
    printf("PASS: test_esc_sensorless (8 suites, incl. v2.5 optimal defaults & high-RPM)\n");
    return 0;
}
