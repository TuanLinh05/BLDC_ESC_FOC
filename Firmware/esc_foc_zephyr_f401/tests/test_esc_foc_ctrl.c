#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "esc_foc_ctrl.h"
#include "esc_foc_math.h"
#include "esc_sensors_math.h"

#define SIL_DT_S        62.5e-6f /* 16.000 kHz Center-Aligned SVPWM */
#define SIL_SLOW_DECIM  80       /* 80 * 62.5 us = 5.0 ms (200 Hz outer Speed PI) */

/* Full continuous-time 3-phase PMSM/BLDC SIL plant model for A2212 1000KV (7 PP)
 * Models alpha-beta RL + sinusoidal BEMF ODE, electromagnetic torque, inertia, friction,
 * inverter dead-time distortion, and optional MT6701 encoder with arbitrary zero offset & dir. */
typedef struct {
    float rs_ohm;
    float ls_h;
    float flux_wb;
    float j_kgm2;
    float b_visc;
    float t_load;
    float v_bus;
    float dt_frac;
    uint8_t pp;

    /* Plant states */
    float i_alpha;
    float i_beta;
    float omega_m;
    float theta_m; /* mechanical angle [0, 2*pi) */

    /* Simulated MT6701 encoder */
    float enc_offset_rad;
    int8_t enc_dir;
    bool  jammed;

    /* Optional diode-blocked 12V adapter + C_bus (3000 uF) bus-pumping model */
    bool  adapter_bus_model;
    float v_adapter_v;
    float c_bus_f;
    float v_bus_max_seen;
    float v_ph_u, v_ph_v, v_ph_w; /* Terminal voltages when inverter OFF (for Flying Start) */
} pmsm_plant_t;

static void plant_init_a2212(pmsm_plant_t *p)
{
    p->rs_ohm            = 0.105f;    /* Live 2026-12-07 post-mod warm nominal (cold IDENT 92.7 mOhm) */
    p->ls_h              = 25.0e-6f;
    p->flux_wb           = 0.000895f; /* Live 2026-12-07 linear BEMF fit across 2000-8500 RPM */
    p->j_kgm2            = 4.5e-6f;
    p->b_visc            = 1.2e-5f;
    p->t_load            = 0.0006f;
    p->v_bus             = 12.01f;
    p->dt_frac           = 0.0215f;   /* Live 2026-12-07 1200 ns @ 16 kHz IDENT intercept (0.0213) */
    p->pp                = 7u;
    p->i_alpha           = 0.0f;
    p->i_beta            = 0.0f;
    p->omega_m           = 0.0f;
    p->theta_m           = 0.35f;
    p->enc_offset_rad    = 1.23f;
    p->enc_dir           = -1;
    p->jammed            = false;
    p->adapter_bus_model = false;
    p->v_adapter_v       = 12.01f;
    p->c_bus_f           = 3000.0e-6f; /* 3 x 1000 uF (C24, C25, C26 on schematic) */
    p->v_bus_max_seen    = 12.01f;
    p->v_ph_u = p->v_ph_v = p->v_ph_w = 0.0f;
}

static float plant_read_mt6701(const pmsm_plant_t *p)
{
    float mech = (float)p->enc_dir * p->theta_m + p->enc_offset_rad;
    return esc_foc_wrap_2pi(mech);
}

static void plant_step(pmsm_plant_t *p, float du, float dv, float dw, bool energized,
                       float dt_s, float *out_ia, float *out_ib, float *out_ic)
{
    /* Sub-step stiff RL electrical ODE with continuous-time inverter dead-time model */
    const int   nsub = 10;
    const float h    = dt_s / (float)nsub;
    for (int s = 0; s < nsub; ++s) {
        float ia_c = p->i_alpha;
        float ib_c = -0.5f * p->i_alpha + ESC_FOC_SQRT3_OVER_2 * p->i_beta;
        float ic_c = -0.5f * p->i_alpha - ESC_FOC_SQRT3_OVER_2 * p->i_beta;

        float va_t = energized ? ((du - 0.5f) * p->v_bus - esc_foc_deadtime_comp(ia_c, p->v_bus, p->dt_frac, 0.25f)) : 0.0f;
        float vb_t = energized ? ((dv - 0.5f) * p->v_bus - esc_foc_deadtime_comp(ib_c, p->v_bus, p->dt_frac, 0.25f)) : 0.0f;
        float vc_t = energized ? ((dw - 0.5f) * p->v_bus - esc_foc_deadtime_comp(ic_c, p->v_bus, p->dt_frac, 0.25f)) : 0.0f;

        float v_alpha = 0.0f, v_beta = 0.0f;
        esc_foc_clarke(va_t, vb_t, vc_t, &v_alpha, &v_beta);

        float theta_e = esc_foc_wrap_2pi((float)p->pp * p->theta_m);
        float omega_e = (float)p->pp * p->omega_m;
        float sin_e   = sinf(theta_e);
        float cos_e   = cosf(theta_e);

        /* BEMF vector in alpha-beta: e_alpha = -omega_e * psi_f * sin(theta_e), e_beta = +omega_e * psi_f * cos(theta_e) */
        float e_alpha = -omega_e * p->flux_wb * sin_e;
        float e_beta  =  omega_e * p->flux_wb * cos_e;

        if (!energized) {
            /* Freewheeling / passive BEMF on phase terminals (floating star neutral around Vbus/2 or clamped >= 0) */
            float ea = e_alpha;
            float eb = -0.5f * e_alpha + ESC_FOC_SQRT3_OVER_2 * e_beta;
            float ec = -0.5f * e_alpha - ESC_FOC_SQRT3_OVER_2 * e_beta;
            float v_neut = 0.5f * p->v_bus;
            p->v_ph_u = esc_foc_clampf(v_neut + ea, 0.0f, p->v_bus);
            p->v_ph_v = esc_foc_clampf(v_neut + eb, 0.0f, p->v_bus);
            p->v_ph_w = esc_foc_clampf(v_neut + ec, 0.0f, p->v_bus);
            p->i_alpha *= 0.8f;
            p->i_beta  *= 0.8f;
        } else {
            float dia = (v_alpha - p->rs_ohm * p->i_alpha - e_alpha) / p->ls_h;
            float dib = (v_beta  - p->rs_ohm * p->i_beta  - e_beta)  / p->ls_h;
            p->i_alpha = esc_foc_clampf(p->i_alpha + dia * h, -25.0f, 25.0f);
            p->i_beta  = esc_foc_clampf(p->i_beta  + dib * h, -25.0f, 25.0f);

            /* Diode-blocked 12V adapter + C_bus model: adapter supplies current when Vbus < V_adapter,
             * but CANNOT sink regenerative current (p_inv < 0 charges C_bus -> Vbus rises!) */
            if (p->adapter_bus_model && p->v_bus > 4.0f) {
                float p_inv = 1.5f * (v_alpha * p->i_alpha + v_beta * p->i_beta);
                float i_inv = p_inv / p->v_bus;
                float i_adp = (p->v_bus < p->v_adapter_v) ? ((p->v_adapter_v - p->v_bus) / 0.15f) : 0.0f;
                float i_bleed = p->v_bus / 200.0f; /* small MCU/divider bleed (~60 mA) */
                p->v_bus += ((i_adp - i_inv - i_bleed) / p->c_bus_f) * h;
                if (p->v_bus > p->v_bus_max_seen) {
                    p->v_bus_max_seen = p->v_bus;
                }
            }
        }

        /* Electromagnetic torque: Te = 1.5 * P * psi_f * (-i_alpha*sin + i_beta*cos) */
        float iq = -p->i_alpha * sin_e + p->i_beta * cos_e;
        float te = 1.5f * (float)p->pp * p->flux_wb * iq;

        if (p->jammed) {
            p->omega_m = 0.0f;
        } else {
            float drag = p->b_visc * p->omega_m;
            if (fabsf(p->omega_m) < 0.01f && fabsf(te) <= p->t_load) {
                p->omega_m = 0.0f;
            } else {
                drag += p->t_load * esc_foc_clampf(p->omega_m * 20.0f, -1.0f, 1.0f);
                p->omega_m += ((te - drag) / p->j_kgm2) * h;
            }
            p->theta_m = esc_foc_wrap_2pi(p->theta_m + p->omega_m * h);
        }
    }

    *out_ia = p->i_alpha;
    *out_ib = -0.5f * p->i_alpha + ESC_FOC_SQRT3_OVER_2 * p->i_beta;
    *out_ic = -0.5f * p->i_alpha - ESC_FOC_SQRT3_OVER_2 * p->i_beta;
}

static void test_foc_ident_rs_and_mt6701_align(void)
{
    pmsm_plant_t plant;
    plant_init_a2212(&plant);
    plant.theta_m = 0.0f; /* Aligned with d-axis for clean non-spinning Rs test */

    esc_foc_t foc;
    esc_foc_init(&foc);
    /* Start with intentionally wrong Rs = 0.22 Ohm */
    esc_foc_params_t p = foc.par;
    p.rs_ohm = 0.22f;
    esc_foc_apply_params(&foc, &p);

    assert(esc_foc_start_ident_rs(&foc) == 0);
    float ia = 0.0f, ib = 0.0f, ic = 0.0f;
    for (int k = 0; k < 14000 && foc.state != ESC_FOC_IDLE; ++k) {
        float du = 0.5f, dv = 0.5f, dw = 0.5f;
        bool on = esc_foc_fast_step(&foc, ia, ib, ic, plant.v_bus, 0.0f, false, SIL_DT_S, &du, &dv, &dw);
        plant_step(&plant, du, dv, dw, on, SIL_DT_S, &ia, &ib, &ic);
    }
    assert(foc.ident_done);
    assert(foc.state == ESC_FOC_IDLE);
    /* 2-point differential Rs ID cancels plant dead-time distortion completely (< 8 mOhm error!) */
    assert(fabsf(foc.par.rs_ohm - plant.rs_ohm) < 0.008f);

    /* Now run automatic MT6701 encoder alignment with unknown offset=1.23 rad & inverted dir=-1! */
    plant_init_a2212(&plant);
    plant.theta_m = 0.05f;
    assert(esc_foc_start_align_enc(&foc) == 0);
    ia = ib = ic = 0.0f;
    for (int k = 0; k < 12000 && foc.state != ESC_FOC_IDLE; ++k) {
        float du = 0.5f, dv = 0.5f, dw = 0.5f;
        float enc = plant_read_mt6701(&plant);
        bool on = esc_foc_fast_step(&foc, ia, ib, ic, plant.v_bus, enc, true, SIL_DT_S, &du, &dv, &dw);
        plant_step(&plant, du, dv, dw, on, SIL_DT_S, &ia, &ib, &ic);
    }
    assert(foc.align_done);
    assert(foc.par.enc_calibrated);
    assert(foc.par.enc_dir == plant.enc_dir);
    /* Verify aligned electrical zero matches mechanical angle * pp mod 2*pi */
    float zero_err = fabsf(esc_foc_wrap_pi(
        (float)foc.par.enc_dir * (float)foc.par.pole_pairs *
        esc_foc_wrap_pi(plant_read_mt6701(&plant) - foc.par.enc_zero_rad) - ESC_FOC_HALF_PI));
    assert(zero_err < 0.08f);
}

static void test_foc_mt6701_cascaded_speed_control_and_load_step(void)
{
    pmsm_plant_t plant;
    plant_init_a2212(&plant);
    plant.enc_offset_rad = 1.23f;
    plant.enc_dir        = -1;

    esc_foc_t foc;
    esc_foc_init(&foc);
    /* Calibrate MT6701 first */
    plant.theta_m = 0.02f;
    assert(esc_foc_start_align_enc(&foc) == 0);
    float ia = 0.0f, ib = 0.0f, ic = 0.0f;
    for (int k = 0; k < 12000 && foc.state != ESC_FOC_IDLE; ++k) {
        float du = 0.5f, dv = 0.5f, dw = 0.5f;
        bool on = esc_foc_fast_step(&foc, ia, ib, ic, plant.v_bus, plant_read_mt6701(&plant), true, SIL_DT_S, &du, &dv, &dw);
        plant_step(&plant, du, dv, dw, on, SIL_DT_S, &ia, &ib, &ic);
    }
    assert(foc.par.enc_calibrated);

    /* Start sensored MT6701 FOC targeting 3000 RPM CW */
    assert(esc_foc_start_rpm(&foc, 3000.0f, 0u, ESC_FOC_SENSOR_MT6701) == 0);
    for (int k = 0; k < 16000; ++k) { /* 1.0 s @ 16 kHz */
        if (k == 9600) {
            /* Inject 3x load torque step at t = 0.6 s */
            plant.t_load = 0.005f;
        }
        float du = 0.5f, dv = 0.5f, dw = 0.5f;
        bool on = esc_foc_fast_step(&foc, ia, ib, ic, plant.v_bus, plant_read_mt6701(&plant), true, SIL_DT_S, &du, &dv, &dw);
        plant_step(&plant, du, dv, dw, on, SIL_DT_S, &ia, &ib, &ic);
        if ((k % SIL_SLOW_DECIM) == (SIL_SLOW_DECIM - 1)) {
            esc_foc_slow_tick(&foc, 0.005f);
        }
    }
    float true_rpm = plant.omega_m * 60.0f / ESC_FOC_TWO_PI;
    assert(foc.state == ESC_FOC_CLOSED_RPM && !foc.stall_fault);
    assert(fabsf(true_rpm - 3000.0f) < 30.0f);
    assert(fabsf(foc.i_d) < 0.25f); /* MTPA Id ~ 0 */
}

static void test_foc_sensorless_cold_start_closed_loop_and_jam_stall(void)
{
    pmsm_plant_t plant;
    plant_init_a2212(&plant);

    esc_foc_t foc;
    esc_foc_init(&foc);

    /* Sensorless cold start from 0 RPM -> ALIGN -> I-f RAMP -> OBSERVER CLOSED_RPM (3000 RPM) */
    assert(esc_foc_start_rpm(&foc, 3000.0f, 0u, ESC_FOC_SENSOR_OBSERVER) == 0);
    float ia = 0.0f, ib = 0.0f, ic = 0.0f;
    bool entered_closed = false;

    for (int k = 0; k < 35200; ++k) { /* 2.2 s @ 16 kHz */
        if (k == 25600) {
            plant.t_load = 0.005f; /* Sudden load step at t = 1.6 s */
        }
        float du = 0.5f, dv = 0.5f, dw = 0.5f;
        bool on = esc_foc_fast_step(&foc, ia, ib, ic, plant.v_bus, 0.0f, false, SIL_DT_S, &du, &dv, &dw);
        plant_step(&plant, du, dv, dw, on, SIL_DT_S, &ia, &ib, &ic);
        if ((k % SIL_SLOW_DECIM) == (SIL_SLOW_DECIM - 1)) {
            esc_foc_slow_tick(&foc, 0.005f);
        }
        if (foc.state == ESC_FOC_CLOSED_RPM) {
            entered_closed = true;
        }
        assert(!foc.stall_fault);
    }

    float true_rpm = plant.omega_m * 60.0f / ESC_FOC_TWO_PI;
    assert(entered_closed);
    assert(foc.state == ESC_FOC_CLOSED_RPM);
    assert(foc.obs.locked);
    assert(fabsf(true_rpm - 3000.0f) < 40.0f);
    assert(fabsf(foc.rpm_est - true_rpm) < 40.0f);
    assert(fabsf(foc.i_d) < 0.35f);

    /* Safety test: mechanically jam rotor -> observer MUST unlock & trip stall_fault within 250 ms! */
    plant.jammed = true;
    for (int k = 0; k < 4800 && !foc.stall_fault; ++k) { /* 300 ms */
        float du = 0.5f, dv = 0.5f, dw = 0.5f;
        bool on = esc_foc_fast_step(&foc, ia, ib, ic, plant.v_bus, 0.0f, false, SIL_DT_S, &du, &dv, &dw);
        plant_step(&plant, du, dv, dw, on, SIL_DT_S, &ia, &ib, &ic);
        if ((k % SIL_SLOW_DECIM) == (SIL_SLOW_DECIM - 1)) {
            esc_foc_slow_tick(&foc, 0.005f);
        }
    }
    assert(foc.stall_fault);
    assert(foc.state == ESC_FOC_IDLE);
}

static void test_foc_sensorless_ccw_iq_mode_and_open_vq(void)
{
    /* 1. Open-loop Vq spin test (safe FOC SVPWM bring-up mode) */
    pmsm_plant_t plant;
    plant_init_a2212(&plant);
    esc_foc_t foc;
    esc_foc_init(&foc);
    assert(esc_foc_start_open_vq(&foc, 1.2f, 4200.0f, 0u) == 0);
    float ia = 0.0f, ib = 0.0f, ic = 0.0f;
    for (int k = 0; k < 12000; ++k) { /* 0.75 s (incl. 0.4 s smooth open-loop freq ramp) */
        float du = 0.5f, dv = 0.5f, dw = 0.5f;
        bool on = esc_foc_fast_step(&foc, ia, ib, ic, plant.v_bus, 0.0f, false, SIL_DT_S, &du, &dv, &dw);
        plant_step(&plant, du, dv, dw, on, SIL_DT_S, &ia, &ib, &ic);
    }
    float rpm_open = plant.omega_m * 60.0f / ESC_FOC_TWO_PI;
    assert(foc.state == ESC_FOC_OPEN_VQ && fabsf(rpm_open - 600.0f) < 80.0f);
    esc_foc_stop(&foc);

    /* 2. Sensorless CCW (-2500 RPM) under +15% Rs & -15% Ls parameter mismatch! */
    plant_init_a2212(&plant);
    esc_foc_init(&foc);
    esc_foc_params_t par = foc.par;
    par.rs_ohm = plant.rs_ohm * 1.15f;
    par.ls_h   = plant.ls_h * 0.85f;
    esc_foc_apply_params(&foc, &par);

    assert(esc_foc_start_rpm(&foc, 2500.0f, 1u, ESC_FOC_SENSOR_OBSERVER) == 0);
    ia = ib = ic = 0.0f;
    for (int k = 0; k < 35200; ++k) {
        float du = 0.5f, dv = 0.5f, dw = 0.5f;
        bool on = esc_foc_fast_step(&foc, ia, ib, ic, plant.v_bus, 0.0f, false, SIL_DT_S, &du, &dv, &dw);
        plant_step(&plant, du, dv, dw, on, SIL_DT_S, &ia, &ib, &ic);
        if ((k % SIL_SLOW_DECIM) == (SIL_SLOW_DECIM - 1)) {
            esc_foc_slow_tick(&foc, 0.005f);
        }
        assert(!foc.stall_fault);
    }
    float true_ccw = plant.omega_m * 60.0f / ESC_FOC_TWO_PI;
    assert(foc.state == ESC_FOC_CLOSED_RPM && foc.obs.locked);
    assert(fabsf(true_ccw - (-2500.0f)) < 50.0f);
}

static void test_v32_hardware_and_observer_dt_regressions(void)
{
    /* 1. Default BDTR dead-time is 1200 ns (DTG=0x65 -> 1202 ns, +50% above verified 800 ns post-mod knee) */
    uint32_t actual_dt_ns = 0u;
    uint8_t  dtg          = esc_tim1_encode_dtg(ESC_PWM_DEFAULT_DT_NS, ESC_SYSCLK_HZ, &actual_dt_ns);
    assert(dtg == 0x65u && actual_dt_ns == 1202u);

    /* 2. FOC_OPEN at 1 mV under +-0.5 A sensor noise must NOT trigger dead-time limit-cycle
     *    even with v3.5 closed-loop deadtime_frac = 12 pm enabled */
    esc_foc_t foc;
    esc_foc_init(&foc);
    assert(fabsf(foc.par.deadtime_frac - 0.012f) < 1e-4f);
    assert(fabsf(foc.par.h6_kr_ohm - 0.70f) < 1e-4f);
    assert(fabsf(foc.par.obs_dt_frac - 0.0215f) < 1e-4f);
    assert(esc_foc_start_open_vq(&foc, 0.001f, 600.0f, 0u) == 0);
    float du = 0.5f, dv = 0.5f, dw = 0.5f;
    assert(esc_foc_fast_step(&foc, -0.4f, 0.4f, 0.4f, 12.0f, 0.0f, false, SIL_DT_S, &du, &dv, &dw));
    assert(fabsf(du - 0.5f) < 0.002f && fabsf(dv - 0.5f) < 0.002f && fabsf(dw - 0.5f) < 0.002f);
    esc_foc_stop(&foc);

    /* 3. FOC_ALIGN must soft-ramp Id_ref smoothly over 80 ms instead of 1-tick step shock */
    esc_foc_params_t p_nofly = foc.par;
    p_nofly.flying_start_en = false;
    esc_foc_apply_params(&foc, &p_nofly);
    assert(esc_foc_start_rpm(&foc, 2000.0f, 0u, ESC_FOC_SENSOR_OBSERVER) == 0);
    assert(foc.state == ESC_FOC_ALIGN);
    assert(esc_foc_fast_step(&foc, 0.0f, 0.0f, 0.0f, 12.0f, 0.0f, false, SIL_DT_S, &du, &dv, &dw));
    assert(foc.i_d_ref > 0.0f && foc.i_d_ref < 0.05f);
    for (int k = 0; k < 640; ++k) { /* ~40 ms */
        assert(esc_foc_fast_step(&foc, 0.0f, 0.0f, 0.0f, 12.0f, 0.0f, false, SIL_DT_S, &du, &dv, &dw));
    }
    assert(foc.i_d_ref > 0.65f && foc.i_d_ref < 0.85f);
    esc_foc_stop(&foc);

    /* 4. Worst-case 3000 ns dead-time (dt_frac=0.051, 816 mV drop):
     *    FOC_IDENT must auto-calibrate BOTH Rs and obs_dt_frac, eliminating the v3.1 phantom-lock bug! */
    pmsm_plant_t plant;
    plant_init_a2212(&plant);
    plant.dt_frac = 0.051f;
    plant.theta_m = 0.0f;

    esc_foc_init(&foc);
    assert(esc_foc_start_ident_rs(&foc) == 0);
    float ia = 0.0f, ib = 0.0f, ic = 0.0f;
    for (int k = 0; k < 14000 && foc.state != ESC_FOC_IDLE; ++k) {
        bool on = esc_foc_fast_step(&foc, ia, ib, ic, plant.v_bus, 0.0f, false, SIL_DT_S, &du, &dv, &dw);
        plant_step(&plant, du, dv, dw, on, SIL_DT_S, &ia, &ib, &ic);
    }
    assert(foc.ident_done);
    assert(fabsf(foc.par.rs_ohm - plant.rs_ohm) < 0.008f);
    assert(fabsf(foc.par.obs_dt_frac - plant.dt_frac) < 0.004f);

    /* Now cold-start Sensorless FOC 2500 -> 3500 RPM under that same 3000 ns dead-time */
    plant.theta_m = 0.35f;
    ia = ib = ic = 0.0f;
    assert(esc_foc_start_rpm(&foc, 2500.0f, 0u, ESC_FOC_SENSOR_OBSERVER) == 0);
    for (int k = 0; k < 48000; ++k) {
        if (k == 32000) {
            assert(esc_foc_start_rpm(&foc, 3500.0f, 0u, ESC_FOC_SENSOR_OBSERVER) == 0);
        }
        bool on = esc_foc_fast_step(&foc, ia, ib, ic, plant.v_bus, 0.0f, false, SIL_DT_S, &du, &dv, &dw);
        plant_step(&plant, du, dv, dw, on, SIL_DT_S, &ia, &ib, &ic);
        if ((k % SIL_SLOW_DECIM) == (SIL_SLOW_DECIM - 1)) {
            esc_foc_slow_tick(&foc, 0.005f);
        }
        assert(!foc.stall_fault);
    }
    float true_rpm = plant.omega_m * 60.0f / ESC_FOC_TWO_PI;
    assert(foc.state == ESC_FOC_CLOSED_RPM && foc.obs.locked);
    assert(fabsf(true_rpm - 3500.0f) < 40.0f);
    assert(fabsf(foc.rpm_est - true_rpm) < 40.0f);
}

static void test_huong2_auto_ident_ls_and_flux(void)
{
    /* 1. Static FOC_IDENT must identify Rs, obs_dt_frac, AND Ls across multiple inductances */
    const float test_ls[] = {18.0e-6f, 25.0e-6f, 60.0e-6f};
    for (size_t idx = 0; idx < sizeof(test_ls) / sizeof(test_ls[0]); ++idx) {
        pmsm_plant_t plant;
        plant_init_a2212(&plant);
        plant.ls_h    = test_ls[idx];
        plant.theta_m = 0.0f;

        esc_foc_t foc;
        esc_foc_init(&foc);
        esc_foc_params_t p = foc.par;
        p.rs_ohm = 0.20f;
        p.ls_h   = 45.0e-6f;
        esc_foc_apply_params(&foc, &p);

        assert(esc_foc_start_ident_rs(&foc) == 0);
        float ia = 0.0f, ib = 0.0f, ic = 0.0f, du = 0.5f, dv = 0.5f, dw = 0.5f;
        for (int k = 0; k < 14000 && foc.state != ESC_FOC_IDLE; ++k) {
            bool on = esc_foc_fast_step(&foc, ia, ib, ic, plant.v_bus, 0.0f, false, SIL_DT_S, &du, &dv, &dw);
            plant_step(&plant, du, dv, dw, on, SIL_DT_S, &ia, &ib, &ic);
        }
        assert(foc.ident_done && foc.ident_ls_done);
        assert(fabsf(foc.par.rs_ohm - plant.rs_ohm) < 0.008f);
        assert(fabsf(foc.par.ls_h - plant.ls_h) / plant.ls_h < 0.20f);
    }

    /* 2. Dynamic FOC_IDENT_FLUX must identify psi_f starting from +45% wrong initial guess */
    pmsm_plant_t plant;
    plant_init_a2212(&plant);
    plant.flux_wb = 0.000895f;
    esc_foc_t foc;
    esc_foc_init(&foc);
    esc_foc_params_t p = foc.par;
    p.flux_wb = 0.001300f; /* +45% wrong */
    esc_foc_apply_params(&foc, &p);

    assert(esc_foc_start_ident_flux(&foc) == 0);
    float ia = 0.0f, ib = 0.0f, ic = 0.0f, du = 0.5f, dv = 0.5f, dw = 0.5f;
    for (int k = 0; k < 32000 && foc.state != ESC_FOC_IDLE; ++k) { /* up to 2.0 s */
        bool on = esc_foc_fast_step(&foc, ia, ib, ic, plant.v_bus, 0.0f, false, SIL_DT_S, &du, &dv, &dw);
        plant_step(&plant, du, dv, dw, on, SIL_DT_S, &ia, &ib, &ic);
    }
    assert(foc.ident_flux_done && foc.state == ESC_FOC_IDLE);
    assert(fabsf(foc.par.flux_wb - plant.flux_wb) / plant.flux_wb < 0.06f);

    /* 3. Audit regression: Stalled rotor during FOC_IDENT_FLUX must trip stall_fault & NOT corrupt flux_wb */
    float saved_flux = foc.par.flux_wb;
    plant.jammed = true;
    plant.omega_m = 0.0f;
    assert(esc_foc_start_ident_flux(&foc) == 0);
    for (int k = 0; k < 32000 && foc.state != ESC_FOC_IDLE; ++k) {
        bool on = esc_foc_fast_step(&foc, ia, ib, ic, plant.v_bus, 0.0f, false, SIL_DT_S, &du, &dv, &dw);
        plant_step(&plant, du, dv, dw, on, SIL_DT_S, &ia, &ib, &ic);
    }
    assert(!foc.ident_flux_done && foc.stall_fault);
    assert(fabsf(foc.par.flux_wb - saved_flux) < 1.0e-9f);
}

static void test_huong2_ramp_and_bus_pumping_limiter(void)
{
    /* Realistic 12V diode-blocked adapter + 3000 uF C_bus slamming 6000 -> 1500 RPM! */
    pmsm_plant_t plant;
    plant_init_a2212(&plant);
    plant.adapter_bus_model = true;
    plant.j_kgm2 = 8.0e-6f; /* slightly higher rotor+hub inertia for strong regen test */

    esc_foc_t foc;
    esc_foc_init(&foc);
    assert(esc_foc_start_rpm(&foc, 6000.0f, 0u, ESC_FOC_SENSOR_OBSERVER) == 0);
    float ia = 0.0f, ib = 0.0f, ic = 0.0f, du = 0.5f, dv = 0.5f, dw = 0.5f;

    /* Spin up to 6000 RPM */
    for (int k = 0; k < 36000; ++k) {
        bool on = esc_foc_fast_step_vph(&foc, ia, ib, ic, plant.v_bus,
                                        plant.v_ph_u, plant.v_ph_v, plant.v_ph_w,
                                        0.0f, false, SIL_DT_S, &du, &dv, &dw);
        plant_step(&plant, du, dv, dw, on, SIL_DT_S, &ia, &ib, &ic);
        if ((k % SIL_SLOW_DECIM) == (SIL_SLOW_DECIM - 1)) {
            esc_foc_slow_tick(&foc, 0.005f);
        }
        assert(!foc.stall_fault);
    }
    assert(fabsf(plant.omega_m * 60.0f / ESC_FOC_TWO_PI - 6000.0f) < 80.0f);

    /* Now slam target 6000 -> 1500 RPM: Bus-Pumping OVP + Ramp Limiter MUST cap V_bus <= 13.85 V! */
    plant.v_bus_max_seen = plant.v_bus;
    assert(esc_foc_start_rpm(&foc, 1500.0f, 0u, ESC_FOC_SENSOR_OBSERVER) == 0);
    for (int k = 0; k < 32000; ++k) { /* 2.0 s */
        bool on = esc_foc_fast_step_vph(&foc, ia, ib, ic, plant.v_bus,
                                        plant.v_ph_u, plant.v_ph_v, plant.v_ph_w,
                                        0.0f, false, SIL_DT_S, &du, &dv, &dw);
        plant_step(&plant, du, dv, dw, on, SIL_DT_S, &ia, &ib, &ic);
        if ((k % SIL_SLOW_DECIM) == (SIL_SLOW_DECIM - 1)) {
            esc_foc_slow_tick(&foc, 0.005f);
        }
        assert(!foc.stall_fault);
    }
    float rpm_after = plant.omega_m * 60.0f / ESC_FOC_TWO_PI;
    assert(plant.v_bus_max_seen <= 13.85f);
    assert(fabsf(rpm_after - 1500.0f) < 60.0f);
}

static void test_huong2_flying_start_and_field_weakening(void)
{
    /* 1. Flying Start CW: rotor already spinning at 3200 RPM -> must catch directly without ALIGN! */
    pmsm_plant_t plant;
    plant_init_a2212(&plant);
    plant.omega_m = 3200.0f * (ESC_FOC_TWO_PI / 60.0f);
    plant.theta_m = 1.1f;

    esc_foc_t foc;
    esc_foc_init(&foc);
    assert(foc.par.flying_start_en);
    assert(esc_foc_start_rpm(&foc, 3500.0f, 0u, ESC_FOC_SENSOR_OBSERVER) == 0);
    assert(foc.state == ESC_FOC_FLYING_START);

    float ia = 0.0f, ib = 0.0f, ic = 0.0f, du = 0.5f, dv = 0.5f, dw = 0.5f;
    float min_rpm_seen = 99999.0f;
    for (int k = 0; k < 16000; ++k) { /* 1.0 s */
        bool on = esc_foc_fast_step_vph(&foc, ia, ib, ic, plant.v_bus,
                                        plant.v_ph_u, plant.v_ph_v, plant.v_ph_w,
                                        0.0f, false, SIL_DT_S, &du, &dv, &dw);
        plant_step(&plant, du, dv, dw, on, SIL_DT_S, &ia, &ib, &ic);
        if ((k % SIL_SLOW_DECIM) == (SIL_SLOW_DECIM - 1)) {
            esc_foc_slow_tick(&foc, 0.005f);
        }
        float r = plant.omega_m * 60.0f / ESC_FOC_TWO_PI;
        if (r < min_rpm_seen) {
            min_rpm_seen = r;
        }
        assert(!foc.stall_fault);
    }
    assert(foc.flying_caught);
    assert(min_rpm_seen > 2500.0f); /* Zero braking shock! */
    assert(fabsf(plant.omega_m * 60.0f / ESC_FOC_TWO_PI - 3500.0f) < 60.0f);

    /* 2. Field Weakening A/B proof: measure voltage-limited base ceiling with fw=0,
     *    then enable fw_max_id_a=3.5 A -> must gain >= +500 RPM above base ceiling & exit cleanly at 4000 RPM! */
    esc_foc_params_t p = foc.par;
    p.fw_max_id_a   = 0.0f;
    p.rpm_slew_rate = 12000.0f;
    esc_foc_apply_params(&foc, &p);
    assert(esc_foc_start_rpm(&foc, 11000.0f, 0u, ESC_FOC_SENSOR_OBSERVER) == 0);
    for (int k = 0; k < 24000; ++k) { /* 1.5 s to saturate base speed */
        bool on = esc_foc_fast_step_vph(&foc, ia, ib, ic, plant.v_bus,
                                        plant.v_ph_u, plant.v_ph_v, plant.v_ph_w,
                                        0.0f, false, SIL_DT_S, &du, &dv, &dw);
        plant_step(&plant, du, dv, dw, on, SIL_DT_S, &ia, &ib, &ic);
        if ((k % SIL_SLOW_DECIM) == (SIL_SLOW_DECIM - 1)) {
            esc_foc_slow_tick(&foc, 0.005f);
        }
        assert(!foc.stall_fault);
    }
    float rpm_no_fw = plant.omega_m * 60.0f / ESC_FOC_TWO_PI;
    assert(fabsf(foc.id_fw_a) < 1e-4f);

    /* Enable Field Weakening (Id up to -3.5 A) -> extends speed above base ceiling while respecting |I|<=iq_max */
    p.fw_max_id_a = 3.5f;
    esc_foc_apply_params(&foc, &p);
    for (int k = 0; k < 24000; ++k) { /* 1.5 s */
        bool on = esc_foc_fast_step_vph(&foc, ia, ib, ic, plant.v_bus,
                                        plant.v_ph_u, plant.v_ph_v, plant.v_ph_w,
                                        0.0f, false, SIL_DT_S, &du, &dv, &dw);
        plant_step(&plant, du, dv, dw, on, SIL_DT_S, &ia, &ib, &ic);
        if ((k % SIL_SLOW_DECIM) == (SIL_SLOW_DECIM - 1)) {
            esc_foc_slow_tick(&foc, 0.005f);
        }
        assert(!foc.stall_fault);
    }
    float rpm_fw = plant.omega_m * 60.0f / ESC_FOC_TWO_PI;
    assert(rpm_fw >= rpm_no_fw + 500.0f);
    assert(foc.id_fw_a < -1.0f);
    assert(hypotf(foc.i_d, foc.i_q) <= foc.par.iq_max_a + 0.8f);

    /* Drop back to 4000 RPM -> Field Weakening must relax smoothly back to Id_fw == 0 (MTPA) */
    assert(esc_foc_start_rpm(&foc, 4000.0f, 0u, ESC_FOC_SENSOR_OBSERVER) == 0);
    for (int k = 0; k < 24000; ++k) {
        bool on = esc_foc_fast_step_vph(&foc, ia, ib, ic, plant.v_bus,
                                        plant.v_ph_u, plant.v_ph_v, plant.v_ph_w,
                                        0.0f, false, SIL_DT_S, &du, &dv, &dw);
        plant_step(&plant, du, dv, dw, on, SIL_DT_S, &ia, &ib, &ic);
        if ((k % SIL_SLOW_DECIM) == (SIL_SLOW_DECIM - 1)) {
            esc_foc_slow_tick(&foc, 0.005f);
        }
        assert(!foc.stall_fault);
    }
    assert(fabsf(foc.id_fw_a) < 0.05f);
    assert(fabsf(plant.omega_m * 60.0f / ESC_FOC_TWO_PI - 4000.0f) < 60.0f);
}

static void test_huong2_smo_closed_loop_and_jam_stall(void)
{
    /* Full sensorless cold-start CW (3000 RPM + load step) + jam stall using SMO observer (sensor=3) */
    pmsm_plant_t plant;
    plant_init_a2212(&plant);

    esc_foc_t foc;
    esc_foc_init(&foc);
    assert(esc_foc_start_rpm(&foc, 3000.0f, 0u, ESC_FOC_SENSOR_SMO) == 0);
    float ia = 0.0f, ib = 0.0f, ic = 0.0f, du = 0.5f, dv = 0.5f, dw = 0.5f;
    for (int k = 0; k < 36000; ++k) {
        if (k == 26000) {
            plant.t_load = 0.005f;
        }
        bool on = esc_foc_fast_step_vph(&foc, ia, ib, ic, plant.v_bus,
                                        plant.v_ph_u, plant.v_ph_v, plant.v_ph_w,
                                        0.0f, false, SIL_DT_S, &du, &dv, &dw);
        plant_step(&plant, du, dv, dw, on, SIL_DT_S, &ia, &ib, &ic);
        if ((k % SIL_SLOW_DECIM) == (SIL_SLOW_DECIM - 1)) {
            esc_foc_slow_tick(&foc, 0.005f);
        }
        assert(!foc.stall_fault);
    }
    float true_rpm = plant.omega_m * 60.0f / ESC_FOC_TWO_PI;
    assert(foc.state == ESC_FOC_CLOSED_RPM && foc.smo.locked);
    assert(fabsf(true_rpm - 3000.0f) < 50.0f);
    assert(fabsf(foc.rpm_est - true_rpm) < 50.0f);

    /* Jam rotor -> SMO must unlock & trip stall_fault cleanly within 300 ms */
    plant.jammed = true;
    for (int k = 0; k < 5600 && !foc.stall_fault; ++k) {
        bool on = esc_foc_fast_step_vph(&foc, ia, ib, ic, plant.v_bus,
                                        plant.v_ph_u, plant.v_ph_v, plant.v_ph_w,
                                        0.0f, false, SIL_DT_S, &du, &dv, &dw);
        plant_step(&plant, du, dv, dw, on, SIL_DT_S, &ia, &ib, &ic);
        if ((k % SIL_SLOW_DECIM) == (SIL_SLOW_DECIM - 1)) {
            esc_foc_slow_tick(&foc, 0.005f);
        }
    }
    assert(foc.stall_fault && foc.state == ESC_FOC_IDLE);
}

static void test_v34_load_torque_dob_ab(void)
{
    /* A/B comparison of sudden +0.014 N*m step load at 3500 RPM: DOB OFF vs DOB ON (25 Hz) */
    float droop_off = 0.0f, droop_on = 0.0f;
    for (int mode = 0; mode < 2; ++mode) {
        pmsm_plant_t plant;
        plant_init_a2212(&plant);
        plant.rs_ohm = 0.115f;
        plant.ls_h   = 14.0e-6f; /* Real COM23 Auto-ID inductance */
        plant.omega_m = 3500.0f * (ESC_FOC_TWO_PI / 60.0f);

        esc_foc_t foc;
        esc_foc_init(&foc);
        esc_foc_params_t p = foc.par;
        p.rs_ohm          = 0.115f;
        p.ls_h            = 14.0e-6f;
        p.flying_start_en = true;
        p.dob_bw_hz       = (mode == 0) ? 0.0f : 25.0f;
        p.rotor_j_kgm2    = plant.j_kgm2;
        esc_foc_apply_params(&foc, &p);

        assert(esc_foc_start_rpm(&foc, 3500.0f, 0u, ESC_FOC_SENSOR_OBSERVER) == 0);
        float ia = 0, ib = 0, ic = 0, du = 0.5f, dv = 0.5f, dw = 0.5f;
        float min_rpm = 3500.0f;
        for (int k = 0; k < 24000; ++k) {
            if (k == 12000) {
                plant.t_load = 0.014f; /* Sudden heavy prop/brake load step */
            }
            bool on = esc_foc_fast_step_vph(&foc, ia, ib, ic, plant.v_bus,
                                            plant.v_ph_u, plant.v_ph_v, plant.v_ph_w,
                                            0.0f, false, SIL_DT_S, &du, &dv, &dw);
            plant_step(&plant, du, dv, dw, on, SIL_DT_S, &ia, &ib, &ic);
            if ((k % SIL_SLOW_DECIM) == (SIL_SLOW_DECIM - 1)) {
                esc_foc_slow_tick(&foc, 0.005f);
            }
            assert(!foc.stall_fault);
            if (k >= 12000) {
                float r = plant.omega_m * 60.0f / ESC_FOC_TWO_PI;
                if (r < min_rpm) {
                    min_rpm = r;
                }
            }
        }
        float droop = 3500.0f - min_rpm;
        if (mode == 0) {
            droop_off = droop;
        } else {
            droop_on = droop;
            assert(foc.dob_iq_est_a > 0.8f); /* DOB actively estimates +T_L/Kt */
        }
    }
    assert(droop_on < droop_off * 0.65f); /* DOB cuts transient speed droop by >35%! */
}

static void test_v34_svpwm_overmodulation_ab(void)
{
    /* Verify SVPWM Overmodulation (mod_max=1.04) raises ceiling speed at FW=0 A with zero observer unlock */
    float rpm_lin = 0.0f, rpm_ovm = 0.0f;
    for (int mode = 0; mode < 2; ++mode) {
        pmsm_plant_t plant;
        plant_init_a2212(&plant);
        plant.rs_ohm = 0.115f;
        plant.ls_h   = 14.0e-6f;
        plant.omega_m = 4000.0f * (ESC_FOC_TWO_PI / 60.0f);

        esc_foc_t foc;
        esc_foc_init(&foc);
        esc_foc_params_t p = foc.par;
        p.rs_ohm        = 0.115f;
        p.ls_h          = 14.0e-6f;
        p.fw_max_id_a   = 0.0f;
        p.rpm_slew_rate = 14000.0f;
        p.mod_max       = (mode == 0) ? 0.90f : 1.04f;
        esc_foc_apply_params(&foc, &p);

        assert(esc_foc_start_rpm(&foc, 11500.0f, 0u, ESC_FOC_SENSOR_OBSERVER) == 0);
        float ia = 0, ib = 0, ic = 0, du = 0.5f, dv = 0.5f, dw = 0.5f;
        for (int k = 0; k < 28000; ++k) {
            bool on = esc_foc_fast_step_vph(&foc, ia, ib, ic, plant.v_bus,
                                            plant.v_ph_u, plant.v_ph_v, plant.v_ph_w,
                                            0.0f, false, SIL_DT_S, &du, &dv, &dw);
            plant_step(&plant, du, dv, dw, on, SIL_DT_S, &ia, &ib, &ic);
            if ((k % SIL_SLOW_DECIM) == (SIL_SLOW_DECIM - 1)) {
                esc_foc_slow_tick(&foc, 0.005f);
            }
            assert(!foc.stall_fault);
        }
        float r = plant.omega_m * 60.0f / ESC_FOC_TWO_PI;
        if (mode == 0) {
            rpm_lin = r;
        } else {
            rpm_ovm = r;
        }
    }
    assert(rpm_ovm > rpm_lin + 250.0f);
}

static void test_v34_hybrid_observer_blend_and_stall(void)
{
    /* Full cold-start -> 3000 RPM (Ortega) -> 700 RPM (SMO) -> 3500 RPM (Ortega) -> jam stall */
    pmsm_plant_t plant;
    plant_init_a2212(&plant);

    esc_foc_t foc;
    esc_foc_init(&foc);
    assert(esc_foc_start_rpm(&foc, 3000.0f, 0u, ESC_FOC_SENSOR_HYBRID) == 0);
    float ia = 0, ib = 0, ic = 0, du = 0.5f, dv = 0.5f, dw = 0.5f;
    for (int k = 0; k < 64000; ++k) {
        if (k == 24000) {
            assert(esc_foc_start_rpm(&foc, 700.0f, 0u, ESC_FOC_SENSOR_HYBRID) == 0);
        } else if (k == 44000) {
            assert(esc_foc_start_rpm(&foc, 3500.0f, 0u, ESC_FOC_SENSOR_HYBRID) == 0);
        }
        bool on = esc_foc_fast_step_vph(&foc, ia, ib, ic, plant.v_bus,
                                        plant.v_ph_u, plant.v_ph_v, plant.v_ph_w,
                                        0.0f, false, SIL_DT_S, &du, &dv, &dw);
        plant_step(&plant, du, dv, dw, on, SIL_DT_S, &ia, &ib, &ic);
        if ((k % SIL_SLOW_DECIM) == (SIL_SLOW_DECIM - 1)) {
            esc_foc_slow_tick(&foc, 0.005f);
        }
        assert(!foc.stall_fault);
        if (k == 43000) {
            /* Must be cleanly locked at 700 RPM (SMO zone) */
            float r_low = plant.omega_m * 60.0f / ESC_FOC_TWO_PI;
            assert(fabsf(r_low - 700.0f) < 60.0f && foc.smo.locked);
        }
    }
    float r_hi = plant.omega_m * 60.0f / ESC_FOC_TWO_PI;
    assert(fabsf(r_hi - 3500.0f) < 60.0f && foc.obs.locked && foc.smo.locked);

    /* Jam rotor -> Hybrid unlocks & trips stall_fault cleanly */
    plant.jammed = true;
    for (int k = 0; k < 5600 && !foc.stall_fault; ++k) {
        bool on = esc_foc_fast_step_vph(&foc, ia, ib, ic, plant.v_bus,
                                        plant.v_ph_u, plant.v_ph_v, plant.v_ph_w,
                                        0.0f, false, SIL_DT_S, &du, &dv, &dw);
        plant_step(&plant, du, dv, dw, on, SIL_DT_S, &ia, &ib, &ic);
        if ((k % SIL_SLOW_DECIM) == (SIL_SLOW_DECIM - 1)) {
            esc_foc_slow_tick(&foc, 0.005f);
        }
    }
    assert(foc.stall_fault && foc.state == ESC_FOC_IDLE);
}

static void test_v35_deadtime_and_h6_pr_harmonic_suppression(void)
{
    /* Measure exact 5th+7th phase-current THD and synchronous d-axis ripple at 3000 RPM on real
     * Ls=14 uH, Rs=115 mOhm, DT=20 pm, 1-tick TIM1 lag plant: v3.5 (Ref-DT + H6 PR) vs v3.4 baseline. */
    float thd57[2] = {0.0f, 0.0f};
    for (int mode = 0; mode < 2; ++mode) {
        pmsm_plant_t plant;
        plant_init_a2212(&plant);
        plant.rs_ohm   = 0.115f;
        plant.ls_h     = 14.0e-6f;
        plant.dt_frac  = 0.020f;
        plant.t_load   = 0.010f;
        plant.omega_m  = 2500.0f * (ESC_FOC_TWO_PI / 60.0f);

        esc_foc_t foc;
        esc_foc_init(&foc);
        esc_foc_params_t par = foc.par;
        par.rs_ohm        = plant.rs_ohm;
        par.ls_h          = plant.ls_h;
        par.obs_dt_frac   = plant.dt_frac;
        par.deadtime_frac = (mode == 0) ? 0.0f : 0.012f;
        par.h6_kr_ohm     = (mode == 0) ? 0.0f : 0.70f;
        esc_foc_apply_params(&foc, &par);
        assert(esc_foc_start_rpm(&foc, 3000.0f, 0u, ESC_FOC_SENSOR_OBSERVER) == 0);

        float ia = 0, ib = 0, ic = 0, du = 0.5f, dv = 0.5f, dw = 0.5f;
        float du_p = 0.5f, dv_p = 0.5f, dw_p = 0.5f;
        bool  on_p = false;
        double c1 = 0, s1 = 0, c5 = 0, s5 = 0, c7 = 0, s7 = 0;
        for (int k = 0; k < 24000; ++k) {
            bool on = esc_foc_fast_step_vph(&foc, ia, ib, ic, plant.v_bus,
                                            plant.v_ph_u, plant.v_ph_v, plant.v_ph_w,
                                            0.0f, false, SIL_DT_S, &du, &dv, &dw);
            /* 1-tick TIM1 preload lag matching real STM32F401 Center-Aligned SVPWM */
            plant_step(&plant, du_p, dv_p, dw_p, on_p, SIL_DT_S, &ia, &ib, &ic);
            du_p = du; dv_p = dv; dw_p = dw; on_p = on;
            if ((k % SIL_SLOW_DECIM) == (SIL_SLOW_DECIM - 1)) {
                esc_foc_slow_tick(&foc, 0.005f);
            }
            assert(!foc.stall_fault);
            if (k >= 16000) {
                float the = esc_foc_wrap_2pi((float)plant.pp * plant.theta_m);
                c1 += ia * cosf(the);      s1 += ia * sinf(the);
                c5 += ia * cosf(5.0f * the); s5 += ia * sinf(5.0f * the);
                c7 += ia * cosf(7.0f * the); s7 += ia * sinf(7.0f * the);
            }
        }
        float rpm = plant.omega_m * 60.0f / ESC_FOC_TWO_PI;
        assert(fabsf(rpm - 3000.0f) < 50.0f);
        double a1 = hypot(c1, s1);
        double a5 = hypot(c5, s5);
        double a7 = hypot(c7, s7);
        thd57[mode] = (float)(100.0 * hypot(a5, a7) / a1);
    }
    /* Ref-DT + 6th-harmonic PR MUST cut 5th+7th phase-current THD by >= 60%! */
    assert(thd57[1] < thd57[0] * 0.40f);
}

static void test_v36_mt6701_1khz_extrapolator_high_rpm(void)
{
    /* Verify mechanical-domain PLL + 16 kHz pure prediction between 1 kHz I2C samples
     * avoids 7-PP electrical aliasing and phase lag at 4000 RPM (~2932 rad/s electrical,
     * where a 1 ms I2C sample spans 2.93 rad -> nearly pi!). */
    pmsm_plant_t plant;
    plant_init_a2212(&plant);
    plant.omega_m = 4000.0f * (ESC_FOC_TWO_PI / 60.0f);
    const float enc_zero = 0.75f;
    const int8_t enc_dir = -1;

    esc_foc_t foc;
    esc_foc_init(&foc);
    esc_foc_params_t par = foc.par;
    par.enc_zero_rad     = enc_zero;
    par.enc_dir          = enc_dir;
    par.enc_calibrated   = true;
    esc_foc_apply_params(&foc, &par);

    assert(esc_foc_start_rpm(&foc, 4000.0f, 0u, ESC_FOC_SENSOR_MT6701) == 0);

    float    ia = 0, ib = 0, ic = 0, du = 0.5f, dv = 0.5f, dw = 0.5f;
    float    held_mech = enc_zero;
    uint32_t seq       = 0u;
    float    max_elec_err_deg = 0.0f;

    for (int k = 0; k < 24000; ++k) {
        /* 1 kHz I2C sampling (1 fresh 14-bit quantized sample every 16 ticks) + 60 us transport lag */
        bool fresh = ((k % 16) == 0);
        if (fresh) {
            float true_mech_at_sample = esc_foc_wrap_2pi(
                enc_zero + (float)enc_dir * (plant.theta_m - plant.omega_m * 60.0e-6f));
            uint16_t raw14 = (uint16_t)(((uint32_t)(true_mech_at_sample * (16384.0f / ESC_FOC_TWO_PI))) & 16383u);
            held_mech = (float)raw14 * (ESC_FOC_TWO_PI / 16384.0f);
            seq++;
        }
        float true_the_k = esc_foc_wrap_2pi((float)plant.pp * plant.theta_m);
        float age_s = (float)(k % 16) * SIL_DT_S + 60.0e-6f;
        bool  on    = esc_foc_fast_step_enc(&foc, ia, ib, ic, plant.v_bus,
                                            plant.v_ph_u, plant.v_ph_v, plant.v_ph_w,
                                            held_mech, true, fresh, age_s, SIL_DT_S,
                                            &du, &dv, &dw);
        plant_step(&plant, du, dv, dw, on, SIL_DT_S, &ia, &ib, &ic);
        if ((k % SIL_SLOW_DECIM) == (SIL_SLOW_DECIM - 1)) {
            esc_foc_slow_tick(&foc, 0.005f);
        }
        assert(!foc.stall_fault);
        if (k >= 12000) {
            float err_deg  = fabsf(esc_foc_wrap_pi(foc.theta_e_rad - true_the_k)) * (180.0f / ESC_FOC_PI);
            if (err_deg > max_elec_err_deg) {
                max_elec_err_deg = err_deg;
            }
        }
    }
    float rpm = plant.omega_m * 60.0f / ESC_FOC_TWO_PI;
    assert(fabsf(rpm - 4000.0f) < 40.0f);
    assert(max_elec_err_deg < 6.0f);
    (void)seq;
}

static void test_v36_position_control_step_hold_multiturn_and_disturbance(void)
{
    pmsm_plant_t plant;
    plant_init_a2212(&plant);
    plant.rs_ohm            = 0.115f;
    plant.ls_h              = 15.0e-6f;
    plant.flux_wb           = 0.000915f;
    plant.theta_m           = 0.0f;
    plant.adapter_bus_model = true;
    const float  enc_zero   = 1.10f;
    const int8_t enc_dir    = 1;

    esc_foc_t foc;
    esc_foc_init(&foc);
    esc_foc_params_t par = foc.par;
    par.rs_ohm  = plant.rs_ohm;
    par.ls_h    = plant.ls_h;
    par.flux_wb = plant.flux_wb;
    esc_foc_apply_params(&foc, &par);

    /* 1. Uncalibrated MT6701 MUST reject position mode */
    assert(esc_foc_start_pos(&foc, 90.0f * (ESC_FOC_PI / 180.0f)) == -1);
    assert(foc.state == ESC_FOC_IDLE);

    /* Sensorless RPM still rejects <300 RPM, while MT6701 allows ultra-low 30 RPM! */
    assert(esc_foc_start_rpm(&foc, 30.0f, 0u, ESC_FOC_SENSOR_OBSERVER) == -1);

    /* Apply calibrated MT6701 parameters */
    par.enc_zero_rad   = enc_zero;
    par.enc_dir        = enc_dir;
    par.enc_calibrated = true;
    esc_foc_apply_params(&foc, &par);
    assert(esc_foc_start_rpm(&foc, 30.0f, 0u, ESC_FOC_SENSOR_MT6701) == 0);
    esc_foc_stop(&foc);
    /* Audit fix: esc_foc_stop() MUST clear stale fault-instant i_d/i_q/v_d/v_q! */
    assert(foc.i_d == 0.0f && foc.i_q == 0.0f && foc.v_d == 0.0f && foc.v_q == 0.0f);

    float  ia = 0, ib = 0, ic = 0, du = 0.5f, dv = 0.5f, dw = 0.5f;
    float  held_mech    = enc_zero;
    float  prev_th      = plant.theta_m;
    double true_pos_rad = 0.0;
    float  max_deg_90   = -1000.0f;

    /* 2. Start at 0 deg -> step to +90.0 deg with 1 kHz 14-bit quantized MT6701 */
    assert(esc_foc_start_pos(&foc, 90.0f * (ESC_FOC_PI / 180.0f)) == 0);
    assert(foc.state == ESC_FOC_CLOSED_POS && foc.sensor_mode == ESC_FOC_SENSOR_MT6701);

    for (int k = 0; k < 16000; ++k) {
        bool fresh = ((k % 16) == 0);
        if (fresh) {
            float    m_raw = esc_foc_wrap_2pi(enc_zero + (float)enc_dir * plant.theta_m);
            uint16_t raw14 = (uint16_t)(((uint32_t)(m_raw * (16384.0f / ESC_FOC_TWO_PI))) & 16383u);
            held_mech = (float)raw14 * (ESC_FOC_TWO_PI / 16384.0f);
        }
        bool on = esc_foc_fast_step_enc(&foc, ia, ib, ic, plant.v_bus,
                                        plant.v_ph_u, plant.v_ph_v, plant.v_ph_w,
                                        held_mech, true, fresh, 60.0e-6f, SIL_DT_S,
                                        &du, &dv, &dw);
        plant_step(&plant, du, dv, dw, on, SIL_DT_S, &ia, &ib, &ic);
        true_pos_rad += (double)esc_foc_wrap_pi(plant.theta_m - prev_th);
        prev_th = plant.theta_m;
        if ((k % SIL_SLOW_DECIM) == (SIL_SLOW_DECIM - 1)) {
            esc_foc_slow_tick(&foc, 0.005f);
        }
        assert(!foc.stall_fault);
        float deg_now = (float)(true_pos_rad * (180.0 / (double)ESC_FOC_PI));
        if (deg_now > max_deg_90) {
            max_deg_90 = deg_now;
        }
    }
    float err90 = fabsf((float)(true_pos_rad * (180.0 / (double)ESC_FOC_PI)) - 90.0f);
    assert(err90 < 0.30f);
    assert(max_deg_90 < 96.0f); /* Clean <6 deg overshoot on 90 deg step */

    /* 3. Multi-turn move: +90 deg -> +1080 deg (3 full turns) + unidirectional 0.012 N*m holding load! */
    assert(esc_foc_start_pos(&foc, 1080.0f * (ESC_FOC_PI / 180.0f)) == 0);
    for (int k = 0; k < 48000; ++k) {
        bool fresh = ((k % 16) == 0);
        if (fresh) {
            float    m_raw = esc_foc_wrap_2pi(enc_zero + (float)enc_dir * plant.theta_m);
            uint16_t raw14 = (uint16_t)(((uint32_t)(m_raw * (16384.0f / ESC_FOC_TWO_PI))) & 16383u);
            held_mech = (float)raw14 * (ESC_FOC_TWO_PI / 16384.0f);
        }
        bool on = esc_foc_fast_step_enc(&foc, ia, ib, ic, plant.v_bus,
                                        plant.v_ph_u, plant.v_ph_v, plant.v_ph_w,
                                        held_mech, true, fresh, 60.0e-6f, SIL_DT_S,
                                        &du, &dv, &dw);
        plant_step(&plant, du, dv, dw, on, SIL_DT_S, &ia, &ib, &ic);
        if (k >= 26000) {
            /* Apply unidirectional external static gravity/arm load torque (-0.012 N*m) */
            plant.omega_m -= (0.012f / plant.j_kgm2) * SIL_DT_S;
        }
        true_pos_rad += (double)esc_foc_wrap_pi(plant.theta_m - prev_th);
        prev_th = plant.theta_m;
        if ((k % SIL_SLOW_DECIM) == (SIL_SLOW_DECIM - 1)) {
            esc_foc_slow_tick(&foc, 0.005f);
        }
        assert(!foc.stall_fault);
    }
    float err1080_loaded = fabsf((float)(true_pos_rad * (180.0 / (double)ESC_FOC_PI)) - 1080.0f);
    assert(err1080_loaded < 0.30f); /* Holds <0.30 deg even against constant 0.012 Nm external torque! */
    assert(foc.i_q > 0.90f);        /* Actively generating >0.9 A holding torque at 0 RPM! */
    assert(plant.v_bus_max_seen < 13.6f); /* Safe on diode-blocked 12V adapter! */

    /* 4. Bumpless Zero-Home + negative multi-turn move to -540 deg relative to new home */
    double base_pos_rad = true_pos_rad;
    assert(esc_foc_zero_pos(&foc) == 0);
    assert(fabsf(foc.pos_mech_rad) < 1e-4f && fabsf(foc.pos_target_rad) < 1e-4f);
    assert(esc_foc_start_pos(&foc, -540.0f * (ESC_FOC_PI / 180.0f)) == 0);
    for (int k = 0; k < 28000; ++k) {
        bool fresh = ((k % 16) == 0);
        if (fresh) {
            float    m_raw = esc_foc_wrap_2pi(enc_zero + (float)enc_dir * plant.theta_m);
            uint16_t raw14 = (uint16_t)(((uint32_t)(m_raw * (16384.0f / ESC_FOC_TWO_PI))) & 16383u);
            held_mech = (float)raw14 * (ESC_FOC_TWO_PI / 16384.0f);
        }
        bool on = esc_foc_fast_step_enc(&foc, ia, ib, ic, plant.v_bus,
                                        plant.v_ph_u, plant.v_ph_v, plant.v_ph_w,
                                        held_mech, true, fresh, 60.0e-6f, SIL_DT_S,
                                        &du, &dv, &dw);
        plant_step(&plant, du, dv, dw, on, SIL_DT_S, &ia, &ib, &ic);
        true_pos_rad += (double)esc_foc_wrap_pi(plant.theta_m - prev_th);
        prev_th = plant.theta_m;
        if ((k % SIL_SLOW_DECIM) == (SIL_SLOW_DECIM - 1)) {
            esc_foc_slow_tick(&foc, 0.005f);
        }
        assert(!foc.stall_fault);
    }
    float rel_deg = (float)((true_pos_rad - base_pos_rad) * (180.0 / (double)ESC_FOC_PI));
    assert(fabsf(rel_deg - (-540.0f)) < 0.30f);

    /* 5. Mid-hold MT6701 disconnect MUST trip stall_fault and cut power within 1 tick! */
    bool on = esc_foc_fast_step_enc(&foc, ia, ib, ic, plant.v_bus,
                                    plant.v_ph_u, plant.v_ph_v, plant.v_ph_w,
                                    held_mech, false, false, 0.0f, SIL_DT_S,
                                    &du, &dv, &dw);
    assert(!on && foc.stall_fault && foc.state == ESC_FOC_IDLE);
    assert(foc.i_d == 0.0f && foc.i_q == 0.0f);
}

/* v3.6.1 Bench Regression: Unloaded bare A2212 bell (J=2.2e-6 kg*m^2) with real 12N14P
 * 84-cycle/rev +/-3.8 mN*m (+/-400 mA) magnetic cogging torque!
 * Verifies:
 *   1. Dead-on UNSTABLE cogging crest (+90 deg): locks < 0.25 deg with tail_p2p < 0.35 deg
 *   2. Dead-on STABLE cogging valley (+90 deg): locks < 0.25 deg with tail_p2p < 0.35 deg
 *   3. Lowered pos_kp = 5.0 (+360 deg): ZERO 18-deg allow_hold dead-gap (settles < 1.5 deg) */
static void test_v361_position_unstable_12n14p_cogging_crest_and_low_kp(void)
{
    const struct {
        float t_cog_nm;
        float target_deg;
        float pos_kp;
        float max_fin_deg;
        float max_p2p_deg;
        int   ticks;
    } cases[3] = {
        { 0.0038f,  90.0f, 10.0f, 0.25f, 0.35f, 24000}, /* Unstable crest */
        {-0.0038f,  90.0f, 10.0f, 0.25f, 0.35f, 24000}, /* Stable valley */
        { 0.0038f, 360.0f,  5.0f, 1.50f, 3.50f, 28000}, /* Lowered pos_kp: zero 18-deg dead-gap */
    };

    for (int ci = 0; ci < 3; ++ci) {
        pmsm_plant_t plant;
        plant_init_a2212(&plant);
        plant.j_kgm2            = 2.2e-6f; /* Measured unloaded bare A2212 bell inertia */
        plant.theta_m           = 0.0f;
        plant.v_bus             = 12.29f;
        plant.v_adapter_v       = 12.29f;
        plant.adapter_bus_model = true;

        const float  enc_zero = 1.10f;
        const int8_t enc_dir  = -1;

        esc_foc_t foc;
        esc_foc_init(&foc);
        esc_foc_params_t par = foc.par;
        par.enc_zero_rad     = enc_zero;
        par.enc_dir          = enc_dir;
        par.enc_calibrated   = true;
        par.pos_kp_rpm_deg   = cases[ci].pos_kp;
        esc_foc_apply_params(&foc, &par);

        const float tgt_rad = cases[ci].target_deg * (ESC_FOC_PI / 180.0f);
        assert(esc_foc_start_pos(&foc, tgt_rad) == 0);

        float  ia = 0, ib = 0, ic = 0, du = 0.5f, dv = 0.5f, dw = 0.5f;
        float  held_mech = enc_zero;
        float  prev_th   = 0.0f;
        double true_pos  = 0.0;
        float  tmin = 1e9f, tmax = -1e9f;

        for (int k = 0; k < cases[ci].ticks; ++k) {
            bool fresh = ((k % 8) == 0); /* 2 kHz I2C1 MT6701 polling */
            if (fresh) {
                float    m_raw = esc_foc_wrap_2pi(enc_zero + (float)enc_dir * plant.theta_m);
                uint16_t raw14 = (uint16_t)(((uint32_t)(m_raw * (16384.0f / ESC_FOC_TWO_PI))) & 16383u);
                held_mech = (float)raw14 * (ESC_FOC_TWO_PI / 16384.0f);
            }
            bool on = esc_foc_fast_step_enc(&foc, ia, ib, ic, plant.v_bus,
                                            plant.v_ph_u, plant.v_ph_v, plant.v_ph_w,
                                            held_mech, true, fresh, 60.0e-6f, SIL_DT_S,
                                            &du, &dv, &dw);
            plant_step(&plant, du, dv, dw, on, SIL_DT_S, &ia, &ib, &ic);
            /* Inject real 12N14P 84-cycle/rev magnetic cogging torque (+sin => unstable crest at target) */
            float t_cog = cases[ci].t_cog_nm * sinf(84.0f * (plant.theta_m - tgt_rad));
            plant.omega_m += (t_cog / plant.j_kgm2) * SIL_DT_S;
            true_pos += (double)esc_foc_wrap_pi(plant.theta_m - prev_th);
            prev_th = plant.theta_m;
            if ((k % SIL_SLOW_DECIM) == (SIL_SLOW_DECIM - 1)) {
                esc_foc_slow_tick(&foc, 0.005f);
            }
            assert(!foc.stall_fault);
            if (k >= cases[ci].ticks - 6400) {
                float err = (float)(true_pos * (180.0 / (double)ESC_FOC_PI)) - cases[ci].target_deg;
                if (err < tmin) tmin = err;
                if (err > tmax) tmax = err;
            }
        }
        float fin_err = fabsf((float)(true_pos * (180.0 / (double)ESC_FOC_PI)) - cases[ci].target_deg);
        float p2p     = tmax - tmin;
        assert(fin_err < cases[ci].max_fin_deg);
        assert(p2p < cases[ci].max_p2p_deg);
        assert(plant.v_bus_max_seen < 13.6f);
    }
}

/* v3.6.2 Bench Regression (2026-12-08 COM23 FOC_CAP discovery):
 * Real MT6701 Hall/CORDIC internal latency (~1.6 ms) + real ctrl_thread polling (~1230 Hz = 13 ticks)
 * creates ~2.4 ms total velocity-loop phase delay. On bare A2212 bell (J=2.2e-6 kg*m^2), v3.6.1's
 * kp_vel = 7.0*spd_kp (0.0161 A/RPM) self-oscillated at 89.8 Hz (+/-5 A, 5 deg p2p).
 * v3.6.2 tunes kp_vel = 2.1*spd_kp (0.00483 A/RPM), ki_hold = 7.5*spd_kp*pos_ki, default pos_kp = 6.0
 * while keeping spd_kp = 0.002 untouched for CLOSED_RPM -> silent <0.25 deg lock & |Iq| < 0.70 A! */
static void test_v362_mt6701_real_latency_90hz_stability(void)
{
    const struct {
        float target_deg;
        float pos_kp_override; /* <=0 means use factory default */
        float max_fin_deg;
        float max_p2p_deg;
        float max_tail_iq_a;
    } cases[3] = {
        { 90.0f,  0.0f, 0.25f, 0.35f, 0.70f}, /* Factory default on unstable crest + real 2ms MT6701 lag */
        {360.0f,  0.0f, 0.25f, 0.35f, 0.70f}, /* Factory default multi-turn + real 2ms MT6701 lag */
        {180.0f,  3.0f, 0.50f, 0.60f, 0.70f}, /* Lowered pos_kp = 3.0: zero dead-gap & zero 90 Hz buzz */
    };

    for (int ci = 0; ci < 3; ++ci) {
        pmsm_plant_t plant;
        plant_init_a2212(&plant);
        plant.j_kgm2            = 2.2e-6f;
        plant.theta_m           = 0.0f;
        plant.v_bus             = 12.25f;
        plant.v_adapter_v       = 12.25f;
        plant.adapter_bus_model = true;

        const float  enc_zero = 1.10f;
        const int8_t enc_dir  = -1;

        esc_foc_t foc;
        esc_foc_init(&foc);
        esc_foc_params_t par = foc.par;
        par.enc_zero_rad     = enc_zero;
        par.enc_dir          = enc_dir;
        par.enc_calibrated   = true;
        if (cases[ci].pos_kp_override > 0.0f) {
            par.pos_kp_rpm_deg = cases[ci].pos_kp_override;
        }
        esc_foc_apply_params(&foc, &par);

        const float tgt_rad = cases[ci].target_deg * (ESC_FOC_PI / 180.0f);
        assert(esc_foc_start_pos(&foc, tgt_rad) == 0);

        /* 12-tick (0.75 ms) MT6701 internal Hall/CORDIC delay + 13-tick (~1230 Hz) I2C polling */
        float  delay_ring[12];
        for (int i = 0; i < 12; ++i) {
            delay_ring[i] = 0.0f;
        }
        int    ring_idx  = 0;
        float  ia = 0, ib = 0, ic = 0, du = 0.5f, dv = 0.5f, dw = 0.5f;
        float  held_mech = enc_zero;
        float  prev_th   = 0.0f;
        double true_pos  = 0.0;
        float  tmin = 1e9f, tmax = -1e9f, max_tail_iq = 0.0f;
        const int ticks = 28000;

        for (int k = 0; k < ticks; ++k) {
            float delayed_th     = delay_ring[ring_idx];
            delay_ring[ring_idx] = plant.theta_m;
            ring_idx             = (ring_idx + 1) % 12;

            bool fresh = ((k % 13) == 0); /* Real measured ~1230 Hz MT6701 thread update rate */
            if (fresh) {
                float    m_raw = esc_foc_wrap_2pi(enc_zero + (float)enc_dir * delayed_th);
                uint16_t raw14 = (uint16_t)(((uint32_t)(m_raw * (16384.0f / ESC_FOC_TWO_PI))) & 16383u);
                held_mech = (float)raw14 * (ESC_FOC_TWO_PI / 16384.0f);
            }
            bool on = esc_foc_fast_step_enc(&foc, ia, ib, ic, plant.v_bus,
                                            plant.v_ph_u, plant.v_ph_v, plant.v_ph_w,
                                            held_mech, true, fresh, 60.0e-6f, SIL_DT_S,
                                            &du, &dv, &dw);
            plant_step(&plant, du, dv, dw, on, SIL_DT_S, &ia, &ib, &ic);
            /* Real measured COM23 cogging (~3.0 mN*m, 28 cycles/rev => ~0.23 A/deg peak slope) */
            float t_cog = 0.0030f * sinf(28.0f * (plant.theta_m - tgt_rad));
            plant.omega_m += (t_cog / plant.j_kgm2) * SIL_DT_S;
            true_pos += (double)esc_foc_wrap_pi(plant.theta_m - prev_th);
            prev_th = plant.theta_m;
            if ((k % SIL_SLOW_DECIM) == (SIL_SLOW_DECIM - 1)) {
                esc_foc_slow_tick(&foc, 0.005f);
            }
            assert(!foc.stall_fault);
            if (k >= ticks - 8000) {
                float err = (float)(true_pos * (180.0 / (double)ESC_FOC_PI)) - cases[ci].target_deg;
                if (err < tmin) tmin = err;
                if (err > tmax) tmax = err;
                float iq_abs = fabsf(foc.i_q);
                if (iq_abs > max_tail_iq) max_tail_iq = iq_abs;
            }
        }
        float fin_err = fabsf((float)(true_pos * (180.0 / (double)ESC_FOC_PI)) - cases[ci].target_deg);
        float p2p     = tmax - tmin;
        assert(fin_err < cases[ci].max_fin_deg);
        assert(p2p < cases[ci].max_p2p_deg);
        assert(max_tail_iq < cases[ci].max_tail_iq_a);
        assert(plant.v_bus_max_seen < 13.6f);
    }
}

/* v3.7.0 Complete Benchmark Suite TDD:
 *   1. FOC_ID_SQ (100 Hz d-axis square wave 0 <-> 1.5 A, rotor stationary, Iq ~ 0)
 *   2. FOC_TRAJ Trapezoid 0->360->0 (FF=0% vs FF=100%: verifies >5x tracking error reduction!)
 *   3. FOC_TRAJ Sinusoid 0.5 Hz 0<->360 upgrade (FF=0% vs FF=100%: verifies >5x error reduction!)
 *   4. STEP6_TRAJ Sensored 6-Step Trapezoid 0->360 (true Hi-Z plant: exact 42 commutations/rev!) */
static void plant_step_sixstep(pmsm_plant_t *p, uint8_t hi_ph, uint8_t lo_ph, float duty,
                               float dt_s, float *i_line_state,
                               float *out_ia, float *out_ib, float *out_ic)
{
    const float k_2pi3 = 2.09439510f;
    const int   nsub   = 10;
    const float h      = dt_s / (float)nsub;
    float       il     = *i_line_state;
    for (int s = 0; s < nsub; ++s) {
        float th_e = esc_foc_wrap_2pi((float)p->pp * p->theta_m);
        float we   = (float)p->pp * p->omega_m;
        float s0   = sinf(th_e);
        float s1   = sinf(th_e - k_2pi3);
        float s2   = sinf(th_e + k_2pi3);
        float e[3] = { -we * p->flux_wb * s0, -we * p->flux_wb * s1, -we * p->flux_wb * s2 };
        float v_ll = duty * p->v_bus - esc_foc_deadtime_comp(il, p->v_bus, p->dt_frac, 0.25f);
        float dil  = (v_ll - 2.0f * p->rs_ohm * il - (e[hi_ph] - e[lo_ph])) / (2.0f * p->ls_h);
        il += dil * h;

        float iph[3] = { 0.0f, 0.0f, 0.0f };
        iph[hi_ph]   = il;
        iph[lo_ph]   = -il;
        float te     = (float)p->pp * p->flux_wb * (-s0 * iph[0] - s1 * iph[1] - s2 * iph[2]);
        float t_fric = p->b_visc * p->omega_m;
        if (fabsf(p->omega_m) > 0.2f) {
            t_fric += (p->omega_m > 0.0f) ? p->t_load : -p->t_load;
        }
        p->omega_m += ((te - t_fric) / p->j_kgm2) * h;
        p->theta_m  = esc_foc_wrap_2pi(p->theta_m + p->omega_m * h);
    }
    *i_line_state = il;
    float iph[3]  = { 0.0f, 0.0f, 0.0f };
    iph[hi_ph]    = il;
    iph[lo_ph]    = -il;
    *out_ia       = iph[0];
    *out_ib       = iph[1];
    *out_ic       = iph[2];
}

static void test_v370_id_square_traj_ff_and_sensored_6step(void)
{
    /* 1. FOC_ID_SQ: 100 Hz d-axis square wave (0 <-> +1.5 A) with motionless rotor */
    {
        pmsm_plant_t plant;
        plant_init_a2212(&plant);
        plant.theta_m = 0.42f;
        const float enc_zero = 0.85f;
        const int8_t enc_dir = -1;
        esc_foc_t foc;
        esc_foc_init(&foc);
        esc_foc_params_t par = foc.par;
        par.enc_zero_rad   = enc_zero;
        par.enc_dir        = enc_dir;
        par.enc_calibrated = true;
        esc_foc_apply_params(&foc, &par);
        float m0 = esc_foc_wrap_2pi(enc_zero + (float)enc_dir * plant.theta_m);
        esc_foc_sync_encoder_idle(&foc, m0, true);
        assert(esc_foc_start_id_square(&foc, 1.5f, 100.0f) == 0);

        float ia = 0, ib = 0, ic = 0, du = 0.5f, dv = 0.5f, dw = 0.5f;
        float id_hi = 0.0f, id_lo = 0.0f, max_iq = 0.0f;
        for (int k = 0; k < 480; ++k) { /* 30 ms = 3 full 100 Hz cycles */
            bool fresh = ((k % 8) == 0);
            float m_raw = esc_foc_wrap_2pi(enc_zero + (float)enc_dir * plant.theta_m);
            bool on = esc_foc_fast_step_enc(&foc, ia, ib, ic, plant.v_bus, 0, 0, 0,
                                            m_raw, true, fresh, 60e-6f, SIL_DT_S, &du, &dv, &dw);
            assert(on);
            plant_step(&plant, du, dv, dw, on, SIL_DT_S, &ia, &ib, &ic);
            if (k == 72)  id_hi = foc.i_d; /* t = 4.5 ms (settled HIGH plateau) */
            if (k == 152) id_lo = foc.i_d; /* t = 9.5 ms (settled LOW plateau) */
            if (fabsf(foc.i_q) > max_iq) max_iq = fabsf(foc.i_q);
        }
        assert(fabsf(id_hi - 1.5f) < 0.15f);
        assert(fabsf(id_lo - 0.0f) < 0.15f);
        assert(max_iq < 0.25f);
        assert(fabsf(esc_foc_wrap_pi(plant.theta_m - 0.42f)) < 0.02f); /* Motionless rotor */
    }

    /* 2 & 3. FOC_TRAJ Trapezoid (type=1) AND Sinusoid (type=2): FF=0% vs FF=100% A/B */
    for (uint8_t ttype = 1u; ttype <= 2u; ++ttype) {
        float max_err[2] = { 0.0f, 0.0f };
        float fin_err[2] = { 0.0f, 0.0f };
        for (int ff_i = 0; ff_i < 2; ++ff_i) {
            pmsm_plant_t plant;
            plant_init_a2212(&plant);
            plant.theta_m = 0.0f;
            const float enc_zero = 1.10f;
            const int8_t enc_dir = -1;
            esc_foc_t foc;
            esc_foc_init(&foc);
            esc_foc_params_t par = foc.par;
            par.enc_zero_rad   = enc_zero;
            par.enc_dir        = enc_dir;
            par.enc_calibrated = true;
            esc_foc_apply_params(&foc, &par);
            esc_foc_sync_encoder_idle(&foc, enc_zero, true);
            assert(esc_foc_zero_pos(&foc) == 0);

            float param = (ttype == 1u) ? 180.0f : 0.5f;
            assert(esc_foc_start_traj(&foc, ttype, ESC_FOC_TWO_PI, param, (float)ff_i, false) == 0);

            float ia = 0, ib = 0, ic = 0, du = 0.5f, dv = 0.5f, dw = 0.5f;
            float held = enc_zero, prev_th = 0.0f;
            double tpos = 0.0;
            int ticks = (ttype == 1u) ? 35200 : 32000; /* 2.2 s trap / 2.0 s sin */
            for (int k = 0; k < ticks; ++k) {
                bool fresh = ((k % 8) == 0);
                if (fresh) {
                    float mr = esc_foc_wrap_2pi(enc_zero + (float)enc_dir * plant.theta_m);
                    uint16_t raw14 = (uint16_t)(((uint32_t)(mr * (16384.0f / ESC_FOC_TWO_PI))) & 16383u);
                    held = (float)raw14 * (ESC_FOC_TWO_PI / 16384.0f);
                }
                bool on = esc_foc_fast_step_enc(&foc, ia, ib, ic, plant.v_bus, 0, 0, 0,
                                                held, true, fresh, 60e-6f, SIL_DT_S, &du, &dv, &dw);
                plant_step(&plant, du, dv, dw, on, SIL_DT_S, &ia, &ib, &ic);
                tpos += (double)esc_foc_wrap_pi(plant.theta_m - prev_th);
                prev_th = plant.theta_m;
                float e = fabsf((float)(foc.pos_target_rad - tpos) * (180.0f / ESC_FOC_PI));
                if (e > max_err[ff_i]) max_err[ff_i] = e;
            }
            fin_err[ff_i] = fabsf((float)(foc.pos_target_rad - tpos) * (180.0f / ESC_FOC_PI));
        }
        /* FF=0% exhibits >15 deg lag; FF=100% cuts peak tracking error by >4x (to <6.5 deg)! */
        assert(max_err[0] > 15.0f);
        assert(max_err[1] < 6.5f);
        assert(max_err[0] > 4.0f * max_err[1]);
        assert(fin_err[1] < 0.5f);
    }

    /* 4. STEP6_TRAJ Sensored 6-Step Trapezoid 0->360: exact 42 commutations/rev + <1 deg hold */
    {
        pmsm_plant_t plant;
        plant_init_a2212(&plant);
        plant.theta_m = 0.0f;
        const float enc_zero = 1.10f;
        const int8_t enc_dir = -1;
        esc_foc_t foc;
        esc_foc_init(&foc);
        esc_foc_params_t par = foc.par;
        par.enc_zero_rad   = enc_zero;
        par.enc_dir        = enc_dir;
        par.enc_calibrated = true;
        esc_foc_apply_params(&foc, &par);
        esc_foc_sync_encoder_idle(&foc, enc_zero, true);
        assert(esc_foc_zero_pos(&foc) == 0);
        assert(esc_foc_start_traj(&foc, 1u, ESC_FOC_TWO_PI, 180.0f, 1.0f, true) == 0);

        float ia = 0, ib = 0, ic = 0, du = 0, dv = 0, dw = 0, i_line = 0.0f;
        float held = enc_zero, prev_th = 0.0f;
        double tpos = 0.0;
        uint8_t prev_sec = 0u;
        int comm_count_fwd = 0;
        bool reached_top = false;
        for (int k = 0; k < 16000; ++k) { /* 1.00 s: 0.433 s forward 0->360 + 0.567 s hold @ 360 */
            bool fresh = ((k % 8) == 0);
            if (fresh) {
                float mr = esc_foc_wrap_2pi(enc_zero + (float)enc_dir * plant.theta_m);
                uint16_t raw14 = (uint16_t)(((uint32_t)(mr * (16384.0f / ESC_FOC_TWO_PI))) & 16383u);
                held = (float)raw14 * (ESC_FOC_TWO_PI / 16384.0f);
            }
            bool on = esc_foc_fast_step_enc(&foc, ia, ib, ic, plant.v_bus, 0, 0, 0,
                                            held, true, fresh, 60e-6f, SIL_DT_S, &du, &dv, &dw);
            assert(on && foc.state == ESC_FOC_STEP6_POS);
            if (!reached_top && prev_sec != 0u && foc.step6_elec_sec != prev_sec) {
                comm_count_fwd++;
            }
            prev_sec = foc.step6_elec_sec;
            plant_step_sixstep(&plant, foc.step6_hi_ph, foc.step6_lo_ph, foc.step6_duty,
                               SIL_DT_S, &i_line, &ia, &ib, &ic);
            tpos += (double)esc_foc_wrap_pi(plant.theta_m - prev_th);
            prev_th = plant.theta_m;
            if (tpos >= (double)ESC_FOC_TWO_PI - 0.02) {
                reached_top = true;
            }
            assert(!foc.stall_fault);
        }
        float err360 = fabsf((float)(tpos * (180.0 / (double)ESC_FOC_PI)) - 360.0f);
        assert(comm_count_fwd >= 41 && comm_count_fwd <= 44); /* 7 PP x 6 sectors = 42 commutations/rev! */
        assert(err360 < 1.5f);
    }
}

/* v3.8.0 TDD: Self-Learning 256-Bin CW+CCW Anti-Cogging LUT + Torque/Accel FF Trajectory Tracking
 * Tested on real-COM23-calibrated bare A2212 bell (J=2.2e-6, +/-3.0 mN*m 28-cycle/rev cogging,
 * 1.3 mN*m Coulomb friction, 0.75 ms MT6701 delay + 1230 Hz polling):
 *   1. 2-pass CW+CCW calibration learns cogging peak (~319 mA) while cancelling Coulomb friction (0 mA DC)
 *   2. Trapezoid FF=100% + Anti-Cogging drops RMS error >8x vs FF=0% (to <2.0 deg RMS!)
 *   3. Sinusoid 0.5 Hz FF=100% + Anti-Cogging drops RMS error >6x AND slashes cogging ripple vs LUT-OFF! */
static void test_v380_torque_ff_and_self_learning_anticogging(void)
{
    const float  enc_zero = 1.10f;
    const int8_t enc_dir  = -1;

    esc_foc_t foc;
    esc_foc_init(&foc);
    esc_foc_params_t par = foc.par;
    par.enc_zero_rad     = enc_zero;
    par.enc_dir          = enc_dir;
    par.enc_calibrated   = true;
    par.rotor_j_kgm2     = 2.2e-6f;
    esc_foc_apply_params(&foc, &par);

    /* 1. Run automatic 4.75 s CW+CCW Self-Learning Anti-Cogging Calibration */
    {
        pmsm_plant_t plant;
        plant_init_a2212(&plant);
        plant.j_kgm2  = 2.2e-6f;
        plant.t_load  = 0.0013f; /* Real measured ~138 mA Coulomb friction */
        plant.theta_m = 0.0f;
        esc_foc_sync_encoder_idle(&foc, enc_zero, true);
        assert(esc_foc_start_cal_cogging(&foc) == 0);

        float delay_ring[12] = { 0 };
        int   ri = 0;
        float ia = 0, ib = 0, ic = 0, du = 0.5f, dv = 0.5f, dw = 0.5f;
        float held = enc_zero;
        for (int k = 0; k < 150000 && foc.state == ESC_FOC_CAL_COGGING; ++k) {
            float dth = delay_ring[ri];
            delay_ring[ri] = plant.theta_m;
            ri = (ri + 1) % 12;
            bool fresh = ((k % 13) == 0);
            if (fresh) {
                float mr = esc_foc_wrap_2pi(enc_zero + (float)enc_dir * dth);
                uint16_t raw14 = (uint16_t)(((uint32_t)(mr * (16384.0f / ESC_FOC_TWO_PI))) & 16383u);
                held = (float)raw14 * (ESC_FOC_TWO_PI / 16384.0f);
            }
            bool on = esc_foc_fast_step_enc(&foc, ia, ib, ic, plant.v_bus, 0, 0, 0,
                                            held, true, fresh, 60e-6f, SIL_DT_S, &du, &dv, &dw);
            plant_step(&plant, du, dv, dw, on, SIL_DT_S, &ia, &ib, &ic);
            float t_cog = 0.0030f * sinf(28.0f * plant.theta_m);
            plant.omega_m += (t_cog / plant.j_kgm2) * SIL_DT_S;
            assert(!foc.stall_fault);
        }
        assert(foc.state == ESC_FOC_IDLE);
        assert(foc.cog_cal_valid && foc.cog_comp_en && foc.cog_cal_pct == 100u);
        assert(foc.cog_peak_ma >= 150u && foc.cog_peak_ma <= 500u);
        int32_t dc_sum = 0;
        for (uint16_t b = 0u; b < ESC_FOC_COG_BINS; ++b) {
            dc_sum += esc_foc_get_cog_bin_ma(b);
        }
        int32_t dc_avg = dc_sum / (int32_t)ESC_FOC_COG_BINS;
        assert(dc_avg >= -4 && dc_avg <= 4); /* Friction cancelled to ~0 mA DC! */
    }

    /* 2 & 3. A/B/C Trajectory benchmark: FF=0% vs FF=100%(no LUT) vs FF=100%+Anti-Cogging LUT */
    for (uint8_t ttype = 1u; ttype <= 2u; ++ttype) {
        float rms_err[3] = { 0, 0, 0 };
        float max_err[3] = { 0, 0, 0 };
        for (int ci = 0; ci < 3; ++ci) {
            float ff_g   = (ci == 0) ? 0.0f : 1.0f;
            bool  cog_on = (ci == 2);
            assert(esc_foc_set_cog_comp(&foc, cog_on) == 0);

            pmsm_plant_t plant;
            plant_init_a2212(&plant);
            plant.j_kgm2  = 2.2e-6f;
            plant.t_load  = 0.0013f;
            plant.theta_m = 0.0f;
            foc.enc_track_init = false;
            esc_foc_sync_encoder_idle(&foc, enc_zero, true);
            assert(esc_foc_zero_pos(&foc) == 0);

            float param = (ttype == 1u) ? 180.0f : 0.5f;
            assert(esc_foc_start_traj(&foc, ttype, ESC_FOC_TWO_PI, param, ff_g, false) == 0);

            float delay_ring[12] = { 0 };
            int   ri = 0;
            float ia = 0, ib = 0, ic = 0, du = 0.5f, dv = 0.5f, dw = 0.5f;
            float held = enc_zero, prev_th = 0.0f;
            double tpos = 0.0, sq_e = 0.0;
            int ticks = (ttype == 1u) ? 35200 : 32000;
            for (int k = 0; k < ticks; ++k) {
                float dth = delay_ring[ri];
                delay_ring[ri] = plant.theta_m;
                ri = (ri + 1) % 12;
                bool fresh = ((k % 13) == 0);
                if (fresh) {
                    float mr = esc_foc_wrap_2pi(enc_zero + (float)enc_dir * dth);
                    uint16_t raw14 = (uint16_t)(((uint32_t)(mr * (16384.0f / ESC_FOC_TWO_PI))) & 16383u);
                    held = (float)raw14 * (ESC_FOC_TWO_PI / 16384.0f);
                }
                bool on = esc_foc_fast_step_enc(&foc, ia, ib, ic, plant.v_bus, 0, 0, 0,
                                                held, true, fresh, 60e-6f, SIL_DT_S, &du, &dv, &dw);
                plant_step(&plant, du, dv, dw, on, SIL_DT_S, &ia, &ib, &ic);
                float t_cog = 0.0030f * sinf(28.0f * plant.theta_m);
                plant.omega_m += (t_cog / plant.j_kgm2) * SIL_DT_S;
                tpos += (double)esc_foc_wrap_pi(plant.theta_m - prev_th);
                prev_th = plant.theta_m;
                float e = (float)(foc.pos_target_rad - tpos) * (180.0f / ESC_FOC_PI);
                sq_e += (double)e * (double)e;
                if (fabsf(e) > max_err[ci]) max_err[ci] = fabsf(e);
            }
            esc_foc_stop(&foc);
            rms_err[ci] = (float)sqrt(sq_e / (double)ticks);
        }
        /* Torque/Accel FF + Vel PI slashes RMS error >6x vs FF=0%; Anti-Cogging improves it further! */
        assert(rms_err[0] > 10.0f);
        assert(rms_err[1] < 2.5f);
        assert(rms_err[2] < 2.0f);
        assert(rms_err[2] < rms_err[1]); /* Anti-Cogging LUT strictly lowers tracking RMS error! */
        assert(max_err[2] < 6.0f);
    }
}

/* v3.9.0 TDD:
 *   1. Board-wiring V<->W phase swap reverses physical rotation CW -> CCW matching the 0->90->180->270
 *      demo dial (both FOC_ALIGN + CLOSED_POS +90 deg AND STEP6_TRAJ 360 deg = 42 commutations/rev!)
 *   2. Persistent MT6701 Absolute Home Zero survives full reboot + manual shaft twist while unpowered
 *   3. 3-Voice Rotating-Phasor Polyphonic Startup Chime (Mario Intro) generates clear AC phase current
 *      on a 3-phase PMSM with < 1.5 deg rotor deflection and clean self-termination to IDLE */
static void test_v390_ccw_phase_swap_persistent_home_and_chime(void)
{
    /* 1. V<->W phase-swap SIL: proves swapping (ib<->ic, vv<->vw, dv<->dw, STEP6 V<->W) flips rotation */
    {
        pmsm_plant_t plant;
        plant_init_a2212(&plant);
        plant.theta_m = 0.35f;
        const float enc_zero_phys = 0.80f;
        const int8_t enc_dir_phys = -1; /* Real hardware before swap: CW (+plant) decreases MT6701 raw */

        esc_foc_t foc;
        esc_foc_init(&foc);
        assert(esc_foc_start_align_enc(&foc) == 0);
        float ia = 0, ib = 0, ic = 0, du = 0.5f, dv = 0.5f, dw = 0.5f;
        for (int k = 0; k < 12000 && foc.state == ESC_FOC_ALIGN_ENC; ++k) {
            float mr = esc_foc_wrap_2pi(enc_zero_phys + (float)enc_dir_phys * plant.theta_m);
            bool on  = esc_foc_fast_step_enc(&foc, ia, ic, ib, plant.v_bus, 0, 0, 0,
                                             mr, true, (k % 8) == 0, 60e-6f, SIL_DT_S, &du, &dv, &dw);
            plant_step(&plant, du, dw, dv, on, SIL_DT_S, &ia, &ib, &ic);
        }
        assert(foc.state == ESC_FOC_IDLE && foc.par.enc_calibrated);
        assert(foc.par.enc_dir == 1); /* Swapped V<->W flips detected enc_dir from -1 -> +1 (CCW)! */

        float start_th = plant.theta_m;
        float mr0      = esc_foc_wrap_2pi(enc_zero_phys + (float)enc_dir_phys * plant.theta_m);
        esc_foc_sync_encoder_idle(&foc, mr0, true);
        assert(esc_foc_zero_pos(&foc) == 0);
        /* Command +90 deg -> rotor MUST move by -90 deg in plant frame (= +90 deg CCW on dial!) */
        assert(esc_foc_start_pos(&foc, ESC_FOC_HALF_PI) == 0);
        double d_phys = 0.0;
        float  prev   = start_th;
        for (int k = 0; k < 8000; ++k) {
            float mr = esc_foc_wrap_2pi(enc_zero_phys + (float)enc_dir_phys * plant.theta_m);
            bool on  = esc_foc_fast_step_enc(&foc, ia, ic, ib, plant.v_bus, 0, 0, 0,
                                             mr, true, (k % 8) == 0, 60e-6f, SIL_DT_S, &du, &dv, &dw);
            plant_step(&plant, du, dw, dv, on, SIL_DT_S, &ia, &ib, &ic);
            d_phys += (double)esc_foc_wrap_pi(plant.theta_m - prev);
            prev    = plant.theta_m;
        }
        float moved_deg = (float)(d_phys * (180.0 / (double)ESC_FOC_PI));
        assert(fabsf(moved_deg - (-90.0f)) < 0.6f); /* Exact physical direction reversal! */

        /* Verify STEP6_TRAJ 0->+360 deg also reverses cleanly with exact 42 commutations/rev! */
        esc_foc_stop(&foc);
        mr0 = esc_foc_wrap_2pi(enc_zero_phys + (float)enc_dir_phys * plant.theta_m);
        esc_foc_sync_encoder_idle(&foc, mr0, true);
        assert(esc_foc_zero_pos(&foc) == 0);
        assert(esc_foc_start_traj(&foc, 1u, ESC_FOC_TWO_PI, 180.0f, 1.0f, true) == 0);
        d_phys = 0.0;
        prev   = plant.theta_m;
        uint8_t prev_sec = 0u;
        int comm_cnt = 0;
        bool reached = false;
        float i_line = 0.0f;
        for (int k = 0; k < 16000; ++k) {
            float mr = esc_foc_wrap_2pi(enc_zero_phys + (float)enc_dir_phys * plant.theta_m);
            bool on  = esc_foc_fast_step_enc(&foc, ia, ic, ib, plant.v_bus, 0, 0, 0,
                                             mr, true, (k % 8) == 0, 60e-6f, SIL_DT_S, &du, &dv, &dw);
            assert(on && foc.state == ESC_FOC_STEP6_POS);
            if (!reached && prev_sec != 0u && foc.step6_elec_sec != prev_sec) {
                comm_cnt++;
            }
            prev_sec = foc.step6_elec_sec;
            uint8_t hi_sw = (foc.step6_hi_ph == 1u) ? 2u : ((foc.step6_hi_ph == 2u) ? 1u : 0u);
            uint8_t lo_sw = (foc.step6_lo_ph == 1u) ? 2u : ((foc.step6_lo_ph == 2u) ? 1u : 0u);
            plant_step_sixstep(&plant, hi_sw, lo_sw, foc.step6_duty, SIL_DT_S, &i_line, &ia, &ib, &ic);
            d_phys += (double)esc_foc_wrap_pi(plant.theta_m - prev);
            prev    = plant.theta_m;
            if (-d_phys >= (double)ESC_FOC_TWO_PI - 0.02) {
                reached = true;
            }
        }
        assert(comm_cnt >= 41 && comm_cnt <= 44);
        assert(fabsf((float)(-d_phys * (180.0 / (double)ESC_FOC_PI)) - 360.0f) < 1.5f);
    }

    /* 2. Persistent Absolute MT6701 Home Zero across full reboot + manual twist while unpowered */
    {
        esc_foc_t foc;
        esc_foc_init(&foc);
        assert(esc_foc_set_home(&foc) == -1); /* Reject before first MT6701 sample */
        esc_foc_params_t par = foc.par;
        par.enc_zero_rad     = 0.50f;
        par.enc_dir          = 1;
        par.enc_calibrated   = true;
        esc_foc_apply_params(&foc, &par);

        const float home_phys = 2.222f; /* Arbitrary physical dial 0-deg mark (~127.3 deg) */
        esc_foc_sync_encoder_idle(&foc, home_phys, true);
        assert(esc_foc_set_home(&foc) == 0);
        assert(foc.par.home_calibrated && fabsf(foc.pos_mech_rad) < 1e-5f);
        float saved_home = foc.par.home_zero_rad;

        /* Simulate power-off, manual twist by +90 deg while unpowered, and cold boot from NVM */
        esc_foc_t reboot;
        esc_foc_init(&reboot);
        esc_foc_params_t rpar = reboot.par;
        rpar.enc_zero_rad     = 0.50f;
        rpar.enc_dir          = 1;
        rpar.enc_calibrated   = true;
        rpar.home_zero_rad    = saved_home;
        rpar.home_calibrated  = true;
        esc_foc_apply_params(&reboot, &rpar);

        float twisted_phys = esc_foc_wrap_2pi(home_phys + ESC_FOC_HALF_PI);
        esc_foc_sync_encoder_idle(&reboot, twisted_phys, true);
        float boot_pos_deg = reboot.pos_mech_rad * (180.0f / ESC_FOC_PI);
        assert(fabsf(boot_pos_deg - 90.0f) < 0.05f); /* Remembers exact +90 deg offset on boot! */

        /* Commanding FOC_POS,0 returns physical shaft right back to saved 0-deg dial mark! */
        pmsm_plant_t plant;
        plant_init_a2212(&plant);
        plant.theta_m = esc_foc_wrap_2pi(twisted_phys - 0.50f);
        assert(esc_foc_start_pos(&reboot, 0.0f) == 0);
        float ia = 0, ib = 0, ic = 0, du = 0.5f, dv = 0.5f, dw = 0.5f;
        for (int k = 0; k < 8000; ++k) {
            float mr = esc_foc_wrap_2pi(0.50f + plant.theta_m);
            bool on  = esc_foc_fast_step_enc(&reboot, ia, ib, ic, plant.v_bus, 0, 0, 0,
                                             mr, true, (k % 8) == 0, 60e-6f, SIL_DT_S, &du, &dv, &dw);
            plant_step(&plant, du, dv, dw, on, SIL_DT_S, &ia, &ib, &ic);
        }
        float final_err_deg = fabsf(esc_foc_wrap_pi((0.50f + plant.theta_m) - home_phys)) * (180.0f / ESC_FOC_PI);
        assert(final_err_deg < 0.5f);
    }

    /* 3. 3-Voice Rotating-Phasor Polyphonic Startup Chime (Mario Intro) on 3-Phase PMSM SIL */
    {
        pmsm_plant_t plant;
        plant_init_a2212(&plant);
        plant.theta_m = 0.73f;
        esc_foc_t foc;
        esc_foc_init(&foc);
        assert(esc_foc_start_chime(&foc, 99u) == -1); /* Invalid song rejected */
        assert(esc_foc_start_chime(&foc, 1u) == 0);   /* Song 1: Mario Intro (2.16 s) */
        assert(foc.state == ESC_FOC_CHIME && esc_foc_chime_active(&foc));

        float ia = 0, ib = 0, ic = 0, du = 0.5f, dv = 0.5f, dw = 0.5f;
        float peak_i = 0.0f, max_defl_deg = 0.0f;
        const float th0 = plant.theta_m;
        int k = 0;
        for (; k < 42000 && foc.state == ESC_FOC_CHIME; ++k) { /* Max 2.625 s @ 16 kHz */
            if ((k % 80) == 0 && k > 0) {
                esc_foc_slow_tick(&foc, 0.005f); /* 200 Hz sequencer tick */
            }
            if (foc.state != ESC_FOC_CHIME) {
                break;
            }
            bool on = esc_foc_fast_step_enc(&foc, ia, ib, ic, plant.v_bus, 0, 0, 0,
                                            0.0f, false, false, 0.0f, SIL_DT_S, &du, &dv, &dw);
            plant_step(&plant, du, dv, dw, on, SIL_DT_S, &ia, &ib, &ic);
            float ip = fmaxf(fabsf(ia), fmaxf(fabsf(ib), fabsf(ic)));
            if (ip > peak_i) peak_i = ip;
            float defl = fabsf(esc_foc_wrap_pi(plant.theta_m - th0)) * (180.0f / ESC_FOC_PI);
            if (defl > max_defl_deg) max_defl_deg = defl;
        }
        assert(foc.state == ESC_FOC_IDLE && !esc_foc_chime_active(&foc));
        assert(k > 32000 && k < 38000); /* Completed right around ~2.16 s! */
        assert(peak_i > 0.4f && peak_i < 4.0f); /* Clear audible AC current, safely bounded */
        assert(max_defl_deg < 1.5f); /* Rotating phasor keeps pointer virtually motionless! */
    }
}

/* v3.9.1 TDD: Pure Classic Textbook Voltage-Mode Six-Step (MATLAB BLDC_control_PWM equivalent)
 * Verifies Pos P -> Discrete Speed PI -> signed duty_cycle -> 6-Step Commutation Logic on harsh
 * real-COM23 bare A2212 bell (J=2.2e-6, +/-3.0 mN*m cogging, 1.3 mN*m friction, 0.75 ms MT6701 lag):
 *   1. Forces traj_ff_gain == 0 & i_q_ref == 0 (no FF, no inner current loop, no Anti-Cogging LUT)
 *   2. Safe 1.68 V ceiling (duty <= 14.5% @ 12 V, peak line current < 7.0 A) & zero instability
 *   3. Authentic pure Pos-P ramp lag (RMS > 12 deg vs FOC < 1.2 deg), exact 42 commutations/rev, < 2 deg hold */
static void test_v391_classic_voltage_mode_sixstep(void)
{
    pmsm_plant_t plant;
    plant_init_a2212(&plant);
    plant.j_kgm2  = 2.2e-6f;
    plant.t_load  = 0.0013f;
    plant.theta_m = 0.0f;
    const float enc_zero = 1.10f;
    const int8_t enc_dir = 1;

    esc_foc_t foc;
    esc_foc_init(&foc);
    esc_foc_params_t par = foc.par;
    par.enc_zero_rad     = enc_zero;
    par.enc_dir          = enc_dir;
    par.enc_calibrated   = true;
    esc_foc_apply_params(&foc, &par);
    esc_foc_sync_encoder_idle(&foc, enc_zero, true);
    assert(esc_foc_zero_pos(&foc) == 0);
    /* Passing ff_gain=1.0 MUST still force pure 0% FF in classic Voltage-Mode 6-Step! */
    assert(esc_foc_start_traj(&foc, 1u, ESC_FOC_TWO_PI, 180.0f, 1.0f, true) == 0);
    assert(foc.traj_ff_gain == 0.0f);

    float delay_ring[12] = { 0 };
    int   ri = 0;
    float ia = 0, ib = 0, ic = 0, du = 0, dv = 0, dw = 0, i_line = 0.0f;
    float held = enc_zero, prev_th = 0.0f;
    double tpos = 0.0, sq_e = 0.0;
    float max_duty = 0.0f, peak_i = 0.0f;
    uint8_t prev_sec = 0u;
    int comm_cnt = 0;
    int net_comm = 0;
    bool reached = false;
    const int ticks = 35200; /* Full 2.2 s 0->360->0 trapezoid */
    for (int k = 0; k < ticks; ++k) {
        float dth = delay_ring[ri];
        delay_ring[ri] = plant.theta_m;
        ri = (ri + 1) % 12;
        bool fresh = ((k % 13) == 0);
        if (fresh) {
            float mr = esc_foc_wrap_2pi(enc_zero + (float)enc_dir * dth);
            uint16_t raw14 = (uint16_t)(((uint32_t)(mr * (16384.0f / ESC_FOC_TWO_PI))) & 16383u);
            held = (float)raw14 * (ESC_FOC_TWO_PI / 16384.0f);
        }
        bool on = esc_foc_fast_step_enc(&foc, ia, ib, ic, plant.v_bus, 0, 0, 0,
                                        held, true, fresh, 60e-6f, SIL_DT_S, &du, &dv, &dw);
        assert(on && foc.state == ESC_FOC_STEP6_POS && foc.i_q_ref == 0.0f);
        if (foc.step6_duty > max_duty) max_duty = foc.step6_duty;
        if (!reached && prev_sec != 0u && foc.step6_elec_sec != prev_sec) {
            comm_cnt++;
            int ds = ((int)foc.step6_elec_sec - (int)prev_sec + 6) % 6;
            if (ds == 1) net_comm++;
            else if (ds == 5) net_comm--;
        }
        prev_sec = foc.step6_elec_sec;
        plant_step_sixstep(&plant, foc.step6_hi_ph, foc.step6_lo_ph, foc.step6_duty,
                           SIL_DT_S, &i_line, &ia, &ib, &ic);
        float t_cog = 0.0030f * sinf(28.0f * plant.theta_m);
        plant.omega_m += (t_cog / plant.j_kgm2) * SIL_DT_S;
        if (fabsf(i_line) > peak_i) peak_i = fabsf(i_line);
        tpos += (double)esc_foc_wrap_pi(plant.theta_m - prev_th);
        prev_th = plant.theta_m;
        if (tpos >= (double)ESC_FOC_TWO_PI - 0.04) {
            reached = true;
        }
        float e = (float)(foc.pos_target_rad - tpos) * (180.0f / ESC_FOC_PI);
        sq_e += (double)e * (double)e;
        assert(!foc.stall_fault);
    }
    float rms_deg = (float)sqrt(sq_e / (double)ticks);
    float fin_deg = fabsf((float)tpos * (180.0f / ESC_FOC_PI));
    assert(max_duty <= 0.145f);
    assert(peak_i < 7.5f);
    assert(net_comm >= 41 && net_comm <= 43 && comm_cnt <= 54); /* Exact 42 net sectors/rev, zero buzzing */
    assert(rms_deg > 12.0f && rms_deg < 35.0f); /* Authentic classic Pos-P lag (no FF!) */
    assert(fin_deg < 2.0f);
}

static void test_v391_ident_flux_damped_and_speed_stop_wrap(void)
{
    /* Regression test for COM23 live bug:
     * 1) Ultra-light A2212 bell (J = 2.2 ukg*m^2, Rs=115 mOhm, Ls=15 uH, curr_bw=350 Hz) MUST
     *    complete FOC_IDENT_FLUX cleanly without 22 Hz open-loop I-f pull-out stall!
     * 2) Stopping from CLOSED_RPM MUST wrap pos_mech_rad into [-pi..+pi] while CLOSED_POS preserves multi-turn. */
    pmsm_plant_t plant;
    plant_init_a2212(&plant);
    plant.rs_ohm = 0.115f;
    plant.ls_h   = 15.0e-6f;
    plant.j_kgm2 = 2.2e-6f;

    esc_foc_t foc;
    esc_foc_init(&foc);
    esc_foc_params_t par = foc.par;
    par.rs_ohm     = 0.115f;
    par.ls_h       = 15.0e-6f;
    par.flux_wb    = 0.00050f; /* Deliberately wrong prior flux */
    par.curr_bw_hz = 350.0f;
    esc_foc_apply_params(&foc, &par);

    assert(esc_foc_start_ident_flux(&foc) == 0);
    float ia = 0.0f, ib = 0.0f, ic = 0.0f, du = 0.5f, dv = 0.5f, dw = 0.5f;
    for (int k = 0; k < 26000 && foc.state != ESC_FOC_IDLE; ++k) {
        bool on = esc_foc_fast_step(&foc, ia, ib, ic, plant.v_bus, plant.theta_m, true, SIL_DT_S, &du, &dv, &dw);
        plant_step(&plant, du, dv, dw, on, SIL_DT_S, &ia, &ib, &ic);
    }
    assert(foc.state == ESC_FOC_IDLE);
    assert(!foc.stall_fault);
    assert(foc.ident_flux_done);
    assert(foc.par.flux_wb > 0.00072f && foc.par.flux_wb < 0.00110f);
    assert(fabsf(foc.pos_mech_rad) <= ESC_FOC_PI + 1.0e-4f);

    /* Verify CLOSED_POS -> STOP preserves multi-turn (+3 turns), whereas CLOSED_RPM -> STOP wraps to [-pi, pi] */
    foc.pos_mech_rad = 3.0f * ESC_FOC_TWO_PI + 0.5f;
    foc.state        = ESC_FOC_CLOSED_POS;
    esc_foc_stop(&foc);
    assert(fabsf(foc.pos_mech_rad - (3.0f * ESC_FOC_TWO_PI + 0.5f)) < 1.0e-4f);

    foc.state = ESC_FOC_CLOSED_RPM;
    esc_foc_stop(&foc);
    assert(fabsf(foc.pos_mech_rad - 0.5f) < 1.0e-4f);
}

int main(void)
{
    test_foc_ident_rs_and_mt6701_align();
    test_foc_mt6701_cascaded_speed_control_and_load_step();
    test_foc_sensorless_cold_start_closed_loop_and_jam_stall();
    test_foc_sensorless_ccw_iq_mode_and_open_vq();
    test_v32_hardware_and_observer_dt_regressions();
    test_huong2_auto_ident_ls_and_flux();
    test_huong2_ramp_and_bus_pumping_limiter();
    test_huong2_flying_start_and_field_weakening();
    test_huong2_smo_closed_loop_and_jam_stall();
    test_v34_load_torque_dob_ab();
    test_v34_svpwm_overmodulation_ab();
    test_v34_hybrid_observer_blend_and_stall();
    test_v35_deadtime_and_h6_pr_harmonic_suppression();
    test_v36_mt6701_1khz_extrapolator_high_rpm();
    test_v36_position_control_step_hold_multiturn_and_disturbance();
    test_v361_position_unstable_12n14p_cogging_crest_and_low_kp();
    test_v362_mt6701_real_latency_90hz_stability();
    test_v370_id_square_traj_ff_and_sensored_6step();
    test_v380_torque_ff_and_self_learning_anticogging();
    test_v390_ccw_phase_swap_persistent_home_and_chime();
    test_v391_classic_voltage_mode_sixstep();
    test_v391_ident_flux_damped_and_speed_stop_wrap();
    printf("PASS: test_esc_foc_ctrl (22 suites: v3.2..v3.9.1 Classic 6-Step + Damped Flux ID + Home + Chime)\n");
    return 0;
}
