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
            if (p->omega_m > 0.5f) {
                drag += p->t_load;
            } else if (p->omega_m < -0.5f) {
                drag -= p->t_load;
            } else if (fabsf(te) <= p->t_load) {
                te   = 0.0f;
                drag = 0.0f;
            }
            p->omega_m += ((te - drag) / p->j_kgm2) * h;
            p->theta_m  = esc_foc_wrap_2pi(p->theta_m + p->omega_m * h);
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

    /* 2. FOC_OPEN at 1 mV under +-0.5 A sensor noise must NOT trigger dead-time limit-cycle */
    esc_foc_t foc;
    esc_foc_init(&foc);
    assert(foc.par.deadtime_frac == 0.0f);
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
    printf("PASS: test_esc_foc_ctrl (12 suites: v3.2 + v3.3 Huong2 + v3.4 DOB/OVM/Hybrid)\n");
    return 0;
}
