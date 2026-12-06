/*
 * huong2_data_bench.c — Real-Data-Calibrated Verification Benchmark for FOC v3.3.0 (Huong 2)
 * Compiles directly against production C99 core (esc_foc_ctrl.c, esc_foc_observer.c, esc_foc_smo.c, esc_foc_math.c).
 * Uses real bench parameters extracted from 2026-12-07 COM23 datasets:
 *   Rs = 0.105 Ohm (cold IDENT 0.0927), Ls = 25 uH, psi_f = 895.1 uWb, dt_frac = 0.0213,
 *   Vbus = 12.011 V diode-blocked adapter + 3000 uF C_bus, INA240 noise sigma = 30 mA.
 */
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "esc_foc_ctrl.h"
#include "esc_foc_math.h"
#include "esc_foc_observer.h"
#include "esc_foc_smo.h"

#define DT_S        62.5e-6f /* 16.000 kHz */
#define SLOW_DECIM  80       /* 5.0 ms (200 Hz) */

typedef struct {
    float rs_ohm;
    float ls_d_h;
    float ls_q_h;
    float flux_wb;
    float j_kgm2;
    float b_visc;
    float t_coulomb;
    float v_bus;
    float v_adapter;
    float c_bus_f;
    float dt_frac;
    float noise_i_a;      /* Real INA240 ~30 mA RMS phase noise */
    float noise_v_v;      /* Real divider ~10 mV RMS phase voltage noise */
    bool  adapter_bus;    /* Diode-blocked 12V adapter bus-pumping dynamics */
    bool  pwm_1tick_lag;  /* Realistic 1-tick TIM1 preload latency */
    bool  jammed;
    uint8_t pp;

    float i_alpha, i_beta;
    float omega_m, theta_m;
    float du_prev, dv_prev, dw_prev;
    bool  on_prev;
    float v_ph_u, v_ph_v, v_ph_w;
    float v_bus_max, v_bus_min;
    float i_peak_abs;
    uint32_t rng;
} bench_plant_t;

static float rand_gauss(uint32_t *state)
{
    /* Box-Muller via LCG (deterministic & reproducible) */
    float sum = 0.0f;
    for (int i = 0; i < 6; ++i) {
        *state = (*state) * 1664525u + 1013904223u;
        sum += (float)((*state) >> 16) / 65536.0f;
    }
    return (sum - 3.0f) * 1.41421356f; /* ~N(0, 1) */
}

static void bench_plant_init(bench_plant_t *p)
{
    p->rs_ohm        = 0.105f;
    p->ls_d_h        = 25.0e-6f;
    p->ls_q_h        = 25.0e-6f;
    p->flux_wb       = 0.0008951f; /* Exact 2026-12-07 linear BEMF fit */
    p->j_kgm2        = 4.5e-6f;
    p->b_visc        = 1.2e-5f;
    p->t_coulomb     = 0.0006f;
    p->v_bus         = 12.011f;
    p->v_adapter     = 12.011f;
    p->c_bus_f       = 3000.0e-6f;
    p->dt_frac       = 0.0213f;    /* Exact 2026-12-07 FOC_IDENT 1200 ns intercept */
    p->noise_i_a     = 0.030f;     /* Real 2026-12-07 idle INA240 noise (26.5-32.5 mA) */
    p->noise_v_v     = 0.015f;
    p->adapter_bus   = false;
    p->pwm_1tick_lag = false;
    p->jammed        = false;
    p->pp            = 7u;
    p->i_alpha = p->i_beta = 0.0f;
    p->omega_m = 0.0f;
    p->theta_m = 0.35f;
    p->du_prev = p->dv_prev = p->dw_prev = 0.5f;
    p->on_prev = false;
    p->v_ph_u = p->v_ph_v = p->v_ph_w = 0.0f;
    p->v_bus_max = p->v_bus_min = p->v_bus;
    p->i_peak_abs = 0.0f;
    p->rng = 0x20261207u;
}

static void bench_plant_step(bench_plant_t *p, float du_cmd, float dv_cmd, float dw_cmd, bool on_cmd,
                             float *out_ia, float *out_ib, float *out_ic,
                             float *out_vu, float *out_vv, float *out_vw)
{
    float du = p->pwm_1tick_lag ? p->du_prev : du_cmd;
    float dv = p->pwm_1tick_lag ? p->dv_prev : dv_cmd;
    float dw = p->pwm_1tick_lag ? p->dw_prev : dw_cmd;
    bool  on = p->pwm_1tick_lag ? p->on_prev : on_cmd;
    p->du_prev = du_cmd; p->dv_prev = dv_cmd; p->dw_prev = dw_cmd; p->on_prev = on_cmd;

    const int   nsub = 10;
    const float h    = DT_S / (float)nsub;
    for (int s = 0; s < nsub; ++s) {
        float theta_e = esc_foc_wrap_2pi((float)p->pp * p->theta_m);
        float omega_e = (float)p->pp * p->omega_m;
        float se = sinf(theta_e), ce = cosf(theta_e);
        float ea = -omega_e * p->flux_wb * se;
        float eb =  omega_e * p->flux_wb * ce;

        if (!on) {
            float e_u = ea;
            float e_v = -0.5f * ea + ESC_FOC_SQRT3_OVER_2 * eb;
            float e_w = -0.5f * ea - ESC_FOC_SQRT3_OVER_2 * eb;
            float vn  = 0.5f * p->v_bus;
            p->v_ph_u = esc_foc_clampf(vn + e_u, 0.0f, p->v_bus);
            p->v_ph_v = esc_foc_clampf(vn + e_v, 0.0f, p->v_bus);
            p->v_ph_w = esc_foc_clampf(vn + e_w, 0.0f, p->v_bus);
            p->i_alpha *= 0.8f;
            p->i_beta  *= 0.8f;
        } else {
            float ia_c = p->i_alpha;
            float ib_c = -0.5f * p->i_alpha + ESC_FOC_SQRT3_OVER_2 * p->i_beta;
            float ic_c = -0.5f * p->i_alpha - ESC_FOC_SQRT3_OVER_2 * p->i_beta;
            float va_t = (du - 0.5f) * p->v_bus - esc_foc_deadtime_comp(ia_c, p->v_bus, p->dt_frac, 0.25f);
            float vb_t = (dv - 0.5f) * p->v_bus - esc_foc_deadtime_comp(ib_c, p->v_bus, p->dt_frac, 0.25f);
            float vc_t = (dw - 0.5f) * p->v_bus - esc_foc_deadtime_comp(ic_c, p->v_bus, p->dt_frac, 0.25f);
            float val = 0.0f, vbe = 0.0f;
            esc_foc_clarke(va_t, vb_t, vc_t, &val, &vbe);

            /* Support salient Ld/Lq motor ODE in rotor d-q frame for TC7 saliency check */
            float id =  p->i_alpha * ce + p->i_beta * se;
            float iq = -p->i_alpha * se + p->i_beta * ce;
            float vd =  val * ce + vbe * se;
            float vq = -val * se + vbe * ce;
            float did = (vd - p->rs_ohm * id + omega_e * p->ls_q_h * iq) / p->ls_d_h;
            float diq = (vq - p->rs_ohm * iq - omega_e * (p->ls_d_h * id + p->flux_wb)) / p->ls_q_h;
            id = esc_foc_clampf(id + did * h, -25.0f, 25.0f);
            iq = esc_foc_clampf(iq + diq * h, -25.0f, 25.0f);
            /* Rotate back using theta_e(t + h) so rotating-frame derivative matches stationary ODE */
            float th_en = esc_foc_wrap_2pi(theta_e + omega_e * h);
            float sen   = sinf(th_en), cen = cosf(th_en);
            p->i_alpha = id * cen - iq * sen;
            p->i_beta  = id * sen + iq * cen;

            float imag = hypotf(id, iq);
            if (imag > p->i_peak_abs) p->i_peak_abs = imag;

            if (p->adapter_bus && p->v_bus > 4.0f) {
                float p_inv = 1.5f * (val * p->i_alpha + vbe * p->i_beta);
                float i_inv = p_inv / p->v_bus;
                float i_adp = (p->v_bus < p->v_adapter) ? ((p->v_adapter - p->v_bus) / 0.15f) : 0.0f;
                float i_bld = p->v_bus / 200.0f;
                p->v_bus += ((i_adp - i_inv - i_bld) / p->c_bus_f) * h;
                if (p->v_bus > p->v_bus_max) p->v_bus_max = p->v_bus;
                if (p->v_bus < p->v_bus_min) p->v_bus_min = p->v_bus;
            }
        }

        float iq_t = -p->i_alpha * se + p->i_beta * ce;
        float id_t =  p->i_alpha * ce + p->i_beta * se;
        float te   = 1.5f * (float)p->pp * (p->flux_wb * iq_t + (p->ls_d_h - p->ls_q_h) * id_t * iq_t);
        if (p->jammed) {
            p->omega_m = 0.0f;
        } else {
            float drag = p->b_visc * p->omega_m;
            if (p->omega_m > 0.5f) drag += p->t_coulomb;
            else if (p->omega_m < -0.5f) drag -= p->t_coulomb;
            else if (fabsf(te) <= p->t_coulomb) { te = 0.0f; drag = 0.0f; }
            p->omega_m += ((te - drag) / p->j_kgm2) * h;
            p->theta_m  = esc_foc_wrap_2pi(p->theta_m + p->omega_m * h);
        }
    }

    float ia = p->i_alpha;
    float ib = -0.5f * p->i_alpha + ESC_FOC_SQRT3_OVER_2 * p->i_beta;
    float ic = -0.5f * p->i_alpha - ESC_FOC_SQRT3_OVER_2 * p->i_beta;
    *out_ia = ia + p->noise_i_a * rand_gauss(&p->rng);
    *out_ib = ib + p->noise_i_a * rand_gauss(&p->rng);
    *out_ic = ic + p->noise_i_a * rand_gauss(&p->rng);
    *out_vu = p->v_ph_u + p->noise_v_v * rand_gauss(&p->rng);
    *out_vv = p->v_ph_v + p->noise_v_v * rand_gauss(&p->rng);
    *out_vw = p->v_ph_w + p->noise_v_v * rand_gauss(&p->rng);
}

/* ==================== TC1: Auto-IDENT (Rs, obs_dt_frac, Ls, psi_f) ==================== */
static int run_tc1(const char *out_dir)
{
    int fails = 0;
    char path[512];
    snprintf(path, sizeof(path), "%s/tc1_auto_ident.csv", out_dir);
    FILE *fp = fopen(path, "w");
    fprintf(fp, "case,true_rs_mohm,meas_rs_mohm,true_dt_pm,meas_dt_pm,true_ls_uh,meas_ls_uh,true_flux_uwb,meas_flux_uwb,pass\n");

    struct { const char *name; float rs, ls, flux, dt, init_flux; } cases[] = {
        {"A2212_nominal_1200ns",  0.105f, 25e-6f, 0.000895f, 0.0213f, 0.001200f},
        {"A2212_cold_93mohm",     0.093f, 25e-6f, 0.000895f, 0.0213f, 0.000600f},
        {"Low_Ls_15uH",           0.105f, 15e-6f, 0.000895f, 0.0213f, 0.001100f},
        {"High_Ls_60uH",          0.160f, 60e-6f, 0.001250f, 0.0213f, 0.000800f},
        {"Worst_DT_3000ns",       0.124f, 25e-6f, 0.000895f, 0.0510f, 0.001200f},
    };
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        bench_plant_t pl; bench_plant_init(&pl);
        pl.rs_ohm = cases[i].rs; pl.ls_d_h = pl.ls_q_h = cases[i].ls;
        pl.flux_wb = cases[i].flux; pl.dt_frac = cases[i].dt; pl.theta_m = 0.0f;

        esc_foc_t foc; esc_foc_init(&foc);
        esc_foc_params_t par = foc.par;
        par.rs_ohm = 0.20f; par.ls_h = 40e-6f; par.flux_wb = cases[i].init_flux;
        esc_foc_apply_params(&foc, &par);

        esc_foc_start_ident_rs(&foc);
        float ia=0, ib=0, ic=0, vu=0, vv=0, vw=0, du=0.5f, dv=0.5f, dw=0.5f;
        for (int k = 0; k < 14000 && foc.state != ESC_FOC_IDLE; ++k) {
            bool on = esc_foc_fast_step_vph(&foc, ia, ib, ic, pl.v_bus, vu, vv, vw, 0, false, DT_S, &du, &dv, &dw);
            bench_plant_step(&pl, du, dv, dw, on, &ia, &ib, &ic, &vu, &vv, &vw);
        }
        bool ok_rs_ls = foc.ident_done && foc.ident_ls_done;

        /* Now run dynamic psi_f ID */
        pl.theta_m = 0.35f; pl.omega_m = 0.0f; pl.i_alpha = pl.i_beta = 0.0f;
        ia = ib = ic = 0.0f;
        esc_foc_start_ident_flux(&foc);
        for (int k = 0; k < 32000 && foc.state != ESC_FOC_IDLE; ++k) {
            bool on = esc_foc_fast_step_vph(&foc, ia, ib, ic, pl.v_bus, vu, vv, vw, 0, false, DT_S, &du, &dv, &dw);
            bench_plant_step(&pl, du, dv, dw, on, &ia, &ib, &ic, &vu, &vv, &vw);
        }
        bool pass = ok_rs_ls && foc.ident_flux_done &&
                    fabsf(foc.par.rs_ohm - pl.rs_ohm) < 0.010f &&
                    fabsf(foc.par.obs_dt_frac - pl.dt_frac) < 0.005f &&
                    fabsf(foc.par.ls_h - pl.ls_d_h) / pl.ls_d_h < 0.20f &&
                    fabsf(foc.par.flux_wb - pl.flux_wb) / pl.flux_wb < 0.06f;

        if (!pass) fails++;
        fprintf(fp, "%s,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%d\n",
                cases[i].name, pl.rs_ohm*1e3f, foc.par.rs_ohm*1e3f,
                pl.dt_frac*1e3f, foc.par.obs_dt_frac*1e3f,
                pl.ls_d_h*1e6f, foc.par.ls_h*1e6f,
                pl.flux_wb*1e6f, foc.par.flux_wb*1e6f, pass ? 1 : 0);
        printf("[TC1] %-21s | Rs=%.1f/%.1f mOhm | DT=%.1f/%.1f pm | Ls=%.1f/%.1f uH | Flux=%.1f/%.1f uWb (ed=%.3f eq=%.3f rpm=%.1f) | %s\n",
               cases[i].name, foc.par.rs_ohm*1e3f, pl.rs_ohm*1e3f,
               foc.par.obs_dt_frac*1e3f, pl.dt_frac*1e3f,
               foc.par.ls_h*1e6f, pl.ls_d_h*1e6f,
               foc.par.flux_wb*1e6f, pl.flux_wb*1e6f,
               foc.ident_ls_vre, foc.ident_ls_vim, pl.omega_m*60.0f/ESC_FOC_TWO_PI, pass ? "PASS" : "FAIL");
    }
    fclose(fp);
    return fails;
}

/* ==================== TC2: Ramp + Bus-Pumping OVP Limiter A/B ==================== */
static void run_tc2(const char *out_dir)
{
    char path[512];
    snprintf(path, sizeof(path), "%s/tc2_bus_pumping_ab.csv", out_dir);
    FILE *fp = fopen(path, "w");
    fprintf(fp, "mode,t_s,target_rpm,true_rpm,vbus_v,iq_a\n");

    for (int prot = 0; prot < 2; ++prot) {
        bench_plant_t pl; bench_plant_init(&pl);
        pl.adapter_bus = true;
        pl.j_kgm2 = 9.0e-6f; /* Real hub/bell + prop-adapter inertia */
        esc_foc_t foc; esc_foc_init(&foc);
        esc_foc_params_t par = foc.par;
        if (prot == 0) {
            /* v3.2 baseline: NO ramp limiter, NO bus-pumping OVP */
            par.rpm_slew_rate      = 0.0f;
            par.vbus_regen_start_v = 17.0f;
            par.vbus_regen_max_v   = 17.9f;
        } else {
            /* v3.3 protected: 6000 RPM/s ramp + 12.8..13.6 V regen OVP limiter */
            par.rpm_slew_rate      = 6000.0f;
            par.vbus_regen_start_v = 12.8f;
            par.vbus_regen_max_v   = 13.6f;
        }
        esc_foc_apply_params(&foc, &par);
        esc_foc_start_rpm(&foc, 6000.0f, 0u, ESC_FOC_SENSOR_OBSERVER);

        float ia=0, ib=0, ic=0, vu=0, vv=0, vw=0, du=0.5f, dv=0.5f, dw=0.5f;
        float vmax_decel = 12.0f;
        for (int k = 0; k < 64000; ++k) { /* 4.0 s: spin up 2.0s -> slam decel to 1500 RPM at t=2.0s */
            float t_s = k * DT_S;
            float tgt = (k < 32000) ? 6000.0f : 1500.0f;
            if (k == 32000) {
                pl.v_bus_max = pl.v_bus;
                esc_foc_start_rpm(&foc, 1500.0f, 0u, ESC_FOC_SENSOR_OBSERVER);
            }
            bool on = esc_foc_fast_step_vph(&foc, ia, ib, ic, pl.v_bus, vu, vv, vw, 0, false, DT_S, &du, &dv, &dw);
            bench_plant_step(&pl, du, dv, dw, on, &ia, &ib, &ic, &vu, &vv, &vw);
            if ((k % SLOW_DECIM) == (SLOW_DECIM - 1)) esc_foc_slow_tick(&foc, 0.005f);
            if (k >= 32000 && pl.v_bus > vmax_decel) vmax_decel = pl.v_bus;
            if (k >= 28800 && (k % 160) == 0) { /* 100 Hz log around decel */
                fprintf(fp, "%s,%.4f,%.0f,%.1f,%.3f,%.3f\n",
                        prot ? "v33_protected" : "v32_unprotected",
                        t_s - 1.8f, tgt, pl.omega_m * 60.0f / ESC_FOC_TWO_PI, pl.v_bus, foc.i_q);
            }
        }
        printf("[TC2] %-16s | 6000->1500 RPM slam | Vbus_peak=%.3f V | final_rpm=%.1f | flt=%d\n",
               prot ? "v3.3 PROTECTED" : "v3.2 UNPROTECTED",
               vmax_decel, pl.omega_m * 60.0f / ESC_FOC_TWO_PI, foc.stall_fault);
    }
    fclose(fp);
}

/* ==================== TC3: Flying Start (CW/CCW/Standstill/Opposite/AB) ==================== */
static void run_tc3(const char *out_dir)
{
    char path[512];
    snprintf(path, sizeof(path), "%s/tc3_flying_start.csv", out_dir);
    FILE *fp = fopen(path, "w");
    fprintf(fp, "scenario,t_s,true_rpm,est_rpm,iq_a,state\n");

    struct { const char *name; float init_rpm; float cmd_rpm; uint8_t dir; bool fly_en; } sc[] = {
        {"fly_cw_3200",        3200.0f, 3500.0f, 0u, true},
        {"nofly_cw_3200_ab",   3200.0f, 3500.0f, 0u, false},
        {"fly_ccw_3000",      -3000.0f, 3200.0f, 1u, true},
        {"fly_low_1100",       1100.0f, 2500.0f, 0u, true},
        {"fly_standstill_0",      0.0f, 2500.0f, 0u, true},
        {"fly_opposite_dir",  -2000.0f, 2500.0f, 0u, true},
    };
    for (size_t i = 0; i < sizeof(sc) / sizeof(sc[0]); ++i) {
        bench_plant_t pl; bench_plant_init(&pl);
        pl.omega_m = sc[i].init_rpm * (ESC_FOC_TWO_PI / 60.0f);
        pl.theta_m = 1.2f;
        esc_foc_t foc; esc_foc_init(&foc);
        esc_foc_params_t par = foc.par;
        par.flying_start_en = sc[i].fly_en;
        esc_foc_apply_params(&foc, &par);
        esc_foc_start_rpm(&foc, sc[i].cmd_rpm, sc[i].dir, ESC_FOC_SENSOR_OBSERVER);

        float ia=0, ib=0, ic=0, vu=0, vv=0, vw=0, du=0.5f, dv=0.5f, dw=0.5f;
        float min_abs_rpm = fabsf(sc[i].init_rpm);
        float catch_ms = -1.0f;
        for (int k = 0; k < 28000; ++k) { /* 1.75 s */
            bool on = esc_foc_fast_step_vph(&foc, ia, ib, ic, pl.v_bus, vu, vv, vw, 0, false, DT_S, &du, &dv, &dw);
            bench_plant_step(&pl, du, dv, dw, on, &ia, &ib, &ic, &vu, &vv, &vw);
            if ((k % SLOW_DECIM) == (SLOW_DECIM - 1)) esc_foc_slow_tick(&foc, 0.005f);
            float r = pl.omega_m * 60.0f / ESC_FOC_TWO_PI;
            if (fabsf(r) < min_abs_rpm) min_abs_rpm = fabsf(r);
            if (catch_ms < 0.0f && foc.state == ESC_FOC_CLOSED_RPM) catch_ms = k * DT_S * 1000.0f;
            if ((i == 0 || i == 1 || i == 2) && (k % 80) == 0 && k < 16000) {
                fprintf(fp, "%s,%.4f,%.1f,%.1f,%.3f,%u\n", sc[i].name, k * DT_S, r, foc.rpm_est, foc.i_q, (unsigned)foc.state);
            }
        }
        printf("[TC3] %-18s | caught=%d | to_closed=%6.1f ms | min|rpm|=%6.1f | Ipk=%4.2f A | final=%+6.1f | flt=%d\n",
               sc[i].name, foc.flying_caught, catch_ms, min_abs_rpm, pl.i_peak_abs,
               pl.omega_m * 60.0f / ESC_FOC_TWO_PI, foc.stall_fault);
    }
    fclose(fp);
}

/* ==================== TC4: Field Weakening Sweep ==================== */
static void run_tc4(const char *out_dir)
{
    char path[512];
    snprintf(path, sizeof(path), "%s/tc4_field_weakening.csv", out_dir);
    FILE *fp = fopen(path, "w");
    fprintf(fp, "motor,fw_max_a,max_rpm,gain_pct,id_a,iq_a,vmag_v,exit_id_a\n");

    float ls_list[] = {25e-6f, 60e-6f};
    const char *mnames[] = {"A2212_25uH", "Motor_60uH"};
    float fws[] = {0.0f, 1.5f, 2.5f, 3.5f};

    for (int m = 0; m < 2; ++m) {
        float base_rpm = 0.0f;
        for (int f = 0; f < 4; ++f) {
            bench_plant_t pl; bench_plant_init(&pl);
            pl.ls_d_h = pl.ls_q_h = ls_list[m];
            pl.omega_m = 3000.0f * (ESC_FOC_TWO_PI / 60.0f);
            esc_foc_t foc; esc_foc_init(&foc);
            esc_foc_params_t par = foc.par;
            par.ls_h = ls_list[m];
            par.fw_max_id_a = fws[f];
            par.rpm_slew_rate = 14000.0f;
            esc_foc_apply_params(&foc, &par);
            esc_foc_start_rpm(&foc, 12500.0f, 0u, ESC_FOC_SENSOR_OBSERVER);

            float ia=0, ib=0, ic=0, vu=0, vv=0, vw=0, du=0.5f, dv=0.5f, dw=0.5f;
            for (int k = 0; k < 32000; ++k) {
                bool on = esc_foc_fast_step_vph(&foc, ia, ib, ic, pl.v_bus, vu, vv, vw, 0, false, DT_S, &du, &dv, &dw);
                bench_plant_step(&pl, du, dv, dw, on, &ia, &ib, &ic, &vu, &vv, &vw);
                if ((k % SLOW_DECIM) == (SLOW_DECIM - 1)) esc_foc_slow_tick(&foc, 0.005f);
            }
            float rmax = pl.omega_m * 60.0f / ESC_FOC_TWO_PI;
            float id_hi = foc.i_d, iq_hi = foc.i_q, vm_hi = hypotf(foc.v_d, foc.v_q);
            if (f == 0) base_rpm = rmax;
            float gain = 100.0f * (rmax - base_rpm) / base_rpm;

            /* Step back down to 4000 RPM to verify clean exit */
            esc_foc_start_rpm(&foc, 4000.0f, 0u, ESC_FOC_SENSOR_OBSERVER);
            for (int k = 0; k < 24000; ++k) {
                bool on = esc_foc_fast_step_vph(&foc, ia, ib, ic, pl.v_bus, vu, vv, vw, 0, false, DT_S, &du, &dv, &dw);
                bench_plant_step(&pl, du, dv, dw, on, &ia, &ib, &ic, &vu, &vv, &vw);
                if ((k % SLOW_DECIM) == (SLOW_DECIM - 1)) esc_foc_slow_tick(&foc, 0.005f);
            }
            fprintf(fp, "%s,%.1f,%.1f,%.2f,%.3f,%.3f,%.3f,%.4f\n",
                    mnames[m], fws[f], rmax, gain, id_hi, iq_hi, vm_hi, foc.id_fw_a);
            printf("[TC4] %-10s FW=%.1fA | max=%7.1f RPM (%+5.1f%%) | Id=%+5.2fA Iq=%+5.2fA |V|=%.2fV | exit_id=%.3fA\n",
                   mnames[m], fws[f], rmax, gain, id_hi, iq_hi, vm_hi, foc.id_fw_a);
        }
    }
    fclose(fp);
}

/* ==================== TC5: Ortega vs SMO Head-to-Head on Exact 6-Step & Low-RPM Profiles ==================== */
static void run_tc5(const char *out_dir)
{
    char path[512];
    snprintf(path, sizeof(path), "%s/tc5_ortega_vs_smo_pi.csv", out_dir);
    FILE *fp = fopen(path, "w");
    fprintf(fp, "observer,t_s,target_rpm,true_rpm,est_rpm,phase_err_deg,id_a,iq_a\n");

    const float steps_rpm[] = {2200.0f, 3200.0f, 4200.0f, 2600.0f, 3600.0f, 2000.0f};
    const esc_foc_sensor_t sensors[] = {ESC_FOC_SENSOR_OBSERVER, ESC_FOC_SENSOR_SMO};
    const char *names[] = {"Ortega", "SMO"};

    for (int s = 0; s < 2; ++s) {
        bench_plant_t pl; bench_plant_init(&pl);
        pl.pwm_1tick_lag = true; /* Match real STM32 TIM1 preload latency */
        esc_foc_t foc; esc_foc_init(&foc);
        esc_foc_start_rpm(&foc, steps_rpm[0], 0u, sensors[s]);

        float ia=0, ib=0, ic=0, vu=0, vv=0, vw=0, du=0.5f, dv=0.5f, dw=0.5f;
        double err_sum = 0, ph_sum = 0;
        int ss_cnt = 0;
        for (int st = 0; st < 6; ++st) {
            if (st > 0) esc_foc_start_rpm(&foc, steps_rpm[st], 0u, sensors[s]);
            int nticks = (st == 0) ? 48000 : 32000; /* 3.0s init, 2.0s per step */
            for (int k = 0; k < nticks; ++k) {
                bool on = esc_foc_fast_step_vph(&foc, ia, ib, ic, pl.v_bus, vu, vv, vw, 0, false, DT_S, &du, &dv, &dw);
                bench_plant_step(&pl, du, dv, dw, on, &ia, &ib, &ic, &vu, &vv, &vw);
                if ((k % SLOW_DECIM) == (SLOW_DECIM - 1)) esc_foc_slow_tick(&foc, 0.005f);

                float true_rpm = pl.omega_m * 60.0f / ESC_FOC_TWO_PI;
                float th_true  = esc_foc_wrap_2pi((float)pl.pp * pl.theta_m);
                float ph_err   = fabsf(esc_foc_wrap_pi(foc.theta_e_rad - th_true)) * (180.0f / ESC_FOC_PI);
                if (k >= nticks / 2) {
                    err_sum += fabsf(true_rpm - steps_rpm[st]);
                    ph_sum  += ph_err;
                    ss_cnt++;
                }
                if ((k % 320) == 0) { /* 50 Hz log */
                    float t_tot = (st == 0 ? k : (48000 + (st - 1) * 32000 + k)) * DT_S;
                    fprintf(fp, "%s,%.4f,%.0f,%.1f,%.1f,%.2f,%.3f,%.3f\n",
                            names[s], t_tot, steps_rpm[st], true_rpm, foc.rpm_est, ph_err, foc.i_d, foc.i_q);
                }
            }
        }
        /* Low-RPM floor check: step down 1500 -> 1000 -> 800 -> 700 -> 600 -> 500 */
        float min_locked_rpm = 2000.0f;
        const float lows[] = {1500, 1000, 800, 700, 600, 500};
        for (int li = 0; li < 6 && !foc.stall_fault; ++li) {
            esc_foc_start_rpm(&foc, lows[li], 0u, sensors[s]);
            for (int k = 0; k < 16000 && !foc.stall_fault; ++k) {
                bool on = esc_foc_fast_step_vph(&foc, ia, ib, ic, pl.v_bus, vu, vv, vw, 0, false, DT_S, &du, &dv, &dw);
                bench_plant_step(&pl, du, dv, dw, on, &ia, &ib, &ic, &vu, &vv, &vw);
                if ((k % SLOW_DECIM) == (SLOW_DECIM - 1)) esc_foc_slow_tick(&foc, 0.005f);
            }
            if (!foc.stall_fault) min_locked_rpm = pl.omega_m * 60.0f / ESC_FOC_TWO_PI;
        }
        printf("[TC5] %-7s | 6-step profile MAE=%.2f RPM | avg_phase_err=%.2f deg | min_locked_rpm=%.1f\n",
               names[s], err_sum / ss_cnt, ph_sum / ss_cnt, min_locked_rpm);
    }
    fclose(fp);
}

/* ==================== TC5D: Real Recorded 2026-12-07 COM23 Operating-Point Replay ==================== */
static int run_tc5_real_replay(const char *out_dir)
{
    char path[512];
    snprintf(path, sizeof(path), "%s/tc5d_real_data_replay.csv", out_dir);
    FILE *fp = fopen(path, "w");
    fprintf(fp, "source,meas_rpm,meas_vmag_mv,meas_iq_ma,ortega_rpm,ortega_err_rpm,ortega_ph_deg,ortega_lock,"
                "smo_rpm,smo_err_rpm,smo_ph_deg,smo_lock\n");

    /* Exact steady-state plateaus recorded live on COM23 (2026-12-07 Exp 07, 06, 03) */
    struct { const char *src; float rpm; float vmag_v; float iq_a; float vbus_v; } pts[] = {
        {"Exp07_low750",  738.8f, 0.562f, 0.145f, 12.012f},
        {"Exp07_low1000", 998.1f, 0.728f, 0.165f, 12.010f},
        {"Exp06_cw1500", 1563.6f, 1.116f, 0.185f, 12.009f},
        {"Exp06_cw2000", 1998.2f, 1.369f, 0.236f, 12.007f},
        {"Exp06_cw3000", 2996.8f, 2.003f, 0.360f, 11.996f},
        {"Exp06_cw4000", 3999.4f, 2.637f, 0.461f, 11.990f},
        {"Exp06_cw5000", 4999.6f, 3.275f, 0.509f, 11.981f},
        {"Exp03_hi6500", 6498.8f, 4.273f, 0.763f, 11.967f},
        {"Exp03_hi7500", 7499.5f, 4.955f, 0.913f, 11.963f},
        {"Exp03_hi8500", 8501.4f, 5.602f, 0.923f, 11.954f},
    };
    const float rs = 0.105f, ls = 25.0e-6f, flux = 0.0008951f;
    int fails = 0;

    for (size_t i = 0; i < sizeof(pts) / sizeof(pts[0]); ++i) {
        esc_foc_obs_t obs;
        esc_foc_smo_t smo;
        esc_foc_obs_init(&obs, rs, ls, flux, 1200.0f, 350.0f, 7u);
        esc_foc_smo_init(&smo, rs, ls, flux, 350.0f, 7u);

        float omega_e = pts[i].rpm * 7.0f * (ESC_FOC_TWO_PI / 60.0f);
        float theta   = 0.4f;
        uint32_t rng  = 0x20261207u + (uint32_t)i * 7919u;
        double o_rpm = 0, o_ph = 0, s_rpm = 0, s_ph = 0;
        int cnt = 0;

        for (int k = 0; k < 6400; ++k) { /* 0.40 s per recorded operating point at 16 kHz */
            theta = esc_foc_wrap_2pi(theta + omega_e * DT_S);
            float s = sinf(theta), c = cosf(theta);
            /* Synthesize exact motor terminal (v_ab over [t_{k-1},t_k], i_ab at t_k) + real 30 mA INA240 noise */
            float id = 0.0f, iq = pts[i].iq_a;
            float ia = id * c - iq * s;
            float ib = id * s + iq * c;
            float th_mid = esc_foc_wrap_2pi(theta - 0.5f * omega_e * DT_S);
            float sm = sinf(th_mid), cm = cosf(th_mid);
            float vd = rs * id - omega_e * ls * iq;
            float vq = rs * iq + omega_e * (ls * id + flux);
            float va = vd * cm - vq * sm;
            float vb = vd * sm + vq * cm;
            float ia_n = ia + 0.030f * rand_gauss(&rng);
            float ib_n = ib + 0.030f * rand_gauss(&rng);

            esc_foc_obs_update(&obs, va, vb, ia_n, ib_n, DT_S);
            esc_foc_smo_update(&smo, va, vb, ia_n, ib_n, DT_S);

            if (k >= 4000) {
                o_rpm += (obs.pll.omega_e_rads * 60.0f) / (ESC_FOC_TWO_PI * 7.0f);
                o_ph  += fabsf(esc_foc_wrap_pi(obs.pll.theta_rad - theta)) * (180.0f / ESC_FOC_PI);
                s_rpm += (smo.pll.omega_e_rads * 60.0f) / (ESC_FOC_TWO_PI * 7.0f);
                s_ph  += fabsf(esc_foc_wrap_pi(smo.pll.theta_rad - theta)) * (180.0f / ESC_FOC_PI);
                cnt++;
            }
        }
        float orpm = (float)(o_rpm / cnt), oph = (float)(o_ph / cnt);
        float srpm = (float)(s_rpm / cnt), sph = (float)(s_ph / cnt);
        if (!obs.locked || !smo.locked || fabsf(orpm - pts[i].rpm) > 25.0f || fabsf(srpm - pts[i].rpm) > 25.0f) {
            fails++;
        }
        fprintf(fp, "%s,%.1f,%.1f,%.1f,%.1f,%.2f,%.2f,%d,%.1f,%.2f,%.2f,%d\n",
                pts[i].src, pts[i].rpm, pts[i].vmag_v * 1e3f, pts[i].iq_a * 1e3f,
                orpm, orpm - pts[i].rpm, oph, obs.locked ? 1 : 0,
                srpm, srpm - pts[i].rpm, sph, smo.locked ? 1 : 0);
        printf("[TC5D] %-13s (%6.1f RPM) | Ortega: err=%+5.2f RPM ph=%4.2f deg lock=%d | SMO: err=%+5.2f RPM ph=%4.2f deg lock=%d\n",
               pts[i].src, pts[i].rpm, orpm - pts[i].rpm, oph, obs.locked, srpm - pts[i].rpm, sph, smo.locked);
    }
    fclose(fp);
    return fails;
}

/* ==================== TC6: 1.5*omega_e*Ts Digital Delay Comp A/B ==================== */
static void run_tc6(const char *out_dir)
{
    char path[512];
    snprintf(path, sizeof(path), "%s/tc6_delay_comp_ab.csv", out_dir);
    FILE *fp = fopen(path, "w");
    fprintf(fp, "delay_comp,rpm,id_ss_ma,iq_ss_ma,phase_err_deg,id_step_peak_ma,p_elec_w\n");

    const float rpms[] = {2000.0f, 4000.0f, 6000.0f, 8500.0f};
    for (int dc = 0; dc < 2; ++dc) {
        for (int i = 0; i < 4; ++i) {
            bench_plant_t pl; bench_plant_init(&pl);
            pl.pwm_1tick_lag = true; /* Realistic 1-tick TIM1 preload latency */
            pl.omega_m = rpms[i] * (ESC_FOC_TWO_PI / 60.0f);
            esc_foc_t foc; esc_foc_init(&foc);
            esc_foc_params_t par = foc.par;
            par.delay_comp_en = (dc != 0);
            esc_foc_apply_params(&foc, &par);
            esc_foc_start_rpm(&foc, rpms[i], 0u, ESC_FOC_SENSOR_OBSERVER);

            float ia=0, ib=0, ic=0, vu=0, vv=0, vw=0, du=0.5f, dv=0.5f, dw=0.5f;
            double id_s=0, iq_s=0, ph_s=0, pe_s=0; int cnt=0;
            for (int k = 0; k < 20000; ++k) {
                bool on = esc_foc_fast_step_vph(&foc, ia, ib, ic, pl.v_bus, vu, vv, vw, 0, false, DT_S, &du, &dv, &dw);
                bench_plant_step(&pl, du, dv, dw, on, &ia, &ib, &ic, &vu, &vv, &vw);
                if ((k % SLOW_DECIM) == (SLOW_DECIM - 1)) esc_foc_slow_tick(&foc, 0.005f);
                if (k >= 12000) {
                    float th_t = esc_foc_wrap_2pi((float)pl.pp * pl.theta_m);
                    id_s += foc.i_d * 1000.0f;
                    iq_s += foc.i_q * 1000.0f;
                    ph_s += fabsf(esc_foc_wrap_pi(foc.theta_e_rad - th_t)) * (180.0f / ESC_FOC_PI);
                    pe_s += 1.5f * (foc.v_d * foc.i_d + foc.v_q * foc.i_q);
                    cnt++;
                }
            }
            /* Also measure d-axis cross-coupling spike during an Iq torque step (0.8 A -> 3.0 A) */
            esc_foc_start_iq(&foc, 3.0f, ESC_FOC_SENSOR_OBSERVER);
            float id_pk = 0.0f;
            for (int k = 0; k < 400; ++k) { /* 25 ms transient */
                bool on = esc_foc_fast_step_vph(&foc, ia, ib, ic, pl.v_bus, vu, vv, vw, 0, false, DT_S, &du, &dv, &dw);
                bench_plant_step(&pl, du, dv, dw, on, &ia, &ib, &ic, &vu, &vv, &vw);
                if (fabsf(foc.i_d) * 1000.0f > id_pk) id_pk = fabsf(foc.i_d) * 1000.0f;
            }
            fprintf(fp, "%d,%.0f,%.1f,%.1f,%.2f,%.1f,%.3f\n",
                    dc, rpms[i], id_s/cnt, iq_s/cnt, ph_s/cnt, id_pk, pe_s/cnt);
            printf("[TC6] delay_comp=%d @ %4.0f RPM | Id_ss=%+6.1f mA | Iq=%+6.1f mA | ph_err=%.2f deg | Id_step_pk=%.0f mA\n",
                   dc, rpms[i], id_s/cnt, iq_s/cnt, ph_s/cnt, id_pk);
        }
    }
    fclose(fp);
}

/* ==================== TC7: HFI Saliency Feasibility Probe (SPMSM vs IPM) ==================== */
static void run_tc7(const char *out_dir)
{
    char path[512];
    snprintf(path, sizeof(path), "%s/tc7_hfi_saliency_probe.csv", out_dir);
    FILE *fp = fopen(path, "w");
    fprintf(fp, "motor_type,true_ld_uh,true_lq_uh,meas_ld_uh,meas_lq_uh,saliency_ratio,hfi_viable\n");

    struct { const char *name; float ld, lq; } m[] = {
        {"A2212_SPMSM_2pct", 25.0e-6f, 25.5e-6f},
        {"IPM_Motor_52pct",  25.0e-6f, 38.0e-6f},
    };
    for (int i = 0; i < 2; ++i) {
        float meas[2] = {0, 0};
        for (int axis = 0; axis < 2; ++axis) { /* 0=d-axis (theta_m=0), 1=q-axis (theta_m=pi/(2*7)) */
            bench_plant_t pl; bench_plant_init(&pl);
            pl.ls_d_h = m[i].ld; pl.ls_q_h = m[i].lq;
            pl.jammed = true; /* Locked rotor at d-axis vs q-axis to probe saliency */
            pl.theta_m = (axis == 0) ? 0.0f : (ESC_FOC_HALF_PI / 7.0f);
            esc_foc_t foc; esc_foc_init(&foc);
            esc_foc_start_ident_rs(&foc);
            float ia=0, ib=0, ic=0, vu=0, vv=0, vw=0, du=0.5f, dv=0.5f, dw=0.5f;
            for (int k = 0; k < 14000 && foc.state != ESC_FOC_IDLE; ++k) {
                bool on = esc_foc_fast_step_vph(&foc, ia, ib, ic, pl.v_bus, vu, vv, vw, 0, false, DT_S, &du, &dv, &dw);
                bench_plant_step(&pl, du, dv, dw, on, &ia, &ib, &ic, &vu, &vv, &vw);
            }
            meas[axis] = foc.par.ls_h * 1e6f;
        }
        float ratio = (meas[0] > 1.0f) ? (meas[1] / meas[0]) : 1.0f;
        int viable = (ratio >= 1.15f) ? 1 : 0;
        fprintf(fp, "%s,%.1f,%.1f,%.2f,%.2f,%.3f,%d\n", m[i].name, m[i].ld*1e6f, m[i].lq*1e6f, meas[0], meas[1], ratio, viable);
        printf("[TC7] %-18s | Ld=%.2f uH Lq=%.2f uH | ratio=%.3f | HFI_viable=%s\n",
               m[i].name, meas[0], meas[1], ratio, viable ? "YES" : "NO (use I-f/FlyingStart)");
    }
    fclose(fp);
}

int main(int argc, char **argv)
{
    const char *out_dir = (argc > 1) ? argv[1] : ".";
    int tc1_fails = run_tc1(out_dir);
    run_tc2(out_dir);
    run_tc3(out_dir);
    run_tc4(out_dir);
    run_tc5(out_dir);
    int tc5d_fails = run_tc5_real_replay(out_dir);
    run_tc6(out_dir);
    run_tc7(out_dir);
    printf("ALL 7 HUONG-2 REAL-DATA-CALIBRATED BENCHMARKS COMPLETED (TC1 fails=%d, TC5D fails=%d)!\n",
           tc1_fails, tc5d_fails);
    return (tc1_fails == 0 && tc5d_fails == 0) ? 0 : 1;
}
