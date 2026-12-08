/*
 * sil_position_bench.c — Reproducible C99 SIL verification harness for FOC v3.6.0-foc-f401
 * Uses the exact production C99 core (esc_foc_ctrl.c, esc_foc_math.c, esc_foc_observer.c, esc_foc_smo.c)
 * against a 16 kHz continuous-time 3-phase PMSM plant calibrated from real 2026-12-07 A2212 COM23 data
 * + 2026-12-08 MT6701 14-bit 1 kHz I2C parameters (60 us transfer lag).
 */
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "esc_foc_ctrl.h"
#include "esc_foc_math.h"
#include "esc_foc_observer.h"

#define SIL_DT_S       62.5e-6f /* 16.000 kHz Center-Aligned SVPWM */
#define SIL_SLOW_DECIM 80       /* 5.0 ms (200 Hz outer Speed PI) */
#define SIL_ENC_DECIM  8        /* 0.5 ms (2 kHz I2C1 MT6701 polling in v3.6.1) */

typedef struct {
    float   rs_ohm;
    float   ls_h;
    float   flux_wb;
    float   j_kgm2;
    float   b_visc;
    float   t_coulomb;
    float   t_ext;
    float   t_cog_nm;
    float   t_cog_ref_rad;
    float   dt_frac;
    float   v_bus;
    float   v_adapter;
    float   c_bus_f;
    float   v_bus_max;
    bool    adapter_bus;
    uint8_t pp;

    float i_alpha;
    float i_beta;
    float omega_m;
    float theta_m;
    float v_ph_u, v_ph_v, v_ph_w;
} sil_plant_t;

static void plant_init_a2212_bench(sil_plant_t *p)
{
    p->rs_ohm      = 0.105f;     /* Bench 2026-12-07 warm nominal */
    p->ls_h        = 25.0e-6f;   /* A2212 1000KV phase inductance */
    p->flux_wb     = 0.000895f;  /* Bench 2026-12-07 linear BEMF fit */
    p->j_kgm2      = 4.5e-6f;    /* A2212 rotor inertia */
    p->b_visc      = 1.2e-5f;    /* Viscous drag */
    p->t_coulomb   = 0.0006f;    /* Bearing Coulomb stiction (~63 mA equiv) */
    p->t_ext       = 0.0f;       /* External disturbance torque (N*m) */
    p->t_cog_nm    = 0.0f;       /* Optional 12N14P 84-cycle/rev magnetic cogging torque (N*m) */
    p->t_cog_ref_rad = 0.0f;
    p->dt_frac     = 0.0215f;    /* Bench 2026-12-07 1200 ns @ 16 kHz IDENT intercept */
    p->v_bus       = 12.01f;
    p->v_adapter   = 12.01f;
    p->c_bus_f     = 3000.0e-6f; /* 3 x 1000 uF (C24..C26) */
    p->v_bus_max   = 12.01f;
    p->adapter_bus = true;
    p->pp          = 7u;
    p->i_alpha     = 0.0f;
    p->i_beta      = 0.0f;
    p->omega_m     = 0.0f;
    p->theta_m     = 0.0f;
    p->v_ph_u      = 6.0f;
    p->v_ph_v      = 6.0f;
    p->v_ph_w      = 6.0f;
}

static void plant_step(sil_plant_t *p, float du, float dv, float dw, bool inv_on, float dt_s,
                       float *out_ia, float *out_ib, float *out_ic)
{
    float the = esc_foc_wrap_2pi((float)p->pp * p->theta_m);
    float s = 0.0f, c = 1.0f;
    esc_foc_sincos(the, &s, &c);
    float we = (float)p->pp * p->omega_m;

    float ea = -p->flux_wb * we * s;
    float eb =  p->flux_wb * we * c;

    if (inv_on) {
        float vu_nom = du * p->v_bus;
        float vv_nom = dv * p->v_bus;
        float vw_nom = dw * p->v_bus;
        float vdt    = p->dt_frac * p->v_bus;
        p->v_ph_u    = vu_nom;
        p->v_ph_v    = vv_nom;
        p->v_ph_w    = vw_nom;

        /* 8 sub-steps (h = 7.81 us) with live per-substep dead-time voltage ->
         * explicit Euler stiffness (R_dt * h / Ls = 0.26 << 2.0) is 100% numerically stable! */
        const int   sub = 8;
        const float h   = dt_s / (float)sub;
        float       idc_sum = 0.0f;
        for (int m = 0; m < sub; ++m) {
            float ia_s = p->i_alpha;
            float ib_s = -0.5f * p->i_alpha + ESC_FOC_SQRT3_OVER_2 * p->i_beta;
            float ic_s = -0.5f * p->i_alpha - ESC_FOC_SQRT3_OVER_2 * p->i_beta;
            float vu_s = vu_nom;
            float vv_s = vv_nom;
            float vw_s = vw_nom;
            if (vdt > 0.0f) {
                vu_s -= esc_foc_deadtime_comp_fast(ia_s, vdt, 1.0f / 0.35f);
                vv_s -= esc_foc_deadtime_comp_fast(ib_s, vdt, 1.0f / 0.35f);
                vw_s -= esc_foc_deadtime_comp_fast(ic_s, vdt, 1.0f / 0.35f);
            }
            float va_s = 0.0f, vb_s = 0.0f;
            esc_foc_clarke(vu_s, vv_s, vw_s, &va_s, &vb_s);
            float dia = (va_s - p->rs_ohm * p->i_alpha - ea) / p->ls_h;
            float dib = (vb_s - p->rs_ohm * p->i_beta  - eb) / p->ls_h;
            p->i_alpha += dia * h;
            p->i_beta  += dib * h;
            idc_sum    += du * ia_s + dv * ib_s + dw * ic_s;
        }
        if (p->adapter_bus) {
            float idc = idc_sum / (float)sub;
            if (idc < 0.0f) {
                p->v_bus -= (idc / p->c_bus_f) * dt_s;
            } else if (p->v_bus > p->v_adapter) {
                p->v_bus -= (idc / p->c_bus_f) * dt_s;
                if (p->v_bus < p->v_adapter) {
                    p->v_bus = p->v_adapter;
                }
            }
            if (p->v_bus > p->v_bus_max) {
                p->v_bus_max = p->v_bus;
            }
        }
    } else {
        p->v_ph_u = 0.5f * p->v_bus + ea;
        p->v_ph_v = 0.5f * p->v_bus + (-0.5f * ea + ESC_FOC_SQRT3_OVER_2 * eb);
        p->v_ph_w = 0.5f * p->v_bus + (-0.5f * ea - ESC_FOC_SQRT3_OVER_2 * eb);
        p->i_alpha *= 0.85f;
        p->i_beta  *= 0.85f;
    }

    float id = 0.0f, iq = 0.0f;
    esc_foc_park(p->i_alpha, p->i_beta, s, c, &id, &iq);
    float t_cog = (p->t_cog_nm != 0.0f) ? (p->t_cog_nm * sinf(84.0f * (p->theta_m - p->t_cog_ref_rad))) : 0.0f;
    float net_t = (1.5f * (float)p->pp * p->flux_wb * iq) + p->t_ext + t_cog;
    if (fabsf(p->omega_m) <= 0.01f && fabsf(net_t) <= p->t_coulomb) {
        p->omega_m = 0.0f;
    } else {
        float c_drag = p->b_visc * p->omega_m;
        if (fabsf(p->omega_m) > 0.5f) {
            c_drag += (p->omega_m > 0.0f) ? p->t_coulomb : -p->t_coulomb;
        } else {
            c_drag += p->t_coulomb * (p->omega_m * 2.0f);
        }
        p->omega_m += ((net_t - c_drag) / p->j_kgm2) * dt_s;
    }
    p->theta_m = esc_foc_wrap_2pi(p->theta_m + p->omega_m * dt_s);

    *out_ia = p->i_alpha;
    *out_ib = -0.5f * p->i_alpha + ESC_FOC_SQRT3_OVER_2 * p->i_beta;
    *out_ic = -0.5f * p->i_alpha - ESC_FOC_SQRT3_OVER_2 * p->i_beta;
}

static float mt6701_quantize(float theta_m, float enc_zero, int8_t enc_dir)
{
    float    m_raw = esc_foc_wrap_2pi(enc_zero + (float)enc_dir * theta_m);
    uint16_t raw14 = (uint16_t)(((uint32_t)(m_raw * (16384.0f / ESC_FOC_TWO_PI))) & 16383u);
    return (float)raw14 * (ESC_FOC_TWO_PI / 16384.0f);
}

/* TC1: 1 kHz MT6701 I2C Extrapolator A/B (v3.5 naive electrical ZOH PLL vs v3.6 mech PLL + 16 kHz extrap) */
static void run_tc1_extrapolator_ab(const char *raw_dir,
                                    float *out_v35_max_4k, float *out_v36_max_4k,
                                    float *out_v35_rms_4k, float *out_v36_rms_4k)
{
    char path_sweep[512], path_wave[512];
    snprintf(path_sweep, sizeof(path_sweep), "%s/tc1_extrapolator_sweep.csv", raw_dir);
    snprintf(path_wave, sizeof(path_wave), "%s/tc1_extrapolator_wave_4000rpm.csv", raw_dir);

    FILE *fs = fopen(path_sweep, "w");
    FILE *fw = fopen(path_wave, "w");
    fprintf(fs, "rpm,v35_rms_deg,v35_max_deg,v36_rms_deg,v36_max_deg,v36_rpm_err\n");
    fprintf(fw, "t_ms,true_the_deg,v35_the_deg,v36_the_deg,v35_err_deg,v36_err_deg,enc_fresh\n");

    const float rpms[] = {1000.0f, 2000.0f, 3000.0f, 4000.0f, 5000.0f, 6000.0f};
    const float enc_zero = 1.234f;
    const int8_t enc_dir = -1;
    const float enc_lag  = 60.0e-6f;

    for (size_t ri = 0; ri < sizeof(rpms) / sizeof(rpms[0]); ++ri) {
        float rpm_ref = rpms[ri];
        float wm      = rpm_ref * (ESC_FOC_TWO_PI / 60.0f);

        /* v3.5 legacy: electrical-domain PLL called at 16 kHz on 1 kHz held raw angle */
        esc_foc_pll_t v35_pll;
        esc_foc_pll_init(&v35_pll, 600.0f, 15000.0f);

        /* v3.6 production: esc_foc_fast_step_enc with mechanical PLL + 16 kHz extrapolator */
        esc_foc_t foc;
        esc_foc_init(&foc);
        esc_foc_params_t par = foc.par;
        par.enc_zero_rad     = enc_zero;
        par.enc_dir          = enc_dir;
        par.enc_calibrated   = true;
        esc_foc_apply_params(&foc, &par);
        (void)esc_foc_start_iq(&foc, 0.5f, ESC_FOC_SENSOR_MT6701);

        float theta_m   = 0.0f;
        float held_mech = mt6701_quantize(0.0f, enc_zero, enc_dir);
        double sq_v35 = 0.0, sq_v36 = 0.0;
        float  max_v35 = 0.0f, max_v36 = 0.0f;
        int    cnt = 0;

        for (int k = 0; k < 6400; ++k) { /* 400 ms */
            bool fresh = ((k % SIL_ENC_DECIM) == 0);
            if (fresh) {
                /* Simulate 60 us I2C sample-to-ISR transport lag */
                float th_lagged = esc_foc_wrap_2pi(theta_m - wm * enc_lag);
                held_mech       = mt6701_quantize(th_lagged, enc_zero, enc_dir);
            }
            float true_the = esc_foc_wrap_2pi(7.0f * theta_m);

            /* Legacy v3.5 computation */
            float m_rel35  = esc_foc_wrap_2pi((float)enc_dir * esc_foc_wrap_pi(held_mech - enc_zero));
            float th_e35_m = esc_foc_wrap_2pi(7.0f * m_rel35);
            esc_foc_pll_update(&v35_pll, th_e35_m, SIL_DT_S);
            float e35_deg = esc_foc_wrap_pi(v35_pll.theta_rad - true_the) * (180.0f / ESC_FOC_PI);

            /* Production v3.6 computation */
            float du, dv, dw;
            (void)esc_foc_fast_step_enc(&foc, 0.0f, 0.0f, 0.0f, 12.01f, 6.0f, 6.0f, 6.0f,
                                        held_mech, true, fresh, enc_lag, SIL_DT_S, &du, &dv, &dw);
            float e36_deg = esc_foc_wrap_pi(foc.theta_e_rad - true_the) * (180.0f / ESC_FOC_PI);

            if (k >= 3200) { /* Measure steady-state 200..400 ms */
                sq_v35 += (double)e35_deg * (double)e35_deg;
                sq_v36 += (double)e36_deg * (double)e36_deg;
                if (fabsf(e35_deg) > max_v35) max_v35 = fabsf(e35_deg);
                if (fabsf(e36_deg) > max_v36) max_v36 = fabsf(e36_deg);
                cnt++;
                if (fabsf(rpm_ref - 4000.0f) < 1.0f && k < 3200 + 80) { /* 5 ms zoom */
                    fprintf(fw, "%.4f,%.3f,%.3f,%.3f,%.3f,%.3f,%d\n",
                            (k - 3200) * SIL_DT_S * 1000.0f,
                            true_the * (180.0f / ESC_FOC_PI),
                            v35_pll.theta_rad * (180.0f / ESC_FOC_PI),
                            foc.theta_e_rad * (180.0f / ESC_FOC_PI),
                            e35_deg, e36_deg, fresh ? 1 : 0);
                }
            }
            theta_m = esc_foc_wrap_2pi(theta_m + wm * SIL_DT_S);
        }

        float rms35 = (float)sqrt(sq_v35 / (double)cnt);
        float rms36 = (float)sqrt(sq_v36 / (double)cnt);
        float rpm_err = fabsf(foc.rpm_est - rpm_ref);
        fprintf(fs, "%.0f,%.3f,%.3f,%.3f,%.3f,%.2f\n",
                rpm_ref, rms35, max_v35, rms36, max_v36, rpm_err);

        if (fabsf(rpm_ref - 4000.0f) < 1.0f) {
            *out_v35_max_4k = max_v35;
            *out_v36_max_4k = max_v36;
            *out_v35_rms_4k = rms35;
            *out_v36_rms_4k = rms36;
        }
    }

    fclose(fs);
    fclose(fw);
}

typedef struct {
    float err_final_deg;
    float overshoot_deg;
    float settle_s;
    float vbus_max;
} step_metrics_t;

static step_metrics_t run_single_step(FILE *fp, const char *label, float target_deg, int ticks)
{
    sil_plant_t plant;
    plant_init_a2212_bench(&plant);
    const float  enc_zero = 1.10f;
    const int8_t enc_dir  = 1;

    esc_foc_t foc;
    esc_foc_init(&foc);
    esc_foc_params_t par = foc.par;
    par.enc_zero_rad     = enc_zero;
    par.enc_dir          = enc_dir;
    par.enc_calibrated   = true;
    esc_foc_apply_params(&foc, &par);
    (void)esc_foc_start_pos(&foc, target_deg * (ESC_FOC_PI / 180.0f));

    float  ia = 0, ib = 0, ic = 0, du = 0.5f, dv = 0.5f, dw = 0.5f;
    float  held_mech = mt6701_quantize(0.0f, enc_zero, enc_dir);
    float  prev_th   = 0.0f;
    double true_pos  = 0.0;
    float  max_over  = 0.0f;
    float  settle_s  = (float)ticks * SIL_DT_S;
    bool   in_band   = false;
    float  enter_s   = 0.0f;
    float  sign_t    = (target_deg >= 0.0f) ? 1.0f : -1.0f;

    for (int k = 0; k < ticks; ++k) {
        bool fresh = ((k % SIL_ENC_DECIM) == 0);
        if (fresh) {
            held_mech = mt6701_quantize(plant.theta_m, enc_zero, enc_dir);
        }
        bool on = esc_foc_fast_step_enc(&foc, ia, ib, ic, plant.v_bus,
                                        plant.v_ph_u, plant.v_ph_v, plant.v_ph_w,
                                        held_mech, true, fresh, 60.0e-6f, SIL_DT_S,
                                        &du, &dv, &dw);
        plant_step(&plant, du, dv, dw, on, SIL_DT_S, &ia, &ib, &ic);
        true_pos += (double)esc_foc_wrap_pi(plant.theta_m - prev_th);
        prev_th = plant.theta_m;
        if ((k % SIL_SLOW_DECIM) == (SIL_SLOW_DECIM - 1)) {
            esc_foc_slow_tick(&foc, 0.005f);
        }

        float deg_now = (float)(true_pos * (180.0 / (double)ESC_FOC_PI));
        float ov      = sign_t * (deg_now - target_deg);
        if (ov > max_over) max_over = ov;

        float t_s = (float)k * SIL_DT_S;
        if (fabsf(deg_now - target_deg) <= 0.5f) {
            if (!in_band) {
                in_band = true;
                enter_s = t_s;
            }
        } else {
            in_band = false;
        }
        if ((k % 32) == 0) { /* 500 Hz CSV */
            fprintf(fp, "%s,%.4f,%.3f,%.3f,%.3f,%.2f,%.3f,%.3f\n",
                    label, t_s, target_deg, deg_now, foc.pos_mech_rad * (180.0f / ESC_FOC_PI),
                    foc.rpm_est, foc.i_q, plant.v_bus);
        }
    }
    if (in_band) settle_s = enter_s;
    step_metrics_t m;
    m.err_final_deg = fabsf((float)(true_pos * (180.0 / (double)ESC_FOC_PI)) - target_deg);
    m.overshoot_deg = max_over;
    m.settle_s      = settle_s;
    m.vbus_max      = plant.v_bus_max;
    return m;
}

/* TC3: Holding Torque Disturbance Rejection (0 -> -0.012 Nm step @ 0 RPM -> release) */
static void run_tc3_disturbance(const char *raw_dir,
                                float *out_peak_defl, float *out_loaded_err, float *out_iq_hold)
{
    char path[512];
    snprintf(path, sizeof(path), "%s/tc3_holding_torque_disturbance.csv", raw_dir);
    FILE *fp = fopen(path, "w");
    fprintf(fp, "t_s,t_load_mnm,target_deg,true_deg,err_deg,rpm,id_a,iq_a,hold_a\n");

    sil_plant_t plant;
    plant_init_a2212_bench(&plant);
    const float  enc_zero = 1.10f;
    const int8_t enc_dir  = 1;

    esc_foc_t foc;
    esc_foc_init(&foc);
    esc_foc_params_t par = foc.par;
    par.enc_zero_rad     = enc_zero;
    par.enc_dir          = enc_dir;
    par.enc_calibrated   = true;
    esc_foc_apply_params(&foc, &par);
    (void)esc_foc_start_pos(&foc, 0.0f);

    float  ia = 0, ib = 0, ic = 0, du = 0.5f, dv = 0.5f, dw = 0.5f;
    float  held_mech = mt6701_quantize(0.0f, enc_zero, enc_dir);
    float  prev_th   = 0.0f;
    double true_pos  = 0.0;
    float  peak_defl = 0.0f;
    float  err_at_15 = 0.0f;
    float  iq_at_15  = 0.0f;

    /* 2.8 seconds total: load ON [0.20s .. 1.60s], OFF [1.60s .. 2.80s] */
    for (int k = 0; k < 44800; ++k) {
        float t_s   = (float)k * SIL_DT_S;
        plant.t_ext = (t_s >= 0.20f && t_s < 1.60f) ? -0.012f : 0.0f;

        bool fresh = ((k % SIL_ENC_DECIM) == 0);
        if (fresh) {
            held_mech = mt6701_quantize(plant.theta_m, enc_zero, enc_dir);
        }
        bool on = esc_foc_fast_step_enc(&foc, ia, ib, ic, plant.v_bus,
                                        plant.v_ph_u, plant.v_ph_v, plant.v_ph_w,
                                        held_mech, true, fresh, 60.0e-6f, SIL_DT_S,
                                        &du, &dv, &dw);
        plant_step(&plant, du, dv, dw, on, SIL_DT_S, &ia, &ib, &ic);
        true_pos += (double)esc_foc_wrap_pi(plant.theta_m - prev_th);
        prev_th = plant.theta_m;
        if ((k % SIL_SLOW_DECIM) == (SIL_SLOW_DECIM - 1)) {
            esc_foc_slow_tick(&foc, 0.005f);
        }
        float deg = (float)(true_pos * (180.0 / (double)ESC_FOC_PI));
        if (t_s >= 0.20f && t_s < 1.60f && fabsf(deg) > peak_defl) {
            peak_defl = fabsf(deg);
        }
        if (k == 25400) { /* t = 1.5875 s, settled under full 0.012 Nm load */
            err_at_15 = fabsf(deg);
            iq_at_15  = foc.i_q;
        }
        if ((k % 32) == 0) {
            fprintf(fp, "%.4f,%.2f,0.000,%.3f,%.3f,%.2f,%.3f,%.3f,%.3f\n",
                    t_s, -plant.t_ext * 1000.0f, deg, -deg, foc.rpm_est,
                    foc.i_d, foc.i_q, foc.pos_integrator_rpm);
        }
    }
    fclose(fp);
    *out_peak_defl  = peak_defl;
    *out_loaded_err = err_at_15;
    *out_iq_hold    = iq_at_15;
}

/* TC4: Rapid +1080 -> -1080 deg Reversal Bus-Pumping OVP + MT6701 Disconnect Safety Cutoff */
static void run_tc4_reversal_and_fault(const char *raw_dir,
                                       float *out_vbus_peak, float *out_rev_err,
                                       float *out_cutoff_us)
{
    char path[512];
    snprintf(path, sizeof(path), "%s/tc4_reversal_ovp_and_fault.csv", raw_dir);
    FILE *fp = fopen(path, "w");
    fprintf(fp, "t_s,phase,target_deg,true_deg,rpm,iq_a,vbus_v,enc_valid,inv_on,stall_fault\n");

    sil_plant_t plant;
    plant_init_a2212_bench(&plant);
    const float  enc_zero = 0.75f;
    const int8_t enc_dir  = -1;

    esc_foc_t foc;
    esc_foc_init(&foc);
    esc_foc_params_t par = foc.par;
    par.enc_zero_rad     = enc_zero;
    par.enc_dir          = enc_dir;
    par.enc_calibrated   = true;
    par.pos_max_rpm      = 3000.0f; /* Aggressive 3000 RPM reversal to stress Bus-Pumping OVP! */
    esc_foc_apply_params(&foc, &par);
    (void)esc_foc_start_pos(&foc, 1080.0f * (ESC_FOC_PI / 180.0f));

    float  ia = 0, ib = 0, ic = 0, du = 0.5f, dv = 0.5f, dw = 0.5f;
    float  held_mech = mt6701_quantize(0.0f, enc_zero, enc_dir);
    float  prev_th   = 0.0f;
    double true_pos  = 0.0;
    float  rev_err   = 0.0f;
    int    fault_tick = -1;
    const int k_unplug = 44800; /* t = 2.80 s: unplug MT6701 mid-motion! */

    /* 0..0.75s: move to +1080 deg; 0.75..2.50s: rapid reversal to -1080 deg; 2.50..3.00s: command 0 deg & unplug @ 2.80s */
    for (int k = 0; k < 48000; ++k) {
        if (k == 12000) {
            (void)esc_foc_start_pos(&foc, -1080.0f * (ESC_FOC_PI / 180.0f));
        } else if (k == 40000) {
            rev_err = fabsf((float)(true_pos * (180.0 / (double)ESC_FOC_PI)) - (-1080.0f));
            (void)esc_foc_start_pos(&foc, 0.0f);
        }
        bool enc_ok = (k < k_unplug);
        bool fresh  = ((k % SIL_ENC_DECIM) == 0);
        if (fresh && enc_ok) {
            held_mech = mt6701_quantize(plant.theta_m, enc_zero, enc_dir);
        }
        bool on = esc_foc_fast_step_enc(&foc, ia, ib, ic, plant.v_bus,
                                        plant.v_ph_u, plant.v_ph_v, plant.v_ph_w,
                                        held_mech, enc_ok, fresh, 60.0e-6f, SIL_DT_S,
                                        &du, &dv, &dw);
        if (!enc_ok && fault_tick < 0 && !on && foc.stall_fault) {
            fault_tick = k;
        }
        plant_step(&plant, du, dv, dw, on, SIL_DT_S, &ia, &ib, &ic);
        true_pos += (double)esc_foc_wrap_pi(plant.theta_m - prev_th);
        prev_th = plant.theta_m;
        if ((k % SIL_SLOW_DECIM) == (SIL_SLOW_DECIM - 1)) {
            esc_foc_slow_tick(&foc, 0.005f);
        }
        if ((k % 32) == 0 || (k >= k_unplug - 8 && k <= k_unplug + 16)) {
            const char *ph = (k < 12000) ? "MOVE_P1080" : (k < 40000) ? "REV_M1080" : "UNPLUG_TEST";
            fprintf(fp, "%.5f,%s,%.1f,%.3f,%.2f,%.3f,%.3f,%d,%d,%d\n",
                    (float)k * SIL_DT_S, ph,
                    foc.pos_target_rad * (180.0f / ESC_FOC_PI),
                    (float)(true_pos * (180.0 / (double)ESC_FOC_PI)),
                    foc.rpm_est, foc.i_q, plant.v_bus,
                    enc_ok ? 1 : 0, on ? 1 : 0, foc.stall_fault ? 1 : 0);
        }
    }
    fclose(fp);
    *out_vbus_peak = plant.v_bus_max;
    *out_rev_err   = rev_err;
    *out_cutoff_us = (fault_tick >= k_unplug) ? ((float)(fault_tick - k_unplug + 1) * SIL_DT_S * 1e6f) : -1.0f;
}

/* TC5 (v3.6.1): Unloaded Bare A2212 Bell (J=2.2e-6) + Real 12N14P +/-3.8 mNm Cogging Crest vs Valley */
static void run_tc5_cogging_crest(const char *raw_dir,
                                  float *out_crest_err, float *out_crest_p2p,
                                  float *out_valley_err, float *out_kp5_err)
{
    char path[512];
    snprintf(path, sizeof(path), "%s/tc5_12n14p_cogging_crest.csv", raw_dir);
    FILE *fp = fopen(path, "w");
    fprintf(fp, "case,t_s,target_deg,true_deg,err_deg,rpm,iq_a\n");

    const struct {
        const char *name;
        float       t_cog;
        float       tgt_deg;
        float       pos_kp;
        int         ticks;
    } cs[3] = {
        {"CREST_90",   0.0038f,  90.0f, 10.0f, 24000},
        {"VALLEY_90", -0.0038f,  90.0f, 10.0f, 24000},
        {"LOWKP5_360", 0.0038f, 360.0f,  5.0f, 28000},
    };
    float fin[3] = {0}, p2p[3] = {0};

    for (int ci = 0; ci < 3; ++ci) {
        sil_plant_t plant;
        plant_init_a2212_bench(&plant);
        plant.j_kgm2        = 2.2e-6f;
        plant.v_bus         = 12.29f;
        plant.v_adapter     = 12.29f;
        plant.t_cog_nm      = cs[ci].t_cog;
        plant.t_cog_ref_rad = cs[ci].tgt_deg * (ESC_FOC_PI / 180.0f);

        esc_foc_t foc;
        esc_foc_init(&foc);
        esc_foc_params_t par = foc.par;
        par.enc_zero_rad     = 1.10f;
        par.enc_dir          = -1;
        par.enc_calibrated   = true;
        par.pos_kp_rpm_deg   = cs[ci].pos_kp;
        esc_foc_apply_params(&foc, &par);
        (void)esc_foc_start_pos(&foc, cs[ci].tgt_deg * (ESC_FOC_PI / 180.0f));

        float  ia = 0, ib = 0, ic = 0, du = 0.5f, dv = 0.5f, dw = 0.5f;
        float  held_mech = mt6701_quantize(0.0f, 1.10f, -1);
        float  prev_th = 0.0f, tmin = 1e9f, tmax = -1e9f;
        double tpos = 0.0;

        for (int k = 0; k < cs[ci].ticks; ++k) {
            bool fresh = ((k % SIL_ENC_DECIM) == 0);
            if (fresh) {
                held_mech = mt6701_quantize(plant.theta_m, 1.10f, -1);
            }
            bool on = esc_foc_fast_step_enc(&foc, ia, ib, ic, plant.v_bus,
                                            plant.v_ph_u, plant.v_ph_v, plant.v_ph_w,
                                            held_mech, true, fresh, 60.0e-6f, SIL_DT_S,
                                            &du, &dv, &dw);
            plant_step(&plant, du, dv, dw, on, SIL_DT_S, &ia, &ib, &ic);
            tpos += (double)esc_foc_wrap_pi(plant.theta_m - prev_th);
            prev_th = plant.theta_m;
            if ((k % SIL_SLOW_DECIM) == (SIL_SLOW_DECIM - 1)) {
                esc_foc_slow_tick(&foc, 0.005f);
            }
            float deg = (float)(tpos * (180.0 / (double)ESC_FOC_PI));
            float err = deg - cs[ci].tgt_deg;
            if (k >= cs[ci].ticks - 6400) {
                if (err < tmin) tmin = err;
                if (err > tmax) tmax = err;
            }
            if ((k % 32) == 0) {
                fprintf(fp, "%s,%.4f,%.1f,%.3f,%.3f,%.2f,%.3f\n",
                        cs[ci].name, (float)k * SIL_DT_S, cs[ci].tgt_deg, deg, err, foc.rpm_est, foc.i_q);
            }
        }
        fin[ci] = fabsf((float)(tpos * (180.0 / (double)ESC_FOC_PI)) - cs[ci].tgt_deg);
        p2p[ci] = tmax - tmin;
    }
    fclose(fp);
    *out_crest_err  = fin[0];
    *out_crest_p2p  = p2p[0];
    *out_valley_err = fin[1];
    *out_kp5_err    = fin[2];
}

int main(int argc, char **argv)
{
    if (argc < 3) {
        fprintf(stderr, "Usage: %s <raw_dir> <summary_json>\n", argv[0]);
        return 2;
    }
    const char *raw_dir  = argv[1];
    const char *json_out = argv[2];

    float v35_max_4k = 0, v36_max_4k = 0, v35_rms_4k = 0, v36_rms_4k = 0;
    run_tc1_extrapolator_ab(raw_dir, &v35_max_4k, &v36_max_4k, &v35_rms_4k, &v36_rms_4k);

    char path_steps[512];
    snprintf(path_steps, sizeof(path_steps), "%s/tc2_position_steps.csv", raw_dir);
    FILE *fp_st = fopen(path_steps, "w");
    fprintf(fp_st, "step,t_s,target_deg,true_deg,est_deg,rpm,iq_a,vbus_v\n");
    step_metrics_t m10   = run_single_step(fp_st, "STEP_10",    10.0f,   16000);
    step_metrics_t m90   = run_single_step(fp_st, "STEP_90",    90.0f,   16000);
    step_metrics_t m360  = run_single_step(fp_st, "STEP_360",   360.0f,  20000);
    step_metrics_t m1080 = run_single_step(fp_st, "STEP_1080",  1080.0f, 28000);
    step_metrics_t mm540 = run_single_step(fp_st, "STEP_M540", -540.0f,  24000);
    fclose(fp_st);

    float peak_defl = 0, loaded_err = 0, iq_hold = 0;
    run_tc3_disturbance(raw_dir, &peak_defl, &loaded_err, &iq_hold);

    float vbus_peak = 0, rev_err = 0, cutoff_us = 0;
    run_tc4_reversal_and_fault(raw_dir, &vbus_peak, &rev_err, &cutoff_us);

    float crest_err = 0, crest_p2p = 0, valley_err = 0, kp5_err = 0;
    run_tc5_cogging_crest(raw_dir, &crest_err, &crest_p2p, &valley_err, &kp5_err);

    FILE *fj = fopen(json_out, "w");
    fprintf(fj, "{\n");
    fprintf(fj, "  \"firmware\": \"3.6.2-foc-f401\",\n");
    fprintf(fj, "  \"mode\": \"C99_SIL_PLANT_CALIBRATED_FROM_REAL_2026_12_07_AND_2026_12_08_COM23_DATA\",\n");
    fprintf(fj, "  \"tc1_extrapolator_4000rpm\": {\n");
    fprintf(fj, "    \"v35_zoh_rms_elec_deg\": %.3f,\n", v35_rms_4k);
    fprintf(fj, "    \"v35_zoh_max_elec_deg\": %.3f,\n", v35_max_4k);
    fprintf(fj, "    \"v36_extrap_rms_elec_deg\": %.3f,\n", v36_rms_4k);
    fprintf(fj, "    \"v36_extrap_max_elec_deg\": %.3f\n", v36_max_4k);
    fprintf(fj, "  },\n");
    fprintf(fj, "  \"tc2_position_steps\": {\n");
    fprintf(fj, "    \"step_10deg\": {\"final_err_deg\": %.4f, \"overshoot_deg\": %.4f, \"settle_0p5deg_s\": %.4f},\n", m10.err_final_deg, m10.overshoot_deg, m10.settle_s);
    fprintf(fj, "    \"step_90deg\": {\"final_err_deg\": %.4f, \"overshoot_deg\": %.4f, \"settle_0p5deg_s\": %.4f},\n", m90.err_final_deg, m90.overshoot_deg, m90.settle_s);
    fprintf(fj, "    \"step_360deg\": {\"final_err_deg\": %.4f, \"overshoot_deg\": %.4f, \"settle_0p5deg_s\": %.4f},\n", m360.err_final_deg, m360.overshoot_deg, m360.settle_s);
    fprintf(fj, "    \"step_1080deg\": {\"final_err_deg\": %.4f, \"overshoot_deg\": %.4f, \"settle_0p5deg_s\": %.4f},\n", m1080.err_final_deg, m1080.overshoot_deg, m1080.settle_s);
    fprintf(fj, "    \"step_m540deg\": {\"final_err_deg\": %.4f, \"overshoot_deg\": %.4f, \"settle_0p5deg_s\": %.4f}\n", mm540.err_final_deg, mm540.overshoot_deg, mm540.settle_s);
    fprintf(fj, "  },\n");
    fprintf(fj, "  \"tc3_holding_disturbance_12mnm\": {\n");
    fprintf(fj, "    \"peak_deflection_deg\": %.3f,\n", peak_defl);
    fprintf(fj, "    \"settled_loaded_err_deg\": %.4f,\n", loaded_err);
    fprintf(fj, "    \"holding_iq_a\": %.3f\n", iq_hold);
    fprintf(fj, "  },\n");
    fprintf(fj, "  \"tc4_reversal_ovp_and_unplug\": {\n");
    fprintf(fj, "    \"reversal_6turns_vbus_peak_v\": %.3f,\n", vbus_peak);
    fprintf(fj, "    \"reversal_final_err_deg\": %.4f,\n", rev_err);
    fprintf(fj, "    \"mt6701_disconnect_cutoff_us\": %.1f\n", cutoff_us);
    fprintf(fj, "  },\n");
    fprintf(fj, "  \"tc5_12n14p_cogging_crest_v361\": {\n");
    fprintf(fj, "    \"bare_bell_crest_err_deg\": %.4f,\n", crest_err);
    fprintf(fj, "    \"bare_bell_crest_p2p_deg\": %.4f,\n", crest_p2p);
    fprintf(fj, "    \"bare_bell_valley_err_deg\": %.4f,\n", valley_err);
    fprintf(fj, "    \"low_kp5_360_err_deg\": %.4f\n", kp5_err);
    fprintf(fj, "  }\n");
    fprintf(fj, "}\n");
    fclose(fj);

    printf("SIL_OK v362 crest=%.3f(p2p=%.3f) val=%.3f kp5=%.3f err90=%.3f load_err=%.3f vbus_pk=%.3f cut_us=%.1f\n",
           crest_err, crest_p2p, valley_err, kp5_err, m90.err_final_deg, loaded_err, vbus_peak, cutoff_us);
    return 0;
}
