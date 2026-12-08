/*
 * v34_stage1_bench.c — Real-Data-Calibrated Stage-1 Verification Benchmark for FOC v3.4.0
 * Compiles directly against production C99 core (esc_foc_ctrl, esc_foc_observer, esc_foc_smo,
 * esc_foc_scope, esc_nvm, esc_foc_math) using real 2026-12-07 COM23 hardware parameters:
 *   Rs = 115 mOhm, Ls = 14 uH (live 2 kHz DFT Auto-ID), psi_f = 895.1 uWb, dt_frac = 0.020,
 *   V_bus = 12.009 V, INA240 noise sigma = 30 mA, TIM1 1-tick preload lag.
 */
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esc_foc_ctrl.h"
#include "esc_foc_math.h"
#include "esc_foc_scope.h"
#include "esc_nvm.h"

#define DT_S        62.5e-6f /* 16.000 kHz */
#define SLOW_DECIM  80       /* 5.0 ms (200 Hz) */

typedef struct {
    float rs_ohm;
    float ls_h;
    float flux_wb;
    float j_kgm2;
    float b_visc;
    float t_coulomb;
    float t_load;
    float k_prop; /* Aerodynamic propeller drag k * omega_m^2 */
    float v_bus;
    float dt_frac;
    float noise_i_a;
    bool  pwm_1tick_lag;
    uint8_t pp;

    float i_alpha, i_beta;
    float omega_m, theta_m;
    float du_prev, dv_prev, dw_prev;
    bool  on_prev;
    float v_ph_u, v_ph_v, v_ph_w;
    uint32_t rng;
} real_plant_t;

static float rand_gauss(uint32_t *st)
{
    float sum = 0.0f;
    for (int i = 0; i < 6; ++i) {
        *st = (*st) * 1664525u + 1013904223u;
        sum += (float)((*st) >> 16) / 65536.0f;
    }
    return (sum - 3.0f) * 1.41421356f;
}

static void plant_init_com23(real_plant_t *p)
{
    memset(p, 0, sizeof(*p));
    p->rs_ohm        = 0.115f;    /* Live COM23 Auto-ID 2026-12-07 */
    p->ls_h          = 14.0e-6f;  /* Live COM23 2 kHz DFT Auto-ID 2026-12-07 */
    p->flux_wb       = 0.0008951f;/* Live COM23 linear BEMF fit 2000-8500 RPM */
    p->j_kgm2        = 4.5e-6f;
    p->b_visc        = 1.2e-5f;
    p->t_coulomb     = 0.0006f;
    p->v_bus         = 12.009f;   /* Live COM23 idle rail */
    p->dt_frac       = 0.020f;    /* Live COM23 IDENT 20 permille */
    p->noise_i_a     = 0.030f;    /* Live COM23 INA240 sigma (29-36 mA) */
    p->pwm_1tick_lag = true;
    p->pp            = 7u;
    p->theta_m       = 0.35f;
    p->du_prev = p->dv_prev = p->dw_prev = 0.5f;
    p->rng           = 0x20261207u;
}

static void plant_step(real_plant_t *p, float du_cmd, float dv_cmd, float dw_cmd, bool on_cmd,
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
        float th_e = esc_foc_wrap_2pi((float)p->pp * p->theta_m);
        float we   = (float)p->pp * p->omega_m;
        float se = sinf(th_e), ce = cosf(th_e);
        float ea = -we * p->flux_wb * se;
        float eb =  we * p->flux_wb * ce;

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
            /* Exact stationary-frame SPMSM ODE */
            p->i_alpha = esc_foc_clampf(p->i_alpha + ((val - p->rs_ohm * p->i_alpha - ea) / p->ls_h) * h, -25.0f, 25.0f);
            p->i_beta  = esc_foc_clampf(p->i_beta  + ((vbe - p->rs_ohm * p->i_beta  - eb) / p->ls_h) * h, -25.0f, 25.0f);
        }

        float iq_t = -p->i_alpha * se + p->i_beta * ce;
        float te   = 1.5f * (float)p->pp * p->flux_wb * iq_t;
        float drag = p->b_visc * p->omega_m + p->k_prop * p->omega_m * fabsf(p->omega_m) + p->t_load;
        if (p->omega_m > 0.5f) drag += p->t_coulomb;
        else if (p->omega_m < -0.5f) drag -= p->t_coulomb;
        else if (fabsf(te - p->t_load) <= p->t_coulomb) { te = 0.0f; drag = 0.0f; }
        p->omega_m += ((te - drag) / p->j_kgm2) * h;
        p->theta_m  = esc_foc_wrap_2pi(p->theta_m + p->omega_m * h);
    }

    float ia = p->i_alpha;
    float ib = -0.5f * p->i_alpha + ESC_FOC_SQRT3_OVER_2 * p->i_beta;
    float ic = -0.5f * p->i_alpha - ESC_FOC_SQRT3_OVER_2 * p->i_beta;
    *out_ia = ia + p->noise_i_a * rand_gauss(&p->rng);
    *out_ib = ib + p->noise_i_a * rand_gauss(&p->rng);
    *out_ic = ic + p->noise_i_a * rand_gauss(&p->rng);
    *out_vu = p->v_ph_u;
    *out_vv = p->v_ph_v;
    *out_vw = p->v_ph_w;
}

static void save_scope_csv(const char *path, const esc_foc_scope_t *sc)
{
    FILE *fp = fopen(path, "w");
    fprintf(fp, "idx,t_ms,iu_ma,iv_ma,iw_ma,id_ma,iq_ma,vd_mv,vq_mv,theta_deg,vbus_mv,rpm\n");
    float fs = (float)esc_foc_scope_fs_hz(sc);
    for (uint16_t i = 0u; i < sc->count; ++i) {
        esc_foc_scope_sample_t s;
        if (esc_foc_scope_get(sc, i, &s)) {
            fprintf(fp, "%u,%.4f,%d,%d,%d,%d,%d,%d,%d,%.2f,%u,%d\n",
                    (unsigned)i, ((float)i / fs) * 1000.0f,
                    (int)s.iu_ma, (int)s.iv_ma, (int)s.iw_ma,
                    (int)s.id_ma, (int)s.iq_ma, (int)s.vd_mv, (int)s.vq_mv,
                    (float)s.theta_cdeg * 0.01f, (unsigned)s.vbus_mv, (int)s.rpm);
        }
    }
    fclose(fp);
}

/* ==================== TC1: 16 kHz Scope Capture (THETA0 + STEP triggers) ==================== */
static int run_tc1_scope(const char *out_dir)
{
    real_plant_t pl; plant_init_com23(&pl);
    pl.t_load  = 0.012f; /* Loaded 3000 RPM so 3-phase sine current ~1.4 A peak for crisp FFT */
    pl.omega_m = 3000.0f * (ESC_FOC_TWO_PI / 60.0f);

    esc_foc_t foc; esc_foc_init(&foc);
    esc_foc_params_t par = foc.par;
    par.rs_ohm = pl.rs_ohm; par.ls_h = pl.ls_h; par.obs_dt_frac = pl.dt_frac;
    esc_foc_apply_params(&foc, &par);
    esc_foc_start_rpm(&foc, 3000.0f, 0u, ESC_FOC_SENSOR_OBSERVER);

    esc_foc_scope_t sc; esc_foc_scope_init(&sc);
    float ia=0, ib=0, ic=0, vu=0, vv=0, vw=0, du=0.5f, dv=0.5f, dw=0.5f;

    /* Settle 0.8 s, then arm THETA0 trigger @ full 16 kHz (512 samples = 32 ms) */
    for (int k = 0; k < 16000; ++k) {
        if (k == 12800) esc_foc_scope_arm(&sc, 1u, ESC_SCOPE_TRIG_THETA0);
        bool on = esc_foc_fast_step_vph(&foc, ia, ib, ic, pl.v_bus, vu, vv, vw, 0, false, DT_S, &du, &dv, &dw);
        esc_foc_scope_push_isr(&sc, ia, ib, ic, foc.i_d, foc.i_q, foc.v_d, foc.v_q, foc.theta_e_rad, pl.v_bus, foc.rpm_est);
        plant_step(&pl, du, dv, dw, on, &ia, &ib, &ic, &vu, &vv, &vw);
        if ((k % SLOW_DECIM) == (SLOW_DECIM - 1)) esc_foc_slow_tick(&foc, 0.005f);
    }
    char path[512];
    snprintf(path, sizeof(path), "%s/tc1_scope_3000rpm.csv", out_dir);
    save_scope_csv(path, &sc);
    esc_foc_scope_sample_t s0;
    bool ok1 = (sc.state == ESC_SCOPE_READY && sc.count == 512u && esc_foc_scope_get(&sc, 0u, &s0) && s0.theta_cdeg < 1000u);
    printf("[TC1A] 16kHz THETA0 @ 3000 RPM | state=%u count=%u theta0=%.2f deg | %s\n",
           (unsigned)sc.state, (unsigned)sc.count, s0.theta_cdeg * 0.01f, ok1 ? "PASS" : "FAIL");

    /* Step-trigger capture at 8 kHz (decim=2 -> 64 ms transient of 3000 -> 4200 RPM step) */
    esc_foc_scope_arm(&sc, 2u, ESC_SCOPE_TRIG_STEP);
    for (int k = 0; k < 2000; ++k) {
        if (k == 100) {
            esc_foc_start_rpm(&foc, 4200.0f, 0u, ESC_FOC_SENSOR_OBSERVER);
            esc_foc_scope_notify_step(&sc);
        }
        bool on = esc_foc_fast_step_vph(&foc, ia, ib, ic, pl.v_bus, vu, vv, vw, 0, false, DT_S, &du, &dv, &dw);
        esc_foc_scope_push_isr(&sc, ia, ib, ic, foc.i_d, foc.i_q, foc.v_d, foc.v_q, foc.theta_e_rad, pl.v_bus, foc.rpm_est);
        plant_step(&pl, du, dv, dw, on, &ia, &ib, &ic, &vu, &vv, &vw);
        if ((k % SLOW_DECIM) == (SLOW_DECIM - 1)) esc_foc_slow_tick(&foc, 0.005f);
    }
    snprintf(path, sizeof(path), "%s/tc1_scope_step_transient.csv", out_dir);
    save_scope_csv(path, &sc);
    bool ok2 = (sc.state == ESC_SCOPE_READY && sc.count == 512u);
    printf("[TC1B]  8kHz STEP   3000->4200 | state=%u count=%u fs=%u Hz | %s\n",
           (unsigned)sc.state, (unsigned)sc.count, (unsigned)esc_foc_scope_fs_hz(&sc), ok2 ? "PASS" : "FAIL");
    return (ok1 && ok2) ? 0 : 1;
}

/* ==================== TC2: Sector-5 Flash NVM Wear-Leveling & Power-Loss Audit ==================== */
#define SEC5_BYTES (128u * 1024u)
typedef struct { uint8_t mem[SEC5_BYTES]; uint32_t erases; int cut_after; } nor_sim_t;
static int nor_rd(void *c, uint32_t o, void *b, size_t n) { memcpy(b, &((nor_sim_t*)c)->mem[o], n); return 0; }
static int nor_wr(void *c, uint32_t o, uint32_t w) {
    nor_sim_t *f = (nor_sim_t*)c;
    if (f->cut_after == 0) return -1;
    if (f->cut_after > 0) f->cut_after--;
    uint32_t cur; memcpy(&cur, &f->mem[o], 4u);
    if ((cur & w) != w) return -1;
    uint32_t nxt = cur & w; memcpy(&f->mem[o], &nxt, 4u);
    return 0;
}
static int nor_er(void *c) { nor_sim_t *f = (nor_sim_t*)c; memset(f->mem, 0xFF, SEC5_BYTES); f->erases++; return 0; }

static int run_tc2_nvm(const char *out_dir)
{
    static nor_sim_t fl;
    memset(fl.mem, 0xFF, SEC5_BYTES); fl.erases = 0; fl.cut_after = -1;
    esc_nvm_backend_t be = {nor_rd, nor_wr, nor_er, SEC5_BYTES, &fl};

    esc_nvm_record_t rec = {0}, out = {0};
    esc_nvm_status_t st;
    rec.flags = ESC_NVM_FLAG_CAL_VALID | ESC_NVM_FLAG_IDENT_RS | ESC_NVM_FLAG_IDENT_LS | ESC_NVM_FLAG_IDENT_FLUX;
    rec.cal_zero_mv[0] = 1636; rec.cal_zero_mv[1] = 1636; rec.cal_zero_mv[2] = 1636; rec.cal_zero_mv[3] = 1641;
    rec.pole_pairs = 7; rec.fly_en = 1; rec.delay_comp_en = 1; rec.enc_dir = 1;
    rec.rs_ohm = 0.115f; rec.ls_h = 14.0e-6f; rec.flux_wb = 0.000895f; rec.obs_dt_frac = 0.020f;
    rec.curr_bw_hz = 250.0f; rec.obs_bw_rads = 2000.0f; rec.iq_max_a = 6.0f;
    rec.spd_kp_a_per_rpm = 0.002f; rec.spd_ki_a_per_rpms = 0.012f;
    rec.rpm_slew_rate = 6000.0f; rec.fw_max_id_a = 2.5f;
    rec.vbus_regen_start_v = 12.8f; rec.vbus_regen_max_v = 13.6f;
    rec.dob_bw_hz = 25.0f; rec.rotor_j_kgm2 = 4.5e-6f; rec.mod_max = 1.04f;
    rec.imax_ma = 10000; rec.vmin_mv = 9000; rec.vmax_mv = 15500; rec.max_duty_permille = 600;

    int ok_empty = (esc_nvm_load(&be, &out, &st) == -2);
    int ok_s1    = (esc_nvm_save(&be, &rec, &st) == 0 && st.seq == 1u && st.slot_idx == 0u);
    fl.cut_after = 12;
    int ok_torn  = (esc_nvm_save(&be, &rec, &st) == -1);
    fl.cut_after = -1;
    int ok_recov = (esc_nvm_load(&be, &out, &st) == 0 && st.seq == 1u && fabsf(out.ls_h - 14.0e-6f) < 1e-9f);

    /* Full 1,030-save wear-leveling wrap test */
    esc_nvm_reset(&be);
    uint32_t er_before = fl.erases;
    int ok_wrap = 1;
    for (uint32_t i = 1u; i <= 1030u; ++i) {
        rec.imax_ma = 9000u + i;
        if (esc_nvm_save(&be, &rec, &st) != 0 || st.seq != i) { ok_wrap = 0; break; }
    }
    ok_wrap = ok_wrap && ((fl.erases - er_before) == 1u) && (st.slot_idx == 5u);
    int ok_ld = (esc_nvm_load(&be, &out, &st) == 0 && st.seq == 1030u && out.imax_ma == 10030u);

    char path[512];
    snprintf(path, sizeof(path), "%s/tc2_nvm_audit.csv", out_dir);
    FILE *fp = fopen(path, "w");
    fprintf(fp, "check,result,detail\n");
    fprintf(fp, "empty_flash_detect,%d,returns -2 on 0xFF sector\n", ok_empty);
    fprintf(fp, "com23_cal_roundtrip,%d,Rs=115mOhm Ls=14uH flux=895uWb cal=1636..1641\n", ok_s1);
    fprintf(fp, "power_loss_torn_write,%d,cut after 12 words safely falls back to seq=1\n", ok_torn && ok_recov);
    fprintf(fp, "wear_level_1030_saves,%d,erases=%u final_slot=%u seq=1030\n", ok_wrap && ok_ld, (unsigned)(fl.erases - er_before), (unsigned)st.slot_idx);
    fclose(fp);
    int pass = ok_empty && ok_s1 && ok_torn && ok_recov && ok_wrap && ok_ld;
    printf("[TC2]  Sector-5 NVM (128B x 1024) | empty=%d torn_recov=%d wrap_1030=%d (1 erase, slot=%u) | %s\n",
           ok_empty, ok_torn && ok_recov, ok_wrap && ok_ld, (unsigned)st.slot_idx, pass ? "PASS" : "FAIL");
    return pass ? 0 : 1;
}

/* ==================== TC3: Load Torque DOB A/B (Step Load + Prop Drag) ==================== */
static int run_tc3_dob(const char *out_dir)
{
    char path[512];
    snprintf(path, sizeof(path), "%s/tc3_dob_load_step_ab.csv", out_dir);
    FILE *fp = fopen(path, "w");
    fprintf(fp, "mode,t_s,true_rpm,iq_a,dob_iq_a,t_load_mnm\n");

    const float bws[] = {0.0f, 15.0f, 30.0f};
    const char *names[] = {"DOB_OFF", "DOB_15Hz", "DOB_30Hz"};
    float droops[3] = {0, 0, 0};

    for (int m = 0; m < 3; ++m) {
        real_plant_t pl; plant_init_com23(&pl);
        pl.omega_m = 3500.0f * (ESC_FOC_TWO_PI / 60.0f);
        pl.k_prop  = 4.0e-8f; /* Realistic 8" prop aerodynamic drag k*w^2 */

        esc_foc_t foc; esc_foc_init(&foc);
        esc_foc_params_t par = foc.par;
        par.rs_ohm = pl.rs_ohm; par.ls_h = pl.ls_h; par.obs_dt_frac = pl.dt_frac;
        par.dob_bw_hz = bws[m]; par.rotor_j_kgm2 = pl.j_kgm2;
        esc_foc_apply_params(&foc, &par);
        esc_foc_start_rpm(&foc, 3500.0f, 0u, ESC_FOC_SENSOR_OBSERVER);

        float ia=0, ib=0, ic=0, vu=0, vv=0, vw=0, du=0.5f, dv=0.5f, dw=0.5f;
        float min_rpm = 3500.0f, max_ov = 3500.0f;
        for (int k = 0; k < 32000; ++k) { /* 2.0 s: step +0.015 Nm @ 0.8s, remove @ 1.4s */
            if (k == 12800) pl.t_load = 0.015f;
            if (k == 22400) pl.t_load = 0.0f;
            bool on = esc_foc_fast_step_vph(&foc, ia, ib, ic, pl.v_bus, vu, vv, vw, 0, false, DT_S, &du, &dv, &dw);
            plant_step(&pl, du, dv, dw, on, &ia, &ib, &ic, &vu, &vv, &vw);
            if ((k % SLOW_DECIM) == (SLOW_DECIM - 1)) esc_foc_slow_tick(&foc, 0.005f);
            float r = pl.omega_m * 60.0f / ESC_FOC_TWO_PI;
            if (k >= 12800 && k < 22400 && r < min_rpm) min_rpm = r;
            if (k >= 22400 && r > max_ov) max_ov = r;
            if (k >= 9600 && (k % 80) == 0) {
                fprintf(fp, "%s,%.4f,%.1f,%.3f,%.3f,%.1f\n",
                        names[m], (k - 9600) * DT_S, r, foc.i_q, foc.dob_iq_est_a, pl.t_load * 1000.0f);
            }
        }
        droops[m] = 3500.0f - min_rpm;
        printf("[TC3]  %-9s | +15 mNm step droop=%5.1f RPM | unload overshoot=%+5.1f RPM | flt=%d\n",
               names[m], droops[m], max_ov - 3500.0f, foc.stall_fault);
    }
    fclose(fp);
    return (droops[1] < droops[0] * 0.70f && droops[2] < droops[0] * 0.55f) ? 0 : 1;
}

/* ==================== TC4: SVPWM Overmodulation A/B on Real COM23 Ls=14uH ==================== */
static int run_tc4_overmod(const char *out_dir)
{
    char path[512];
    snprintf(path, sizeof(path), "%s/tc4_overmodulation_ab.csv", out_dir);
    FILE *fp = fopen(path, "w");
    fprintf(fp, "mod_max,fw_max_a,max_rpm,gain_pct,id_a,iq_a,p_elec_w,fault\n");

    const float mods[] = {0.90f, 0.96f, 1.00f, 1.04f};
    const float fws[]  = {0.0f, 2.5f};
    float base_rpm = 0.0f, best_ovm_rpm = 0.0f;

    for (int fi = 0; fi < 2; ++fi) {
        for (int mi = 0; mi < 4; ++mi) {
            real_plant_t pl; plant_init_com23(&pl);
            pl.omega_m = 4000.0f * (ESC_FOC_TWO_PI / 60.0f);

            esc_foc_t foc; esc_foc_init(&foc);
            esc_foc_params_t par = foc.par;
            par.rs_ohm = pl.rs_ohm; par.ls_h = pl.ls_h; par.obs_dt_frac = pl.dt_frac;
            par.mod_max = mods[mi]; par.fw_max_id_a = fws[fi]; par.rpm_slew_rate = 14000.0f;
            esc_foc_apply_params(&foc, &par);
            esc_foc_start_rpm(&foc, 12500.0f, 0u, ESC_FOC_SENSOR_OBSERVER);

            esc_foc_scope_t sc; esc_foc_scope_init(&sc);
            float ia=0, ib=0, ic=0, vu=0, vv=0, vw=0, du=0.5f, dv=0.5f, dw=0.5f;
            double rpm_sum = 0.0, id_sum = 0.0, iq_sum = 0.0, pe_sum = 0.0;
            int    avg_cnt = 0;
            for (int k = 0; k < 28000; ++k) {
                if (fi == 0 && mi == 3 && k == 24000) esc_foc_scope_arm(&sc, 1u, ESC_SCOPE_TRIG_THETA0);
                bool on = esc_foc_fast_step_vph(&foc, ia, ib, ic, pl.v_bus, vu, vv, vw, 0, false, DT_S, &du, &dv, &dw);
                if (fi == 0 && mi == 3) {
                    esc_foc_scope_push_isr(&sc, ia, ib, ic, foc.i_d, foc.i_q, foc.v_d, foc.v_q, foc.theta_e_rad, pl.v_bus, foc.rpm_est);
                }
                plant_step(&pl, du, dv, dw, on, &ia, &ib, &ic, &vu, &vv, &vw);
                if ((k % SLOW_DECIM) == (SLOW_DECIM - 1)) esc_foc_slow_tick(&foc, 0.005f);
                if (k >= 26000) {
                    rpm_sum += (double)(pl.omega_m * 60.0f / ESC_FOC_TWO_PI);
                    id_sum  += (double)foc.i_d;
                    iq_sum  += (double)foc.i_q;
                    pe_sum  += (double)(1.5f * (foc.v_d * foc.i_d + foc.v_q * foc.i_q));
                    avg_cnt++;
                }
            }
            if (fi == 0 && mi == 3) {
                char spath[512];
                snprintf(spath, sizeof(spath), "%s/tc4_scope_ovm_104.csv", out_dir);
                save_scope_csv(spath, &sc);
            }
            float rmax   = (float)(rpm_sum / avg_cnt);
            float id_avg = (float)(id_sum / avg_cnt);
            float iq_avg = (float)(iq_sum / avg_cnt);
            float pe_avg = (float)(pe_sum / avg_cnt);
            if (fi == 0 && mi == 0) base_rpm = rmax;
            if (fi == 0 && mi == 3) best_ovm_rpm = rmax;
            float gain = 100.0f * (rmax - base_rpm) / base_rpm;
            fprintf(fp, "%.2f,%.1f,%.1f,%.2f,%.3f,%.3f,%.2f,%d\n",
                    mods[mi], fws[fi], rmax, gain, id_avg, iq_avg, pe_avg, foc.stall_fault ? 1 : 0);
            printf("[TC4]  mod=%.2f FW=%.1fA | max=%7.1f RPM (%+5.2f%%) | Id=%+5.2fA Iq=%+5.2fA | Pe=%5.2fW | flt=%d\n",
                   mods[mi], fws[fi], rmax, gain, id_avg, iq_avg, pe_avg, foc.stall_fault);
        }
    }
    fclose(fp);
    return (best_ovm_rpm > base_rpm + 250.0f) ? 0 : 1;
}

/* ==================== TC5: Hybrid Observer (sensor=4) vs Ortega vs SMO ==================== */
static int run_tc5_hybrid(const char *out_dir)
{
    char path[512];
    snprintf(path, sizeof(path), "%s/tc5_hybrid_observer_sweep.csv", out_dir);
    FILE *fp = fopen(path, "w");
    fprintf(fp, "observer,t_s,target_rpm,true_rpm,est_rpm,phase_err_deg,iq_a\n");

    /* Sweep across low-RPM SMO zone (600, 1000) -> blend zone (1800) -> Ortega zone (3200, 4200) -> back to 700 */
    const float steps[] = {2200.0f, 3200.0f, 4200.0f, 1800.0f, 1000.0f, 600.0f, 2600.0f};
    const esc_foc_sensor_t sensors[] = {ESC_FOC_SENSOR_OBSERVER, ESC_FOC_SENSOR_SMO, ESC_FOC_SENSOR_HYBRID};
    const char *names[] = {"Ortega", "SMO", "Hybrid"};
    int fails = 0;

    for (int s = 0; s < 3; ++s) {
        real_plant_t pl; plant_init_com23(&pl);
        esc_foc_t foc; esc_foc_init(&foc);
        esc_foc_params_t par = foc.par;
        par.rs_ohm = pl.rs_ohm; par.ls_h = pl.ls_h; par.obs_dt_frac = pl.dt_frac;
        esc_foc_apply_params(&foc, &par);
        esc_foc_start_rpm(&foc, steps[0], 0u, sensors[s]);

        float ia=0, ib=0, ic=0, vu=0, vv=0, vw=0, du=0.5f, dv=0.5f, dw=0.5f;
        double err_s = 0, ph_s = 0; int cnt = 0;
        float max_blend_jump = 0.0f;
        for (int st = 0; st < 7; ++st) {
            if (st > 0) esc_foc_start_rpm(&foc, steps[st], 0u, sensors[s]);
            int nticks = (st == 0) ? 40000 : 24000;
            for (int k = 0; k < nticks; ++k) {
                bool on = esc_foc_fast_step_vph(&foc, ia, ib, ic, pl.v_bus, vu, vv, vw, 0, false, DT_S, &du, &dv, &dw);
                plant_step(&pl, du, dv, dw, on, &ia, &ib, &ic, &vu, &vv, &vw);
                if ((k % SLOW_DECIM) == (SLOW_DECIM - 1)) esc_foc_slow_tick(&foc, 0.005f);
                float r = pl.omega_m * 60.0f / ESC_FOC_TWO_PI;
                float th_t = esc_foc_wrap_2pi((float)pl.pp * pl.theta_m);
                float ph = fabsf(esc_foc_wrap_pi(foc.theta_e_rad - th_t)) * (180.0f / ESC_FOC_PI);
                if (r >= 1350.0f && r <= 2250.0f && foc.state == ESC_FOC_CLOSED_RPM && ph > max_blend_jump) {
                    max_blend_jump = ph;
                }
                if (k >= nticks / 2 && foc.state == ESC_FOC_CLOSED_RPM) {
                    err_s += fabsf(r - steps[st]);
                    ph_s  += ph;
                    cnt++;
                }
                if ((k % 320) == 0) {
                    float t_tot = (st == 0 ? k : (40000 + (st - 1) * 24000 + k)) * DT_S;
                    fprintf(fp, "%s,%.4f,%.0f,%.1f,%.1f,%.2f,%.3f\n",
                            names[s], t_tot, steps[st], r, foc.rpm_est, ph, foc.i_q);
                }
            }
        }
        if (foc.stall_fault || cnt == 0 || (err_s / cnt) > 15.0) fails++;
        printf("[TC5]  %-7s | 600..4200 RPM MAE=%.2f RPM | avg_ph=%.2f deg | max_blend_ph=%.2f deg | flt=%d\n",
               names[s], cnt ? err_s / cnt : 999.0, cnt ? ph_s / cnt : 999.0, max_blend_jump, foc.stall_fault);
    }
    fclose(fp);
    return fails;
}

int main(int argc, char **argv)
{
    const char *out_dir = (argc > 1) ? argv[1] : ".";
    int f1 = run_tc1_scope(out_dir);
    int f2 = run_tc2_nvm(out_dir);
    int f3 = run_tc3_dob(out_dir);
    int f4 = run_tc4_overmod(out_dir);
    int f5 = run_tc5_hybrid(out_dir);
    int tot = f1 + f2 + f3 + f4 + f5;
    printf("STAGE 1 BENCHMARK SUITE COMPLETED (total fails=%d)\n", tot);
    return (tot == 0) ? 0 : 1;
}
