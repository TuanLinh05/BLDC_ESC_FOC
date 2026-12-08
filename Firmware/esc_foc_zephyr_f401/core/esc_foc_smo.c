#include "esc_foc_smo.h"

#include <math.h>
#include <stddef.h>

#include "esc_foc_math.h"

#define SMO_LOCK_TICKS_REQ   160u     /* 160 * 62.5 us = 10 ms continuous valid BEMF lock */
#define SMO_MIN_LOCK_OMEGA   350.0f   /* ~477 RPM @ 7 PP */
#define SMO_RATIO_MIN        0.45f
#define SMO_RATIO_MAX        1.65f
#define SMO_DISCRETE_GAIN    0.60f    /* Discrete sliding pole lambda = 1 - 0.60 = +0.40 (unconditionally stable) */

void esc_foc_smo_init(esc_foc_smo_t *smo, float rs_ohm, float ls_h, float flux_wb,
                      float pll_bw_rads, uint8_t pole_pairs)
{
    if (smo == NULL) {
        return;
    }
    smo->rs_ohm     = esc_foc_clampf(rs_ohm, 0.01f, 20.0f);
    smo->ls_h       = esc_foc_clampf(ls_h, 1e-6f, 0.05f);
    smo->flux_wb    = esc_foc_clampf(flux_wb, 5e-5f, 0.2f);
    smo->pole_pairs = (pole_pairs >= 1u && pole_pairs <= 24u) ? pole_pairs : 7u;

    esc_foc_pll_init(&smo->pll, pll_bw_rads, 15000.0f);
    esc_foc_smo_reset(smo, 0.0f, 0.0f, 0.0f, 0.0f);
}

void esc_foc_smo_reset(esc_foc_smo_t *smo, float theta_e_rad, float omega_e_rads,
                       float i_alpha, float i_beta)
{
    if (smo == NULL) {
        return;
    }
    float th = esc_foc_wrap_2pi(theta_e_rad);
    float s = 0.0f, c = 1.0f;
    esc_foc_sincos(th, &s, &c);

    smo->i_hat_alpha     = i_alpha;
    smo->i_hat_beta      = i_beta;
    smo->e_hat_alpha     = -omega_e_rads * smo->flux_wb * s;
    smo->e_hat_beta      =  omega_e_rads * smo->flux_wb * c;
    smo->bemf_omega_lpf  = omega_e_rads;
    smo->bemf_angle_init = (fabsf(omega_e_rads) > 50.0f);
    smo->bemf_prev_rad   = (omega_e_rads >= 0.0f)
                               ? esc_foc_wrap_2pi(th + ESC_FOC_HALF_PI)
                               : esc_foc_wrap_2pi(th - ESC_FOC_HALF_PI);
    smo->bemf_ratio      = 1.0f;
    smo->lock_ticks      = 0u;
    smo->locked          = false;

    esc_foc_pll_reset(&smo->pll, th, omega_e_rads);
}

void esc_foc_smo_update(esc_foc_smo_t *smo, float v_alpha, float v_beta,
                        float i_alpha, float i_beta, float dt_s)
{
    if (smo == NULL || dt_s <= 0.0f || dt_s > 0.01f) {
        return;
    }
    if (!isfinite(v_alpha + v_beta + i_alpha + i_beta)) {
        return;
    }

    /* 1. Continuous-boundary sliding law scaled to Ls/dt so discrete eigenvalue is fixed at 1 - 0.60 = +0.40
     *    across all inductance values (5 uH..50 mH) with zero chattering and exact unity DC BEMF gain! */
    float inv_dt    = 1.0f / dt_s;
    float k_lin     = (SMO_DISCRETE_GAIN * smo->ls_h) * inv_dt;
    float w_a       = fabsf(smo->pll.omega_e_rads);
    float w_b       = fabsf(smo->bemf_omega_lpf);
    float w_est_abs = (w_a > w_b) ? w_a : w_b;
    float k_slide   = 2.0f * w_est_abs * smo->flux_wb + 8.0f;
    if (k_slide > 24.0f) {
        k_slide = 24.0f;
    }

    float err_a = smo->i_hat_alpha - i_alpha;
    float err_b = smo->i_hat_beta - i_beta;
    float z_a   = esc_foc_clampf(k_lin * err_a, -k_slide, k_slide);
    float z_b   = esc_foc_clampf(k_lin * err_b, -k_slide, k_slide);

    /* 2. Stator current predictor using measured i in Rs*i so Rs cancels completely from z -> e */
    float inv_ls = dt_s / smo->ls_h;
    smo->i_hat_alpha = esc_foc_clampf(
        smo->i_hat_alpha + inv_ls * (v_alpha - smo->rs_ohm * i_alpha - z_a), -30.0f, 30.0f);
    smo->i_hat_beta = esc_foc_clampf(
        smo->i_hat_beta + inv_ls * (v_beta - smo->rs_ohm * i_beta - z_b), -30.0f, 30.0f);

    /* 3. Adaptive 1st-order LPF extracts smooth equivalent BEMF vector */
    float wc = 2.2f * w_est_abs;
    if (wc < 600.0f) {
        wc = 600.0f;
    } else if (wc > 8000.0f) {
        wc = 8000.0f;
    }
    float wc_dt     = wc * dt_s;
    float alpha_lpf = wc_dt / (1.0f + wc_dt);
    smo->e_hat_alpha += alpha_lpf * (z_a - smo->e_hat_alpha);
    smo->e_hat_beta  += alpha_lpf * (z_b - smo->e_hat_beta);

    float e2        = smo->e_hat_alpha * smo->e_hat_alpha + smo->e_hat_beta * smo->e_hat_beta;
    float e_min_thr = 0.25f * SMO_MIN_LOCK_OMEGA * smo->flux_wb;

    if (e2 > e_min_thr * e_min_thr) {
        /* 4. Exact discrete-time phase-lag & gain compensation for:
         *    H_sm(z)  = g * z^-1 / (1 - (1 - g) * z^-1)
         *    H_lpf(z) = a        / (1 - (1 - a) * z^-1)
         *    Using exact complex algebra: e_comp = e_hat * z_sm * z_lpf ->
         *      arg(e_comp) = th_bemf + lag_sm + lag_lpf  (1 fast_atan2f instead of 3!)
         *      |e_comp|    = |e_hat| * |z_sm| * |z_lpf|  (1 vsqrt.f32 instead of 3!)
         *    and order-5/6 Taylor for small |w_dt| <= 1.2 rad (0 sincos calls!) */
        float w_sign_src = (fabsf(smo->pll.omega_e_rads) > 200.0f)
                               ? smo->pll.omega_e_rads
                               : smo->bemf_omega_lpf;
        float w_dt = esc_foc_clampf(w_sign_src * dt_s, -1.2f, 1.2f);
        float wd2  = w_dt * w_dt;
        float sw   = w_dt * (1.0f + wd2 * (-0.16666667f + wd2 * 0.008333333f));
        float cw   = 1.0f + wd2 * (-0.5f + wd2 * (0.041666667f - wd2 * 0.001388889f));

        float p_sm     = 1.0f - SMO_DISCRETE_GAIN;
        float re_sm    = 1.0f - p_sm * cw;
        float im_sm    = p_sm * sw;

        float p_lpf    = 1.0f - alpha_lpf;
        float re_lpf   = 1.0f - p_lpf * cw;
        float im_lpf   = p_lpf * sw;

        float re_tot   = re_sm * re_lpf - im_sm * im_lpf;
        float im_tot   = re_sm * im_lpf + im_sm * re_lpf;

        /* Single complex multiply combines BEMF angle + SM lag + LPF lag AND reconstructs true norm! */
        float ec_a     = smo->e_hat_alpha * re_tot - smo->e_hat_beta * im_tot;
        float ec_b     = smo->e_hat_alpha * im_tot + smo->e_hat_beta * re_tot;
        float th_comp  = esc_foc_wrap_2pi(esc_foc_fast_atan2f(ec_b, ec_a));

        if (smo->bemf_angle_init) {
            float dth    = esc_foc_wrap_pi(th_comp - smo->bemf_prev_rad);
            float w_inst = esc_foc_clampf(dth * inv_dt, -15000.0f, 15000.0f);
            smo->bemf_omega_lpf += 0.04f * (w_inst - smo->bemf_omega_lpf);
        } else {
            smo->bemf_angle_init = true;
        }
        smo->bemf_prev_rad = th_comp;

        /* 0.5*w*dt (v_applied[k-1] midpoint) + 1.0*w*dt (z^-1 in H_sm) + quadrature BEMF shift */
        float shift      = (w_sign_src >= 0.0f) ? -ESC_FOC_HALF_PI : ESC_FOC_HALF_PI;
        float theta_flux = esc_foc_wrap_2pi(th_comp + 1.5f * w_dt + shift);

        /* Assist cold-start PLL pull-in when starting unlocked far from actual speed (e.g. 8500 RPM) */
        if (!smo->locked && fabsf(smo->bemf_omega_lpf - smo->pll.omega_e_rads) > 1200.0f) {
            smo->pll.omega_e_rads += 0.05f * (smo->bemf_omega_lpf - smo->pll.omega_e_rads);
        }
        esc_foc_pll_update(&smo->pll, theta_flux, dt_s);

        /* Exact discrete-time magnitude reconstruction: |e_comp| = |e_hat| * |z_sm| * |z_lpf| */
        float e_exp = fabsf(smo->pll.omega_e_rads) * smo->flux_wb;
        if (e_exp > 0.05f) {
            float ec_mag = sqrtf(ec_a * ec_a + ec_b * ec_b);
            float denom  = (SMO_DISCRETE_GAIN * alpha_lpf) * e_exp;
            float ratio  = esc_foc_clampf(ec_mag / denom, 0.0f, 4.0f);
            smo->bemf_ratio += 0.05f * (ratio - smo->bemf_ratio);
        }
    } else {
        smo->bemf_omega_lpf *= 0.98f;
        smo->pll.omega_e_rads *= 0.98f;
        smo->bemf_ratio *= 0.95f;
    }

    bool good_ratio = (smo->bemf_ratio >= SMO_RATIO_MIN && smo->bemf_ratio <= SMO_RATIO_MAX);
    bool good_speed = (fabsf(smo->pll.omega_e_rads) >= SMO_MIN_LOCK_OMEGA);
    if (good_ratio && good_speed) {
        if (smo->lock_ticks < SMO_LOCK_TICKS_REQ) {
            smo->lock_ticks++;
        }
        if (smo->lock_ticks >= SMO_LOCK_TICKS_REQ) {
            smo->locked = true;
        }
    } else {
        smo->lock_ticks = 0u;
        smo->locked     = false;
    }
}

float esc_foc_smo_get_rpm(const esc_foc_smo_t *smo)
{
    if (smo == NULL || smo->pole_pairs == 0u) {
        return 0.0f;
    }
    return (smo->pll.omega_e_rads * 60.0f) / (ESC_FOC_TWO_PI * (float)smo->pole_pairs);
}
