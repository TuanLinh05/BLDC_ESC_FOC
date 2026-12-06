#include "esc_foc_observer.h"

#include <math.h>
#include <stddef.h>

#include "esc_foc_math.h"

#define OBS_LOCK_TICKS_REQ   160u     /* 160 * 62.5 us = 10 ms continuous valid flux norm */
#define OBS_MIN_LOCK_OMEGA   350.0f   /* ~477 RPM @ 7 PP (~420 mV real BEMF; V_dt modeled in observer) */
#define OBS_FLUX_RATIO_MIN   0.55f
#define OBS_FLUX_RATIO_MAX   1.45f

void esc_foc_pll_init(esc_foc_pll_t *pll, float bw_rads, float omega_max_rads)
{
    if (pll == NULL) {
        return;
    }
    float wn = esc_foc_clampf(bw_rads, 20.0f, 3000.0f);
    /* Critically damped (zeta = 0.7071): Kp = 1.414 * wn, Ki = wn^2 */
    pll->kp             = 1.41421356f * wn;
    pll->ki             = wn * wn;
    pll->omega_max_rads = (omega_max_rads > 100.0f) ? omega_max_rads : 15000.0f;
    pll->theta_rad      = 0.0f;
    pll->omega_e_rads   = 0.0f;
}

void esc_foc_pll_reset(esc_foc_pll_t *pll, float theta_rad, float omega_e_rads)
{
    if (pll == NULL) {
        return;
    }
    pll->theta_rad    = esc_foc_wrap_2pi(theta_rad);
    pll->omega_e_rads = esc_foc_clampf(omega_e_rads, -pll->omega_max_rads, pll->omega_max_rads);
}

void esc_foc_pll_update(esc_foc_pll_t *pll, float theta_meas_rad, float dt_s)
{
    if (pll == NULL || dt_s <= 0.0f || dt_s > 0.02f) {
        return;
    }
    /* Standard discrete predict-then-correct PLL so theta_rad matches sample instant k exactly:
     * 1. Predict angle forward by 1 tick using prior omega
     * 2. Measure wrapped innovation err = wrap_pi(theta_meas[k] - theta_pred[k])
     * 3. Correct angle & velocity estimates */
    float theta_pred = esc_foc_wrap_2pi(pll->theta_rad + pll->omega_e_rads * dt_s);
    float err        = esc_foc_wrap_pi(theta_meas_rad - theta_pred);

    pll->omega_e_rads = esc_foc_clampf(
        pll->omega_e_rads + pll->ki * err * dt_s,
        -pll->omega_max_rads,
        pll->omega_max_rads);

    pll->theta_rad = esc_foc_wrap_2pi(theta_pred + pll->kp * err * dt_s);
}

void esc_foc_obs_init(esc_foc_obs_t *obs, float rs_ohm, float ls_h, float flux_wb,
                      float obs_bw_rads, float pll_bw_rads, uint8_t pole_pairs)
{
    if (obs == NULL) {
        return;
    }
    obs->rs_ohm      = esc_foc_clampf(rs_ohm, 0.01f, 20.0f);
    obs->ls_h        = esc_foc_clampf(ls_h, 1e-6f, 0.05f);
    obs->flux_wb     = esc_foc_clampf(flux_wb, 5e-5f, 0.2f);
    obs->obs_bw_rads = esc_foc_clampf(obs_bw_rads, 100.0f, 10000.0f);
    obs->pole_pairs  = (pole_pairs >= 1u && pole_pairs <= 24u) ? pole_pairs : 7u;

    esc_foc_pll_init(&obs->pll, pll_bw_rads, 15000.0f);
    esc_foc_obs_reset(obs, 0.0f, 0.0f, 0.0f, 0.0f);
}

void esc_foc_obs_reset(esc_foc_obs_t *obs, float theta_e_rad, float omega_e_rads,
                       float i_alpha, float i_beta)
{
    if (obs == NULL) {
        return;
    }
    float s = 0.0f;
    float c = 1.0f;
    esc_foc_sincos(theta_e_rad, &s, &c);

    obs->eta_alpha  = obs->flux_wb * c;
    obs->eta_beta   = obs->flux_wb * s;
    obs->x_alpha    = obs->eta_alpha + obs->ls_h * i_alpha;
    obs->x_beta     = obs->eta_beta + obs->ls_h * i_beta;
    obs->flux_ratio = 1.0f;
    obs->lock_ticks = 0u;
    obs->locked     = false;

    esc_foc_pll_reset(&obs->pll, theta_e_rad, omega_e_rads);
}

void esc_foc_obs_update(esc_foc_obs_t *obs, float v_alpha, float v_beta,
                        float i_alpha, float i_beta, float dt_s)
{
    if (obs == NULL || dt_s <= 0.0f || dt_s > 0.01f) {
        return;
    }
    if (!isfinite(v_alpha) || !isfinite(v_beta) || !isfinite(i_alpha) || !isfinite(i_beta)) {
        return;
    }

    /* Rotor permanent-magnet flux estimate: eta = x - Ls * i_s */
    float eta_a = obs->x_alpha - obs->ls_h * i_alpha;
    float eta_b = obs->x_beta - obs->ls_h * i_beta;

    float psi_f  = obs->flux_wb;
    float psi_f2 = psi_f * psi_f;
    float eta2   = eta_a * eta_a + eta_b * eta_b;

    /* Normalized Ortega nonlinear flux-norm error:
     * err_norm = 1 - (||eta|| / psi_f)^2, clamped to [-1.5, +1.5] so explicit Euler
     * integration is provably bounded and never blows up under step transients! */
    float ratio2   = eta2 / psi_f2;
    float err_norm = esc_foc_clampf(1.0f - ratio2, -1.5f, 1.5f);

    /* Ensure Euler stability: radial correction step <= 0.45 per tick */
    float k_rad = 0.5f * obs->obs_bw_rads;
    float max_k = 0.45f / dt_s;
    if (k_rad > max_k) {
        k_rad = max_k;
    }
    float corr = k_rad * err_norm;

    /* State integration: dx/dt = v_s - Rs * i_s + corr * eta */
    float dx_a = v_alpha - obs->rs_ohm * i_alpha + corr * eta_a;
    float dx_b = v_beta - obs->rs_ohm * i_beta + corr * eta_b;

    obs->x_alpha += dx_a * dt_s;
    obs->x_beta  += dx_b * dt_s;

    /* Hard safety clamp on flux state magnitude (<= 4 * psi_f) */
    float x_lim = 4.0f * psi_f;
    obs->x_alpha = esc_foc_clampf(obs->x_alpha, -x_lim, x_lim);
    obs->x_beta  = esc_foc_clampf(obs->x_beta, -x_lim, x_lim);

    /* Refresh rotor flux vector and extract electrical angle into PLL */
    obs->eta_alpha = obs->x_alpha - obs->ls_h * i_alpha;
    obs->eta_beta  = obs->x_beta - obs->ls_h * i_beta;

    float eta_mag = sqrtf(obs->eta_alpha * obs->eta_alpha + obs->eta_beta * obs->eta_beta);
    float ratio   = eta_mag / psi_f;
    obs->flux_ratio += 0.05f * (ratio - obs->flux_ratio);

    if (eta_mag > 0.1f * psi_f) {
        float theta_obs = esc_foc_wrap_2pi(atan2f(obs->eta_beta, obs->eta_alpha));
        esc_foc_pll_update(&obs->pll, theta_obs, dt_s);
    }

    bool good_flux  = (obs->flux_ratio >= OBS_FLUX_RATIO_MIN &&
                       obs->flux_ratio <= OBS_FLUX_RATIO_MAX);
    bool good_speed = (fabsf(obs->pll.omega_e_rads) >= OBS_MIN_LOCK_OMEGA);
    if (good_flux && good_speed) {
        if (obs->lock_ticks < OBS_LOCK_TICKS_REQ) {
            obs->lock_ticks++;
        }
        if (obs->lock_ticks >= OBS_LOCK_TICKS_REQ) {
            obs->locked = true;
        }
    } else {
        obs->lock_ticks = 0u;
        obs->locked     = false;
    }
}

float esc_foc_obs_get_rpm(const esc_foc_obs_t *obs)
{
    if (obs == NULL || obs->pole_pairs == 0u) {
        return 0.0f;
    }
    return (obs->pll.omega_e_rads * 60.0f) / (ESC_FOC_TWO_PI * (float)obs->pole_pairs);
}
