#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "esc_foc_math.h"
#include "esc_foc_observer.h"
#include "esc_foc_smo.h"

static void test_pll_tracks_cw_and_ccw_across_wraparound(void)
{
    esc_foc_pll_t pll;
    esc_foc_pll_init(&pll, 600.0f, 15000.0f);

    const float dt = 50e-6f;
    float true_theta = 5.5f;
    float true_omega = 2200.0f; /* ~3000 RPM @ 7 PP */

    for (int i = 0; i < 4000; ++i) { /* 200 ms */
        true_theta = esc_foc_wrap_2pi(true_theta + true_omega * dt);
        esc_foc_pll_update(&pll, true_theta, dt);
    }
    assert(fabsf(esc_foc_wrap_pi(pll.theta_rad - true_theta)) < 0.02f);
    assert(fabsf(pll.omega_e_rads - true_omega) < 10.0f);

    /* Now reverse to CCW (-1800 rad/s) */
    true_omega = -1800.0f;
    for (int i = 0; i < 4000; ++i) {
        true_theta = esc_foc_wrap_2pi(true_theta + true_omega * dt);
        esc_foc_pll_update(&pll, true_theta, dt);
    }
    assert(fabsf(esc_foc_wrap_pi(pll.theta_rad - true_theta)) < 0.02f);
    assert(fabsf(pll.omega_e_rads - true_omega) < 10.0f);
}

static void run_observer_test(float true_rpm, float rs_scale, float ls_scale, float init_err_rad)
{
    const float rs_true   = 0.123f;
    const float ls_true   = 25.0e-6f;
    const float flux_true = 0.000788f;
    const float dt        = 50e-6f;
    const uint8_t pp      = 7u;

    /* Plant runs at true (Rs, Ls); observer has potentially mismatched (Rs*rs_scale, Ls*ls_scale) */
    esc_foc_obs_t obs;
    esc_foc_obs_init(&obs, rs_true * rs_scale, ls_true * ls_scale, flux_true,
                     2000.0f, 600.0f, pp);
    esc_foc_obs_reset(&obs, init_err_rad, 0.0f, 0.0f, 0.0f);

    float omega_e = true_rpm * (ESC_FOC_TWO_PI * (float)pp / 60.0f);
    float theta_e = 0.0f;
    float iq_true = (true_rpm >= 0.0f) ? 2.0f : -2.0f;

    for (int k = 0; k < 4000; ++k) { /* 200 ms @ 20 kHz */
        float s = sinf(theta_e);
        float c = cosf(theta_e);

        /* Exact steady-state PMSM alpha-beta currents & voltages (Id=0, Iq=iq_true):
         * v_d = -omega_e * Ls * iq,  v_q = Rs * iq + omega_e * flux */
        float ia_al = -iq_true * s;
        float ia_be =  iq_true * c;
        float vd    = -omega_e * ls_true * iq_true;
        float vq    =  rs_true * iq_true + omega_e * flux_true;
        float va    =  vd * c - vq * s;
        float vb    =  vd * s + vq * c;

        esc_foc_obs_update(&obs, va, vb, ia_al, ia_be, dt);
        theta_e = esc_foc_wrap_2pi(theta_e + omega_e * dt);
    }

    float phase_err_deg = fabsf(esc_foc_wrap_pi(obs.pll.theta_rad - theta_e)) * (180.0f / ESC_FOC_PI);
    float rpm_est       = esc_foc_obs_get_rpm(&obs);
    assert(obs.locked);
    assert(phase_err_deg < 6.0f);
    assert(fabsf(rpm_est - true_rpm) < 40.0f);
}

static void test_ortega_flux_observer_convergence_and_robustness(void)
{
    /* 1. Large 90-deg initial error at 2500 RPM CW -> converges & locks cleanly */
    run_observer_test(2500.0f, 1.0f, 1.0f, ESC_FOC_HALF_PI);

    /* 2. Reverse -2500 RPM CCW */
    run_observer_test(-2500.0f, 1.0f, 1.0f, -1.0f);

    /* 3. Parameter mismatch robustness: +20% Rs & -20% Ls at 3000 RPM */
    run_observer_test(3000.0f, 1.20f, 0.80f, 0.8f);

    /* 4. Low speed (800 RPM) convergence */
    run_observer_test(800.0f, 1.0f, 1.0f, 0.5f);
}

static void run_smo_test(float true_rpm, float rs_scale, float ls_scale, float noise_a)
{
    const float rs_true   = 0.105f;
    const float ls_true   = 25.0e-6f;
    const float flux_true = 0.000895f;
    const float dt        = 62.5e-6f; /* 16 kHz */
    const uint8_t pp      = 7u;

    esc_foc_smo_t smo;
    esc_foc_smo_init(&smo, rs_true * rs_scale, ls_true * ls_scale, flux_true, 600.0f, pp);

    float omega_e = true_rpm * (ESC_FOC_TWO_PI * (float)pp / 60.0f);
    float theta_e = 0.4f;
    float iq_true = (true_rpm >= 0.0f) ? 1.5f : -1.5f;
    uint32_t rng  = 0x12345678u;

    for (int k = 0; k < 4800; ++k) { /* 300 ms @ 16 kHz */
        theta_e = esc_foc_wrap_2pi(theta_e + omega_e * dt);
        float s = sinf(theta_e);
        float c = cosf(theta_e);
        float ia_al = -iq_true * s;
        float ia_be =  iq_true * c;
        /* Voltage applied over [t_{k-1}, t_k] evaluated at midpoint theta_e - 0.5*w*dt (matches fast_step) */
        float th_mid = esc_foc_wrap_2pi(theta_e - 0.5f * omega_e * dt);
        float sm = sinf(th_mid), cm = cosf(th_mid);
        float vd    = -omega_e * ls_true * iq_true;
        float vq    =  rs_true * iq_true + omega_e * flux_true;
        float va    =  vd * cm - vq * sm;
        float vb    =  vd * sm + vq * cm;

        float n_a = 0.0f, n_b = 0.0f;
        if (noise_a > 0.0f) {
            rng = rng * 1664525u + 1013904223u;
            n_a = (((float)((int32_t)(rng >> 16) - 32768) / 32768.0f)) * noise_a;
            rng = rng * 1664525u + 1013904223u;
            n_b = (((float)((int32_t)(rng >> 16) - 32768) / 32768.0f)) * noise_a;
        }
        esc_foc_smo_update(&smo, va, vb, ia_al + n_a, ia_be + n_b, dt);
    }

    float phase_err_deg = fabsf(esc_foc_wrap_pi(smo.pll.theta_rad - theta_e)) * (180.0f / ESC_FOC_PI);
    float rpm_est       = esc_foc_smo_get_rpm(&smo);
    if (!smo.locked || phase_err_deg >= 8.0f || fabsf(rpm_est - true_rpm) >= 50.0f) {
        fprintf(stderr, "  SMO FAIL true_rpm=%.1f est_rpm=%.1f err_deg=%.2f lck=%d ratio=%.3f e_mag=%.3f w_lpf=%.1f\n",
                true_rpm, rpm_est, phase_err_deg, smo.locked, smo.bemf_ratio,
                hypotf(smo.e_hat_alpha, smo.e_hat_beta), smo.bemf_omega_lpf);
    }
    assert(smo.locked);
    assert(phase_err_deg < 8.0f);
    assert(fabsf(rpm_est - true_rpm) < 50.0f);
}

static void test_smo_convergence_robustness_and_edge_cases(void)
{
    /* 1. Nominal CW 2500 RPM & CCW -2500 RPM */
    run_smo_test(2500.0f, 1.0f, 1.0f, 0.0f);
    run_smo_test(-2500.0f, 1.0f, 1.0f, 0.0f);

    /* 2. Low-speed 800 RPM & High-speed 8500 RPM */
    run_smo_test(800.0f, 1.0f, 1.0f, 0.0f);
    run_smo_test(8500.0f, 1.0f, 1.0f, 0.0f);

    /* 3. +20% Rs & -20% Ls mismatch + real 35 mA INA240 sensor noise */
    run_smo_test(3000.0f, 1.20f, 0.80f, 0.035f);

    /* 4. Standstill (0 RPM, zero BEMF) MUST remain unlocked */
    esc_foc_smo_t smo;
    esc_foc_smo_init(&smo, 0.105f, 25e-6f, 0.000895f, 600.0f, 7u);
    for (int k = 0; k < 1600; ++k) {
        esc_foc_smo_update(&smo, 0.105f * 1.5f, 0.0f, 1.5f, 0.0f, 62.5e-6f);
    }
    assert(!smo.locked);

    /* 5. Boundary & error guards: NULL / NaN / dt<=0 must never crash or corrupt state */
    esc_foc_smo_init(NULL, 0.1f, 25e-6f, 0.001f, 600.0f, 7u);
    esc_foc_smo_reset(NULL, 0.0f, 0.0f, 0.0f, 0.0f);
    esc_foc_smo_update(NULL, 0.0f, 0.0f, 0.0f, 0.0f, 62.5e-6f);
    assert(esc_foc_smo_get_rpm(NULL) == 0.0f);
    esc_foc_smo_update(&smo, NAN, 0.0f, 0.0f, 0.0f, 62.5e-6f);
    esc_foc_smo_update(&smo, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    assert(isfinite(smo.i_hat_alpha) && isfinite(smo.e_hat_alpha) && isfinite(smo.pll.theta_rad));
}

int main(void)
{
    test_pll_tracks_cw_and_ccw_across_wraparound();
    test_ortega_flux_observer_convergence_and_robustness();
    test_smo_convergence_robustness_and_edge_cases();
    printf("PASS: test_esc_foc_observer (PLL + Ortega + SMO convergence, robustness & edge cases)\n");
    return 0;
}
