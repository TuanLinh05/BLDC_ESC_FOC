#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "esc_foc_math.h"

static void test_angle_wrap_and_clamp(void)
{
    assert(fabsf(esc_foc_wrap_2pi(0.0f) - 0.0f) < 1e-6f);
    assert(fabsf(esc_foc_wrap_2pi(-0.5f) - (ESC_FOC_TWO_PI - 0.5f)) < 1e-5f);
    assert(fabsf(esc_foc_wrap_2pi(3.0f * ESC_FOC_TWO_PI + 1.2f) - 1.2f) < 1e-4f);
    assert(fabsf(esc_foc_wrap_pi(ESC_FOC_PI + 0.3f) - (-ESC_FOC_PI + 0.3f)) < 1e-5f);
    assert(fabsf(esc_foc_wrap_pi(-ESC_FOC_PI - 0.3f) - (ESC_FOC_PI - 0.3f)) < 1e-5f);

    /* NaN & Inf guards */
    float nan_v = 0.0f / 0.0f;
    assert(esc_foc_clampf(nan_v, -1.0f, 1.0f) == -1.0f);
    assert(esc_foc_wrap_2pi(nan_v) == 0.0f);
}

static void test_fast_sincos_accuracy(void)
{
    float max_sin_err = 0.0f;
    float max_cos_err = 0.0f;
    for (int i = -5000; i <= 5000; ++i) {
        float ang = (float)i * 0.0023f;
        float s = 0.0f, c = 0.0f;
        esc_foc_sincos(ang, &s, &c);
        float es = fabsf(s - sinf(ang));
        float ec = fabsf(c - cosf(ang));
        if (es > max_sin_err) max_sin_err = es;
        if (ec > max_cos_err) max_cos_err = ec;
        assert(fabsf(s * s + c * c - 1.0f) < 2e-4f);
    }
    assert(max_sin_err < 1.0e-4f);
    assert(max_cos_err < 1.0e-4f);

    /* Verify fast single-precision atan2f accuracy across all 4 quadrants & axes (< 5e-5 rad) */
    float max_atan_err = 0.0f;
    for (int i = 0; i < 3600; ++i) {
        float ang = -ESC_FOC_PI + (float)i * (ESC_FOC_TWO_PI / 3600.0f);
        float y = sinf(ang), x = cosf(ang);
        float got = esc_foc_fast_atan2f(y, x);
        float ref = atan2f(y, x);
        float err = fabsf(esc_foc_wrap_pi(got - ref));
        if (err > max_atan_err) max_atan_err = err;
    }
    assert(max_atan_err < 5.0e-5f);
    assert(esc_foc_fast_atan2f(0.0f, 0.0f) == 0.0f);
    assert(fabsf(esc_foc_fast_atan2f(1.0f, 0.0f) - ESC_FOC_HALF_PI) < 1e-5f);
    assert(fabsf(esc_foc_fast_atan2f(-1.0f, 0.0f) + ESC_FOC_HALF_PI) < 1e-5f);
    assert(fabsf(esc_foc_fast_atan2f(0.0f, -1.0f) - ESC_FOC_PI) < 1e-5f);
}

static void test_clarke_park_roundtrip_and_cm_rejection(void)
{
    for (int k = 0; k < 36; ++k) {
        float theta = (float)k * (ESC_FOC_TWO_PI / 36.0f);
        float ia = 3.0f * cosf(theta);
        float ib = 3.0f * cosf(theta - ESC_FOC_TWO_PI / 3.0f);
        float ic = 3.0f * cosf(theta + ESC_FOC_TWO_PI / 3.0f);

        float a1 = 0.0f, b1 = 0.0f, a2 = 0.0f, b2 = 0.0f;
        esc_foc_clarke(ia, ib, ic, &a1, &b1);
        /* Inject +0.75 A common-mode ADC offset on all 3 shunts -> MUST cancel 100%! */
        esc_foc_clarke(ia + 0.75f, ib + 0.75f, ic + 0.75f, &a2, &b2);
        assert(fabsf(a1 - a2) < 1e-5f);
        assert(fabsf(b1 - b2) < 1e-5f);
        assert(fabsf(a1 - ia) < 1e-5f);

        /* Park aligned with current vector -> Id = 3.0 A, Iq = 0.0 A */
        float s = 0.0f, c = 0.0f;
        esc_foc_sincos(theta, &s, &c);
        float id = 0.0f, iq = 0.0f;
        esc_foc_park(a1, b1, s, c, &id, &iq);
        assert(fabsf(id - 3.0f) < 2e-3f);
        assert(fabsf(iq) < 2e-3f);

        /* Inverse Park restores (alpha, beta) */
        float ra = 0.0f, rb = 0.0f;
        esc_foc_inv_park(id, iq, s, c, &ra, &rb);
        assert(fabsf(ra - a1) < 2e-3f);
        assert(fabsf(rb - b1) < 2e-3f);
    }
}

static void test_voltage_limiter_svpwm_and_deadtime(void)
{
    /* Circle limiter preserves angle under saturation */
    float vd = 6.0f, vq = 8.0f; /* mag = 10.0 */
    assert(esc_foc_limit_voltage(&vd, &vq, 5.0f));
    assert(fabsf(vd - 3.0f) < 1e-5f && fabsf(vq - 4.0f) < 1e-5f);
    assert(!esc_foc_limit_voltage(&vd, &vq, 6.0f));

    /* SVPWM zero vector -> 0.5, 0.5, 0.5 */
    float da = 0.0f, db = 0.0f, dc = 0.0f;
    esc_foc_svpwm(0.0f, 0.0f, 12.0f, 0.03f, 0.97f, &da, &db, &dc);
    assert(fabsf(da - 0.5f) < 1e-5f && fabsf(db - 0.5f) < 1e-5f && fabsf(dc - 0.5f) < 1e-5f);

    /* SVPWM full linear modulation up to 0.95 * V_bus / sqrt(3) (+15.47% over sine PWM!):
     * Line-to-line voltages (da-db)*Vbus MUST match (va-vb) exactly across all 360 deg! */
    const float vbus = 12.0f;
    const float vmag = 0.94f * vbus * ESC_FOC_INV_SQRT3; /* ~6.51 V > 6.0 V sine limit! */
    for (int k = 0; k < 72; ++k) {
        float th = (float)k * (ESC_FOC_TWO_PI / 72.0f);
        float va = vmag * cosf(th);
        float vb = vmag * sinf(th);
        esc_foc_svpwm(va, vb, vbus, 0.02f, 0.98f, &da, &db, &dc);
        assert(da >= 0.02f && da <= 0.98f);
        assert(db >= 0.02f && db <= 0.98f);
        assert(dc >= 0.02f && dc <= 0.98f);
        /* Verify exact line-to-line voltage reproduction */
        float v_ph_a = va;
        float v_ph_b = -0.5f * va + ESC_FOC_SQRT3_OVER_2 * vb;
        float v_ph_c = -0.5f * va - ESC_FOC_SQRT3_OVER_2 * vb;
        assert(fabsf((da - db) * vbus - (v_ph_a - v_ph_b)) < 1e-3f);
        assert(fabsf((db - dc) * vbus - (v_ph_b - v_ph_c)) < 1e-3f);
    }

    /* SVPWM Overmodulation Region 1/2: minimum-phase-error projection onto hexagon boundary */
    const float v_ovm = 1.04f * vbus * ESC_FOC_INV_SQRT3;
    for (int k = 0; k < 72; ++k) {
        float th = (float)k * (ESC_FOC_TWO_PI / 72.0f);
        float va = v_ovm * cosf(th);
        float vb = v_ovm * sinf(th);
        esc_foc_svpwm(va, vb, vbus, 0.05f, 0.95f, &da, &db, &dc);
        assert(da >= 0.05f - 1e-6f && da <= 0.95f + 1e-6f);
        assert(db >= 0.05f - 1e-6f && db <= 0.95f + 1e-6f);
        assert(dc >= 0.05f - 1e-6f && dc <= 0.95f + 1e-6f);
        float vr_a = 0.0f, vr_b = 0.0f;
        esc_foc_clarke(da * vbus, db * vbus, dc * vbus, &vr_a, &vr_b);
        float ph_err = fabsf(esc_foc_wrap_pi(atan2f(vr_b, vr_a) - th));
        assert(ph_err < 1.0e-3f); /* Exact 0-deg phase preservation on hexagon boundary! */
    }

    /* Dead-time compensation smooth linear ramp & clamp */
    assert(fabsf(esc_foc_deadtime_comp(0.0f, 12.0f, 0.02f, 0.25f)) < 1e-6f);
    assert(fabsf(esc_foc_deadtime_comp(0.125f, 12.0f, 0.02f, 0.25f) - 0.12f) < 1e-5f);
    assert(fabsf(esc_foc_deadtime_comp(2.0f, 12.0f, 0.02f, 0.25f) - 0.24f) < 1e-5f);
    assert(fabsf(esc_foc_deadtime_comp(-2.0f, 12.0f, 0.02f, 0.25f) + 0.24f) < 1e-5f);
}

int main(void)
{
    test_angle_wrap_and_clamp();
    test_fast_sincos_accuracy();
    test_clarke_park_roundtrip_and_cm_rejection();
    test_voltage_limiter_svpwm_and_deadtime();
    printf("PASS: test_esc_foc_math (4 suites: LUT sincos, Clarke/Park, SVPWM, Dead-time)\n");
    return 0;
}
