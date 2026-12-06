#include "esc_foc_math.h"

#include <math.h>
#include <stddef.h>

/* 256-entry single-precision sine LUT (1 full electrical revolution) for deterministic
 * ~18-cycle sin/cos execution inside 20 kHz Cortex-M4F FOC ISR. */
#define FOC_LUT_BITS 8u
#define FOC_LUT_SIZE (1u << FOC_LUT_BITS)
#define FOC_LUT_MASK (FOC_LUT_SIZE - 1u)

static const float k_sin_lut[FOC_LUT_SIZE] = {
     0.0000000f,  0.0245412f,  0.0490677f,  0.0735646f,  0.0980171f,  0.1224107f,  0.1467305f,  0.1709619f,
     0.1950903f,  0.2191012f,  0.2429802f,  0.2667128f,  0.2902847f,  0.3136817f,  0.3368899f,  0.3598950f,
     0.3826834f,  0.4052413f,  0.4275551f,  0.4496113f,  0.4713967f,  0.4928982f,  0.5141027f,  0.5349976f,
     0.5555702f,  0.5758082f,  0.5956993f,  0.6152316f,  0.6343933f,  0.6531728f,  0.6715590f,  0.6895405f,
     0.7071068f,  0.7242471f,  0.7409511f,  0.7572088f,  0.7730105f,  0.7883464f,  0.8032075f,  0.8175848f,
     0.8314696f,  0.8448536f,  0.8577286f,  0.8700870f,  0.8819213f,  0.8932243f,  0.9039893f,  0.9142098f,
     0.9238795f,  0.9329928f,  0.9415441f,  0.9495282f,  0.9569403f,  0.9637761f,  0.9700313f,  0.9757021f,
     0.9807853f,  0.9852776f,  0.9891765f,  0.9924795f,  0.9951847f,  0.9972905f,  0.9987955f,  0.9996988f,
     1.0000000f,  0.9996988f,  0.9987955f,  0.9972905f,  0.9951847f,  0.9924795f,  0.9891765f,  0.9852776f,
     0.9807853f,  0.9757021f,  0.9700313f,  0.9637761f,  0.9569403f,  0.9495282f,  0.9415441f,  0.9329928f,
     0.9238795f,  0.9142098f,  0.9039893f,  0.8932243f,  0.8819213f,  0.8700870f,  0.8577286f,  0.8448536f,
     0.8314696f,  0.8175848f,  0.8032075f,  0.7883464f,  0.7730105f,  0.7572088f,  0.7409511f,  0.7242471f,
     0.7071068f,  0.6895405f,  0.6715590f,  0.6531728f,  0.6343933f,  0.6152316f,  0.5956993f,  0.5758082f,
     0.5555702f,  0.5349976f,  0.5141027f,  0.4928982f,  0.4713967f,  0.4496113f,  0.4275551f,  0.4052413f,
     0.3826834f,  0.3598950f,  0.3368899f,  0.3136817f,  0.2902847f,  0.2667128f,  0.2429802f,  0.2191012f,
     0.1950903f,  0.1709619f,  0.1467305f,  0.1224107f,  0.0980171f,  0.0735646f,  0.0490677f,  0.0245412f,
     0.0000000f, -0.0245412f, -0.0490677f, -0.0735646f, -0.0980171f, -0.1224107f, -0.1467305f, -0.1709619f,
    -0.1950903f, -0.2191012f, -0.2429802f, -0.2667128f, -0.2902847f, -0.3136817f, -0.3368899f, -0.3598950f,
    -0.3826834f, -0.4052413f, -0.4275551f, -0.4496113f, -0.4713967f, -0.4928982f, -0.5141027f, -0.5349976f,
    -0.5555702f, -0.5758082f, -0.5956993f, -0.6152316f, -0.6343933f, -0.6531728f, -0.6715590f, -0.6895405f,
    -0.7071068f, -0.7242471f, -0.7409511f, -0.7572088f, -0.7730105f, -0.7883464f, -0.8032075f, -0.8175848f,
    -0.8314696f, -0.8448536f, -0.8577286f, -0.8700870f, -0.8819213f, -0.8932243f, -0.9039893f, -0.9142098f,
    -0.9238795f, -0.9329928f, -0.9415441f, -0.9495282f, -0.9569403f, -0.9637761f, -0.9700313f, -0.9757021f,
    -0.9807853f, -0.9852776f, -0.9891765f, -0.9924795f, -0.9951847f, -0.9972905f, -0.9987955f, -0.9996988f,
    -1.0000000f, -0.9996988f, -0.9987955f, -0.9972905f, -0.9951847f, -0.9924795f, -0.9891765f, -0.9852776f,
    -0.9807853f, -0.9757021f, -0.9700313f, -0.9637761f, -0.9569403f, -0.9495282f, -0.9415441f, -0.9329928f,
    -0.9238795f, -0.9142098f, -0.9039893f, -0.8932243f, -0.8819213f, -0.8700870f, -0.8577286f, -0.8448536f,
    -0.8314696f, -0.8175848f, -0.8032075f, -0.7883464f, -0.7730105f, -0.7572088f, -0.7409511f, -0.7242471f,
    -0.7071068f, -0.6895405f, -0.6715590f, -0.6531728f, -0.6343933f, -0.6152316f, -0.5956993f, -0.5758082f,
    -0.5555702f, -0.5349976f, -0.5141027f, -0.4928982f, -0.4713967f, -0.4496113f, -0.4275551f, -0.4052413f,
    -0.3826834f, -0.3598950f, -0.3368899f, -0.3136817f, -0.2902847f, -0.2667128f, -0.2429802f, -0.2191012f,
    -0.1950903f, -0.1709619f, -0.1467305f, -0.1224107f, -0.0980171f, -0.0735646f, -0.0490677f, -0.0245412f,
};

float esc_foc_clampf(float x, float lo, float hi)
{
    if (!(x >= lo)) { /* Also traps NaN cleanly */
        return lo;
    }
    if (x > hi) {
        return hi;
    }
    return x;
}

float esc_foc_wrap_2pi(float angle_rad)
{
    if (!isfinite(angle_rad)) {
        return 0.0f;
    }
    float turns = floorf(angle_rad * (1.0f / ESC_FOC_TWO_PI));
    float w     = angle_rad - turns * ESC_FOC_TWO_PI;
    if (w < 0.0f || w >= ESC_FOC_TWO_PI) {
        w = 0.0f;
    }
    return w;
}

float esc_foc_wrap_pi(float angle_rad)
{
    float w = esc_foc_wrap_2pi(angle_rad + ESC_FOC_PI);
    return w - ESC_FOC_PI;
}

void esc_foc_sincos(float angle_rad, float *out_sin, float *out_cos)
{
    float wrapped = esc_foc_wrap_2pi(angle_rad);
    float pos     = wrapped * ((float)FOC_LUT_SIZE / ESC_FOC_TWO_PI);
    uint32_t idx0 = (uint32_t)pos & FOC_LUT_MASK;
    uint32_t idx1 = (idx0 + 1u) & FOC_LUT_MASK;
    float frac    = pos - (float)((uint32_t)pos);

    if (out_sin != NULL) {
        float s0 = k_sin_lut[idx0];
        float s1 = k_sin_lut[idx1];
        *out_sin = s0 + frac * (s1 - s0);
    }
    if (out_cos != NULL) {
        uint32_t cidx0 = (idx0 + (FOC_LUT_SIZE / 4u)) & FOC_LUT_MASK;
        uint32_t cidx1 = (cidx0 + 1u) & FOC_LUT_MASK;
        float c0       = k_sin_lut[cidx0];
        float c1       = k_sin_lut[cidx1];
        *out_cos       = c0 + frac * (c1 - c0);
    }
}

void esc_foc_clarke(float ia, float ib, float ic, float *i_alpha, float *i_beta)
{
    if (i_alpha != NULL) {
        /* 3-shunt zero-sequence rejecting Clarke: (2*ia - ib - ic) / 3 */
        *i_alpha = (2.0f * ia - ib - ic) * (1.0f / 3.0f);
    }
    if (i_beta != NULL) {
        *i_beta = (ib - ic) * ESC_FOC_INV_SQRT3;
    }
}

void esc_foc_park(float i_alpha, float i_beta, float sin_t, float cos_t,
                  float *i_d, float *i_q)
{
    if (i_d != NULL) {
        *i_d = i_alpha * cos_t + i_beta * sin_t;
    }
    if (i_q != NULL) {
        *i_q = -i_alpha * sin_t + i_beta * cos_t;
    }
}

void esc_foc_inv_park(float v_d, float v_q, float sin_t, float cos_t,
                      float *v_alpha, float *v_beta)
{
    if (v_alpha != NULL) {
        *v_alpha = v_d * cos_t - v_q * sin_t;
    }
    if (v_beta != NULL) {
        *v_beta = v_d * sin_t + v_q * cos_t;
    }
}

bool esc_foc_limit_voltage(float *v_d, float *v_q, float v_max)
{
    if (v_d == NULL || v_q == NULL || v_max <= 0.0f) {
        if (v_d != NULL) {
            *v_d = 0.0f;
        }
        if (v_q != NULL) {
            *v_q = 0.0f;
        }
        return true;
    }
    float vd    = *v_d;
    float vq    = *v_q;
    if (!isfinite(vd) || !isfinite(vq) || !isfinite(v_max)) {
        *v_d = 0.0f;
        *v_q = 0.0f;
        return true;
    }
    float mag2  = vd * vd + vq * vq;
    float vmax2 = v_max * v_max;
    if (mag2 > vmax2 && mag2 > 1e-12f) {
        float scale = v_max / sqrtf(mag2);
        *v_d        = vd * scale;
        *v_q        = vq * scale;
        return true;
    }
    return false;
}

void esc_foc_svpwm(float v_alpha, float v_beta, float v_bus,
                   float duty_min, float duty_max,
                   float *da, float *db, float *dc)
{
    if (da == NULL || db == NULL || dc == NULL) {
        return;
    }
    if (v_bus < 1.0f || !isfinite(v_alpha) || !isfinite(v_beta) || !isfinite(v_bus)) {
        *da = 0.5f;
        *db = 0.5f;
        *dc = 0.5f;
        return;
    }

    float va = v_alpha;
    float vb = -0.5f * v_alpha + ESC_FOC_SQRT3_OVER_2 * v_beta;
    float vc = -0.5f * v_alpha - ESC_FOC_SQRT3_OVER_2 * v_beta;

    float v_max = va;
    float v_min = va;
    if (vb > v_max) {
        v_max = vb;
    }
    if (vc > v_max) {
        v_max = vc;
    }
    if (vb < v_min) {
        v_min = vb;
    }
    if (vc < v_min) {
        v_min = vc;
    }

    /* Minimum-phase-error SVPWM Overmodulation projection onto exact hexagon boundary */
    float span       = v_max - v_min;
    float v_span_max = (duty_max - duty_min) * v_bus;
    if (span > v_span_max && span > 1e-6f && v_span_max > 0.0f) {
        float scale = v_span_max / span;
        va    *= scale;
        vb    *= scale;
        vc    *= scale;
        v_max *= scale;
        v_min *= scale;
    }

    float v_mid  = 0.5f * (duty_min + duty_max) * v_bus;
    float v_zero = v_mid - 0.5f * (v_max + v_min);
    float inv_vb = 1.0f / v_bus;

    *da = esc_foc_clampf((va + v_zero) * inv_vb, duty_min, duty_max);
    *db = esc_foc_clampf((vb + v_zero) * inv_vb, duty_min, duty_max);
    *dc = esc_foc_clampf((vc + v_zero) * inv_vb, duty_min, duty_max);
}

float esc_foc_deadtime_comp(float i_phase_a, float v_bus_v, float dt_frac, float i_thresh_a)
{
    if (v_bus_v <= 0.0f || dt_frac <= 0.0f) {
        return 0.0f;
    }
    float v_dt = dt_frac * v_bus_v;
    if (i_thresh_a <= 1e-4f) {
        return (i_phase_a >= 0.0f) ? v_dt : -v_dt;
    }
    float ratio = esc_foc_clampf(i_phase_a / i_thresh_a, -1.0f, 1.0f);
    return ratio * v_dt;
}
