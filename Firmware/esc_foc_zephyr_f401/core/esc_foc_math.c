#include "esc_foc_math.h"

#include <math.h>
#include <stddef.h>

/* 256+65-entry single-precision sine LUT placed in 0-wait-state SRAM (.data, NOT Flash .rodata!)
 * so 16 kHz FOC sin/cos lookups NEVER thrash STM32F401's 128-byte Flash ART D-Cache!
 * Extra 65 entries [256..320] allow direct s1=lut[idx+1], c0=lut[idx+64], c1=lut[idx+65] with 0 masks. */
#define FOC_LUT_BITS 8u
#define FOC_LUT_SIZE (1u << FOC_LUT_BITS)
#define FOC_LUT_MASK (FOC_LUT_SIZE - 1u)

/* Non-static, non-const so GCC keeps it in 0-wait-state SRAM (.data) rather than Flash .rodata */
float g_esc_foc_sin_lut[FOC_LUT_SIZE + (FOC_LUT_SIZE / 4u) + 1u] = {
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
    /* Quarter-wave extension [256..320] for mask-free cosine & linear interpolation */
     0.0000000f,  0.0245412f,  0.0490677f,  0.0735646f,  0.0980171f,  0.1224107f,  0.1467305f,  0.1709619f,
     0.1950903f,  0.2191012f,  0.2429802f,  0.2667128f,  0.2902847f,  0.3136817f,  0.3368899f,  0.3598950f,
     0.3826834f,  0.4052413f,  0.4275551f,  0.4496113f,  0.4713967f,  0.4928982f,  0.5141027f,  0.5349976f,
     0.5555702f,  0.5758082f,  0.5956993f,  0.6152316f,  0.6343933f,  0.6531728f,  0.6715590f,  0.6895405f,
     0.7071068f,  0.7242471f,  0.7409511f,  0.7572088f,  0.7730105f,  0.7883464f,  0.8032075f,  0.8175848f,
     0.8314696f,  0.8448536f,  0.8577286f,  0.8700870f,  0.8819213f,  0.8932243f,  0.9039893f,  0.9142098f,
     0.9238795f,  0.9329928f,  0.9415441f,  0.9495282f,  0.9569403f,  0.9637761f,  0.9700313f,  0.9757021f,
     0.9807853f,  0.9852776f,  0.9891765f,  0.9924795f,  0.9951847f,  0.9972905f,  0.9987955f,  0.9996988f,
     1.0000000f,
};

float esc_foc_wrap_2pi_slow(float angle_rad)
{
    if (!isfinite(angle_rad) || fabsf(angle_rad) > 1.0e7f) {
        return 0.0f;
    }
    float   q = angle_rad * (1.0f / ESC_FOC_TWO_PI);
    int32_t k = (int32_t)q;
    if ((float)k > q) {
        k--;
    }
    float w = angle_rad - (float)k * ESC_FOC_TWO_PI;
    if (w < 0.0f || w >= ESC_FOC_TWO_PI) {
        w = 0.0f;
    }
    return w;
}

float esc_foc_fast_atan2f(float y, float x)
{
    if (!(x == x) || !(y == y)) { /* NaN guard */
        return 0.0f;
    }
    float ax   = fabsf(x);
    float ay   = fabsf(y);
    bool  swap = (ay > ax);
    float den  = swap ? ay : ax;
    if (den == 0.0f) {
        return 0.0f;
    }
    float num = swap ? ax : ay;

    /* Single hardware vdiv.f32 + degree-9 minimax polynomial (err < 1.5e-5 rad) */
    float r  = num / den;
    float r2 = r * r;
    float a  = (((0.0208351f * r2 - 0.0851330f) * r2 + 0.1801410f) * r2 - 0.3302995f) * r2 + 0.9998660f;
    a       *= r;
    if (swap) {
        a = ESC_FOC_HALF_PI - a;
    }
    if (x < 0.0f) {
        a = ESC_FOC_PI - a;
    }
    return (y < 0.0f) ? -a : a;
}

void esc_foc_sincos(float angle_rad, float *out_sin, float *out_cos)
{
    float    wrapped = esc_foc_wrap_2pi(angle_rad);
    float    pos     = wrapped * ((float)FOC_LUT_SIZE / ESC_FOC_TWO_PI);
    uint32_t idx     = (uint32_t)pos & FOC_LUT_MASK;
    float    frac    = pos - (float)((uint32_t)pos);

    if (out_sin != NULL) {
        float s0 = g_esc_foc_sin_lut[idx];
        *out_sin = s0 + frac * (g_esc_foc_sin_lut[idx + 1u] - s0);
    }
    if (out_cos != NULL) {
        float c0 = g_esc_foc_sin_lut[idx + (FOC_LUT_SIZE / 4u)];
        *out_cos = c0 + frac * (g_esc_foc_sin_lut[idx + (FOC_LUT_SIZE / 4u) + 1u] - c0);
    }
}

void esc_foc_svpwm(float v_alpha, float v_beta, float v_bus,
                   float duty_min, float duty_max,
                   float *da, float *db, float *dc)
{
    if (da == NULL || db == NULL || dc == NULL) {
        return;
    }
    if (v_bus < 1.0f || !isfinite(v_alpha + v_beta + v_bus)) {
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
