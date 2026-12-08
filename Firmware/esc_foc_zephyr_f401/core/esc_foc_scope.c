#include "esc_foc_scope.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "esc_foc_math.h"

#define SCOPE_THETA0_TIMEOUT_TICKS  3200u  /* 200 ms @ 16 kHz -> auto-trigger if rotor stopped */
#define SCOPE_STEP_TIMEOUT_TICKS    16000u /* 1.0 s @ 16 kHz -> auto-trigger if no step arrives */

/* Fast FPU-friendly saturating conversion (NaN -> 0, +/-Inf -> +/-32767/32768).
 * On Cortex-M4F uses hardware vcvt.s32.f32 (NaN->0, Inf->INT32_MIN/MAX) + 1-cycle SSAT #16! */
static inline int16_t sat_i16_fast(float v)
{
#if defined(__arm__) && defined(__ARM_ARCH_7EM__)
    float   vr = (v >= 0.0f) ? (v + 0.5f) : (v - 0.5f);
    int32_t iv = (int32_t)vr;
    int32_t out;
    __asm__("ssat %0, #16, %1" : "=r"(out) : "r"(iv));
    return (int16_t)out;
#else
    if (!(v == v)) { /* NaN check */
        return 0;
    }
    if (v >= 32767.0f) {
        return 32767;
    }
    if (v <= -32768.0f) {
        return -32768;
    }
    return (int16_t)((v >= 0.0f) ? (v + 0.5f) : (v - 0.5f));
#endif
}

static inline uint16_t sat_u16_fast(float v)
{
#if defined(__arm__) && defined(__ARM_ARCH_7EM__)
    if (!(v > 0.0f)) {
        return 0u;
    }
    int32_t iv = (int32_t)(v + 0.5f);
    int32_t out;
    __asm__("usat %0, #16, %1" : "=r"(out) : "r"(iv));
    return (uint16_t)out;
#else
    if (!(v > 0.0f)) { /* Also traps NaN and <= 0 in one compare */
        return 0u;
    }
    if (v >= 65535.0f) {
        return 65535u;
    }
    return (uint16_t)(v + 0.5f);
#endif
}

static inline int16_t div_round_pow2_to_i16(int32_t sum, uint8_t shift)
{
    int32_t half = 1 << (shift - 1u);
    int32_t q    = (sum >= 0) ? ((sum + half) >> shift) : -((-sum + half) >> shift);
    if (q > 32767) {
        return 32767;
    }
    if (q < -32768) {
        return -32768;
    }
    return (int16_t)q;
}

void esc_foc_scope_init(esc_foc_scope_t *sc)
{
    if (sc == NULL) {
        return;
    }
    memset(sc, 0, sizeof(*sc));
    sc->state      = ESC_SCOPE_IDLE;
    sc->decim      = 1u;
    sc->avg_target = 1u;
}

int esc_foc_scope_arm_avg(esc_foc_scope_t *sc, uint8_t decim, esc_scope_trig_t trig, uint8_t avg_cycles)
{
    if (sc == NULL || decim < 1u || decim > 16u || (unsigned)trig > (unsigned)ESC_SCOPE_TRIG_STEP) {
        return -1;
    }
    if (avg_cycles != 1u && avg_cycles != 2u && avg_cycles != 4u && avg_cycles != 8u) {
        return -1;
    }
    /* Coherent multi-cycle averaging requires phase-locked THETA0 trigger */
    if (avg_cycles > 1u && trig != ESC_SCOPE_TRIG_THETA0) {
        return -1;
    }

    sc->state            = ESC_SCOPE_IDLE; /* Pause ISR while reconfiguring */
    __asm__ volatile("" ::: "memory");
    sc->gen++;
    sc->decim            = decim;
    sc->decim_cnt        = 0u;
    sc->trig_mode        = trig;
    sc->avg_target       = avg_cycles;
    sc->avg_done         = 0u;
    sc->count            = 0u;
    sc->arm_ticks        = 0u;
    sc->prev_theta_cdeg  = 0u;
    sc->prev_theta_valid = false;
    sc->step_event       = false;
    __asm__ volatile("" ::: "memory");
    sc->state            = (trig == ESC_SCOPE_TRIG_IMMED) ? ESC_SCOPE_CAPTURING : ESC_SCOPE_ARMED;
    return 0;
}

int esc_foc_scope_arm(esc_foc_scope_t *sc, uint8_t decim, esc_scope_trig_t trig)
{
    return esc_foc_scope_arm_avg(sc, decim, trig, 1u);
}

void esc_foc_scope_notify_step(esc_foc_scope_t *sc)
{
    if (sc != NULL && sc->state == ESC_SCOPE_ARMED && sc->trig_mode == ESC_SCOPE_TRIG_STEP) {
        sc->step_event = true;
    }
}

void esc_foc_scope_push_isr(esc_foc_scope_t *sc,
                            float ia_a, float ib_a, float ic_a,
                            float id_a, float iq_a,
                            float vd_v, float vq_v,
                            float theta_rad, float vbus_v, float rpm)
{
    if (sc == NULL) {
        return;
    }
    esc_scope_state_t st = sc->state;
    if (st == ESC_SCOPE_IDLE || st == ESC_SCOPE_READY) {
        return;
    }

    /* Fast path: theta_rad from FOC is already in [0, 2*pi), avoiding floorf() in 99.99% of ticks */
    float th_wrap = theta_rad;
    if (!(th_wrap >= 0.0f && th_wrap < ESC_FOC_TWO_PI)) {
        th_wrap = esc_foc_wrap_2pi(isfinite(theta_rad) ? theta_rad : 0.0f);
    }
    uint16_t theta_cdeg = sat_u16_fast(th_wrap * (18000.0f / ESC_FOC_PI));
    if (theta_cdeg >= 36000u) {
        theta_cdeg = 0u;
    }

    if (st == ESC_SCOPE_ARMED) {
        sc->arm_ticks++;
        bool fire = false;
        if (sc->trig_mode == ESC_SCOPE_TRIG_THETA0) {
            if (sc->prev_theta_valid) {
                bool cw_cross  = (sc->prev_theta_cdeg > 30000u && theta_cdeg < 6000u);
                bool ccw_cross = (sc->prev_theta_cdeg < 6000u && theta_cdeg > 30000u);
                if (cw_cross || ccw_cross) {
                    fire = true;
                }
            }
            sc->prev_theta_cdeg  = theta_cdeg;
            sc->prev_theta_valid = true;
            if (sc->arm_ticks >= SCOPE_THETA0_TIMEOUT_TICKS) {
                fire = true;
            }
        } else if (sc->trig_mode == ESC_SCOPE_TRIG_STEP) {
            if (sc->step_event || sc->arm_ticks >= SCOPE_STEP_TIMEOUT_TICKS) {
                fire = true;
            }
        } else {
            fire = true;
        }
        if (!fire) {
            return;
        }
        sc->state     = ESC_SCOPE_CAPTURING;
        sc->decim_cnt = 0u;
    }

    /* Decimation: record on tick 0, decim, 2*decim, ... */
    if (sc->decim_cnt != 0u) {
        sc->decim_cnt++;
        if (sc->decim_cnt >= sc->decim) {
            sc->decim_cnt = 0u;
        }
        return;
    }
    if (sc->decim > 1u) {
        sc->decim_cnt = 1u;
    }

    uint16_t idx = sc->count;
    if (idx < ESC_FOC_SCOPE_LEN) {
        int16_t iu_ma = sat_i16_fast(ia_a * 1000.0f);
        int16_t iv_ma = sat_i16_fast(ib_a * 1000.0f);
        int16_t iw_ma = sat_i16_fast(ic_a * 1000.0f);
        int16_t id_ma = sat_i16_fast(id_a * 1000.0f);
        int16_t iq_ma = sat_i16_fast(iq_a * 1000.0f);

        esc_foc_scope_sample_t *s = &sc->buf[idx];
        if (sc->avg_target <= 1u) {
            s->iu_ma = iu_ma;
            s->iv_ma = iv_ma;
            s->iw_ma = iw_ma;
            s->id_ma = id_ma;
            s->iq_ma = iq_ma;
        } else {
            int32_t *a = sc->acc[idx];
            if (sc->avg_done == 0u) {
                a[0] = (int32_t)iu_ma;
                a[1] = (int32_t)iv_ma;
                a[2] = (int32_t)iw_ma;
                a[3] = (int32_t)id_ma;
                a[4] = (int32_t)iq_ma;
            } else {
                a[0] += (int32_t)iu_ma;
                a[1] += (int32_t)iv_ma;
                a[2] += (int32_t)iw_ma;
                a[3] += (int32_t)id_ma;
                a[4] += (int32_t)iq_ma;
            }
            if ((uint8_t)(sc->avg_done + 1u) >= sc->avg_target) {
                /* avg_target is validated strictly in {2, 4, 8} -> bitshift avoids 5x integer sdiv */
                uint8_t shift = (sc->avg_target == 8u) ? 3u : ((sc->avg_target == 4u) ? 2u : 1u);
                s->iu_ma = div_round_pow2_to_i16(a[0], shift);
                s->iv_ma = div_round_pow2_to_i16(a[1], shift);
                s->iw_ma = div_round_pow2_to_i16(a[2], shift);
                s->id_ma = div_round_pow2_to_i16(a[3], shift);
                s->iq_ma = div_round_pow2_to_i16(a[4], shift);
            }
        }
        s->vd_mv      = sat_i16_fast(vd_v * 1000.0f);
        s->vq_mv      = sat_i16_fast(vq_v * 1000.0f);
        s->theta_cdeg = theta_cdeg;
        s->vbus_mv    = sat_u16_fast(vbus_v * 1000.0f);
        s->rpm        = sat_i16_fast(rpm);

        idx++;
        sc->count = idx;
        if (idx >= ESC_FOC_SCOPE_LEN) {
            sc->avg_done++;
            if (sc->avg_done >= sc->avg_target) {
                __asm__ volatile("" ::: "memory");
                sc->state = ESC_SCOPE_READY;
            } else {
                /* Re-arm seamlessly for the next coherent THETA0-aligned electrical sweep */
                sc->count            = 0u;
                sc->arm_ticks        = 0u;
                sc->prev_theta_cdeg  = theta_cdeg;
                sc->prev_theta_valid = true;
                sc->state            = ESC_SCOPE_ARMED;
            }
        }
    }
}

bool esc_foc_scope_get(const esc_foc_scope_t *sc, uint16_t idx, esc_foc_scope_sample_t *out)
{
    if (sc == NULL || out == NULL || idx >= sc->count || sc->state != ESC_SCOPE_READY) {
        return false;
    }
    *out = sc->buf[idx];
    return true;
}

uint32_t esc_foc_scope_fs_hz(const esc_foc_scope_t *sc)
{
    if (sc == NULL || sc->decim == 0u) {
        return ESC_FOC_SCOPE_FS_HZ;
    }
    return ESC_FOC_SCOPE_FS_HZ / (uint32_t)sc->decim;
}
