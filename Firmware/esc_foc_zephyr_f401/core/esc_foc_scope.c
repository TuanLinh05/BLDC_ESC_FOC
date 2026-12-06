#include "esc_foc_scope.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "esc_foc_math.h"

#define SCOPE_THETA0_TIMEOUT_TICKS  3200u  /* 200 ms @ 16 kHz -> auto-trigger if rotor stopped */
#define SCOPE_STEP_TIMEOUT_TICKS    16000u /* 1.0 s @ 16 kHz -> auto-trigger if no step arrives */

static int16_t sat_i16(float v)
{
    if (isnan(v)) {
        return 0;
    }
    if (v >= 32767.0f) {
        return 32767;
    }
    if (v <= -32768.0f) {
        return -32768;
    }
    return (int16_t)((v >= 0.0f) ? (v + 0.5f) : (v - 0.5f));
}

static uint16_t sat_u16(float v)
{
    if (isnan(v) || v <= 0.0f) {
        return 0u;
    }
    if (v >= 65535.0f) {
        return 65535u;
    }
    return (uint16_t)(v + 0.5f);
}

void esc_foc_scope_init(esc_foc_scope_t *sc)
{
    if (sc == NULL) {
        return;
    }
    memset(sc, 0, sizeof(*sc));
    sc->state = ESC_SCOPE_IDLE;
    sc->decim = 1u;
}

int esc_foc_scope_arm(esc_foc_scope_t *sc, uint8_t decim, esc_scope_trig_t trig)
{
    if (sc == NULL || decim < 1u || decim > 16u || (unsigned)trig > (unsigned)ESC_SCOPE_TRIG_STEP) {
        return -1;
    }
    sc->state            = ESC_SCOPE_IDLE; /* Pause ISR while reconfiguring */
    sc->decim            = decim;
    sc->decim_cnt        = 0u;
    sc->trig_mode        = trig;
    sc->count            = 0u;
    sc->arm_ticks        = 0u;
    sc->prev_theta_cdeg  = 0u;
    sc->prev_theta_valid = false;
    sc->step_event       = false;
    sc->state            = (trig == ESC_SCOPE_TRIG_IMMED) ? ESC_SCOPE_CAPTURING : ESC_SCOPE_ARMED;
    return 0;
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

    float    th_wrap    = esc_foc_wrap_2pi(isfinite(theta_rad) ? theta_rad : 0.0f);
    uint16_t theta_cdeg = sat_u16(th_wrap * (18000.0f / ESC_FOC_PI));
    if (theta_cdeg >= 36000u) {
        theta_cdeg = 0u;
    }

    if (st == ESC_SCOPE_ARMED) {
        sc->arm_ticks++;
        bool fire = false;
        if (sc->trig_mode == ESC_SCOPE_TRIG_THETA0) {
            if (sc->prev_theta_valid) {
                /* Rising CW crossing (300..360 -> 0..60) OR falling CCW crossing (0..60 -> 300..360) */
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

    if (sc->count < ESC_FOC_SCOPE_LEN) {
        esc_foc_scope_sample_t *s = &sc->buf[sc->count];
        s->iu_ma      = sat_i16(ia_a * 1000.0f);
        s->iv_ma      = sat_i16(ib_a * 1000.0f);
        s->iw_ma      = sat_i16(ic_a * 1000.0f);
        s->id_ma      = sat_i16(id_a * 1000.0f);
        s->iq_ma      = sat_i16(iq_a * 1000.0f);
        s->vd_mv      = sat_i16(vd_v * 1000.0f);
        s->vq_mv      = sat_i16(vq_v * 1000.0f);
        s->theta_cdeg = theta_cdeg;
        s->vbus_mv    = sat_u16(vbus_v * 1000.0f);
        s->rpm        = sat_i16(rpm);
        sc->count++;
        if (sc->count >= ESC_FOC_SCOPE_LEN) {
            sc->state = ESC_SCOPE_READY;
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
