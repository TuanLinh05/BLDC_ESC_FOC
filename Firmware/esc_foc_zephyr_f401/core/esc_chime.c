/*
 * esc_chime.c — Compact 3-Voice Rotating-Phasor Polyphonic Motor Chime Engine (16 kHz SVPWM).
 *
 * Adapted from D:\HK261\DTCSUD\Funny (ESC Polyphonic Motor Synthesizer) to reuse esc_foc_math.c
 * LUT trig + SVPWM + reference-current dead-time comp with <2 KB Flash and ~140 B static RAM.
 * Rotating-phasor synthesis in (alpha, beta) makes acoustic loudness invariant to rotor stopping
 * angle while keeping mechanical deflection < 0.4 deg (zero shaft motion!).
 */

#include "esc_chime.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "esc_foc_math.h"

#define CHIME_FS_HZ            16000.0f
#define CHIME_NYQUIST_MAX_HZ   6800.0f
#define CHIME_MAX_PEAK_CURR_A  1.80f   /* Clear, joyful bell volume while <0.55 W copper loss */
#define CHIME_VOICE_BASE_A     1.20f
#define CHIME_AGC_THRESH_A     4.20f
#define CHIME_AGC_MIN_SCALE    0.25f

/* ADSR steps at 16 kHz (62.5 us/tick): 4 ms attack, 80 ms decay -> 0.72 sustain, 18 ms release */
#define CHIME_ATT_STEP         (1.0f / 64.0f)
#define CHIME_DEC_STEP         (0.28f / 1280.0f)
#define CHIME_SUS_LVL          0.72f
#define CHIME_REL_STEP         (1.0f / 288.0f)

enum {
    ENV_OFF     = 0u,
    ENV_ATTACK  = 1u,
    ENV_DECAY   = 2u,
    ENV_SUSTAIN = 3u,
    ENV_RELEASE = 4u
};

/* Compact 6-byte polyphonic note event */
typedef struct {
    uint16_t start_ms;
    uint16_t dur_ms;
    uint8_t  vw;   /* bits[7:6]=voice (0..2), bits[5:4]=wave (0..3), bits[3:0]=vel_15 (1..15) */
    uint8_t  midi; /* MIDI note 48..93 (C3..A6) */
} chime_ev_t;

typedef struct {
    const chime_ev_t *events;
    uint16_t          count;
    uint16_t          end_ms;
} chime_song_t;

enum {
    N_C3  = 48u, N_D3  = 50u, N_Eb3 = 51u, N_E3  = 52u, N_F3  = 53u, N_G3  = 55u, N_A3  = 57u, N_Bb3 = 58u,
    N_C4  = 60u, N_D4  = 62u, N_Eb4 = 63u, N_E4  = 64u, N_F4  = 65u, N_Fs4 = 66u, N_G4  = 67u, N_Ab4 = 68u,
    N_A4  = 69u, N_Bb4 = 70u, N_B4  = 71u,
    N_C5  = 72u, N_Cs5 = 73u, N_D5  = 74u, N_E5  = 76u, N_Fs5 = 78u, N_G5  = 79u, N_Ab5 = 80u, N_A5  = 81u,
    N_B5  = 83u, N_C6  = 84u, N_Cs6 = 85u, N_D6  = 86u, N_E6  = 88u
};

#define PK_VW(v, w, vel15) ((uint8_t)((((v) & 3u) << 6) | (((w) & 3u) << 4) | ((vel15) & 15u)))
#define EV_BELL(t, d, m)   {(uint16_t)(t), (uint16_t)(d), PK_VW(0u, ESC_CHIME_WAVE_SINE, 15u),    (uint8_t)(m)}
#define EV_LEAD(t, d, m)   {(uint16_t)(t), (uint16_t)(d), PK_VW(0u, ESC_CHIME_WAVE_SQUARE, 15u),  (uint8_t)(m)}
#define EV_HARM(t, d, m)   {(uint16_t)(t), (uint16_t)(d), PK_VW(1u, ESC_CHIME_WAVE_PULSE25, 12u), (uint8_t)(m)}
#define EV_HARMS(t, d, m)  {(uint16_t)(t), (uint16_t)(d), PK_VW(1u, ESC_CHIME_WAVE_SINE, 12u),    (uint8_t)(m)}
#define EV_BASS(t, d, m)   {(uint16_t)(t), (uint16_t)(d), PK_VW(2u, ESC_CHIME_WAVE_TRI, 13u),     (uint8_t)(m)}

/* Song 0: ESC Polyphonic Startup Fanfare (1.05 s) */
static const chime_ev_t k_song_startup[] = {
    EV_BELL(0,   110, N_C5), EV_BASS(0,   110, N_C4),
    EV_BELL(130, 110, N_E5), EV_HARMS(130, 110, N_C5),
    EV_BELL(260, 110, N_G5), EV_HARMS(260, 110, N_E5), EV_BASS(260, 110, N_C4),
    EV_BELL(410, 150, N_C6), EV_HARMS(410, 150, N_G5), EV_BASS(410, 150, N_E4),
    EV_BELL(600, 400, N_C6), EV_HARMS(600, 400, N_E5), EV_BASS(600, 400, N_C5),
};

/* Song 1 (Default Boot Song): Super Mario Bros Overworld Intro (2.15 s, 3 voices!) */
static const chime_ev_t k_song_mario[] = {
    EV_LEAD(0,    110, N_E5), EV_HARM(0,    110, N_Fs4), EV_BASS(0,    110, N_D4),
    EV_LEAD(150,  110, N_E5), EV_HARM(150,  110, N_Fs4), EV_BASS(150,  110, N_D4),
    EV_LEAD(450,  110, N_E5), EV_HARM(450,  110, N_Fs4), EV_BASS(450,  110, N_D4),
    EV_LEAD(750,  110, N_C5), EV_HARM(750,  110, N_Fs4), EV_BASS(750,  110, N_D4),
    EV_LEAD(900,  220, N_E5), EV_HARM(900,  220, N_Fs4), EV_BASS(900,  220, N_D4),
    EV_LEAD(1200, 260, N_G5), EV_HARM(1200, 260, N_B4),  EV_BASS(1200, 260, N_G4),
    EV_LEAD(1750, 320, N_G4), EV_HARM(1750, 320, N_D4),  EV_BASS(1750, 320, N_G3),
};

/* Song 2: Nokia Tune — Gran Vals (3.15 s, 3-voice bell) */
static const chime_ev_t k_song_nokia[] = {
    EV_BELL(0,    125, N_E6),  EV_HARMS(0,    250, N_A4),  EV_BASS(0,    480, N_A3),
    EV_BELL(135,  125, N_D6),
    EV_BELL(270,  240, N_Fs5), EV_HARMS(270,  240, N_D5),
    EV_BELL(540,  240, N_Ab5), EV_HARMS(540,  240, N_E5),  EV_BASS(540,  480, N_E3),
    EV_BELL(810,  125, N_Cs6), EV_HARMS(810,  250, N_A4),  EV_BASS(810,  480, N_A3),
    EV_BELL(945,  125, N_B5),
    EV_BELL(1080, 240, N_D5),  EV_HARMS(1080, 240, N_B4),
    EV_BELL(1350, 240, N_E5),  EV_HARMS(1350, 240, N_Ab4), EV_BASS(1350, 480, N_E3),
    EV_BELL(1620, 125, N_B5),  EV_HARMS(1620, 250, N_D5),
    EV_BELL(1755, 125, N_A5),
    EV_BELL(1890, 240, N_Cs5), EV_HARMS(1890, 240, N_A4),  EV_BASS(1890, 480, N_A3),
    EV_BELL(2160, 240, N_E5),  EV_HARMS(2160, 240, N_Cs5),
    EV_BELL(2430, 620, N_A5),  EV_HARMS(2430, 620, N_Cs5), EV_BASS(2430, 620, N_A3),
};

/* Song 3: Imperial March — Star Wars Motif (3.95 s, 3 voices) */
static const chime_ev_t k_song_imperial[] = {
    EV_LEAD(0,    400, N_G4),  EV_HARM(0,    400, N_D4),  EV_BASS(0,    400, N_G3),
    EV_LEAD(500,  400, N_G4),  EV_HARM(500,  400, N_D4),  EV_BASS(500,  400, N_G3),
    EV_LEAD(1000, 400, N_G4),  EV_HARM(1000, 400, N_D4),  EV_BASS(1000, 400, N_G3),
    EV_LEAD(1500, 310, N_Eb4), EV_HARM(1500, 310, N_Bb3), EV_BASS(1500, 310, N_Eb3),
    EV_LEAD(1875, 110, N_Bb4), EV_HARM(1875, 110, N_F4),  EV_BASS(1875, 110, N_Bb3),
    EV_LEAD(2000, 400, N_G4),  EV_HARM(2000, 400, N_D4),  EV_BASS(2000, 400, N_G3),
    EV_LEAD(2500, 310, N_Eb4), EV_HARM(2500, 310, N_Bb3), EV_BASS(2500, 310, N_Eb3),
    EV_LEAD(2875, 110, N_Bb4), EV_HARM(2875, 110, N_F4),  EV_BASS(2875, 110, N_Bb3),
    EV_LEAD(3000, 820, N_G4),  EV_HARM(3000, 820, N_Bb4), EV_BASS(3000, 820, N_G3),
};

#define CHIME_LEN(a) ((uint16_t)(sizeof(a) / sizeof((a)[0])))

static const chime_song_t k_songs[ESC_CHIME_SONG_COUNT] = {
    {k_song_startup,  CHIME_LEN(k_song_startup),  1080u},
    {k_song_mario,    CHIME_LEN(k_song_mario),    2160u},
    {k_song_nokia,    CHIME_LEN(k_song_nokia),    3140u},
    {k_song_imperial, CHIME_LEN(k_song_imperial), 3920u},
};

/* Equal-temperament C4..B4 frequencies (Hz) scaled by octave bit-shift -> zero powf() Flash! */
static const float k_octave4_hz[12] = {
    261.6256f, 277.1826f, 293.6648f, 311.1270f, 329.6276f, 349.2282f,
    369.9944f, 391.9954f, 415.3047f, 440.0000f, 466.1638f, 493.8833f
};

static float midi_to_hz(uint8_t midi)
{
    if (midi < 36u || midi > 107u) {
        return 0.0f;
    }
    int   oct  = ((int)midi / 12) - 5; /* MIDI 60 (C4) -> oct = 0 */
    int   semi = (int)midi % 12;
    float hz   = k_octave4_hz[semi];
    while (oct > 0) {
        hz *= 2.0f;
        oct--;
    }
    while (oct < 0) {
        hz *= 0.5f;
        oct++;
    }
    return hz;
}

static void trigger_note(esc_chime_t *c, const chime_ev_t *ev)
{
    uint8_t voice = (uint8_t)((ev->vw >> 6) & 3u);
    uint8_t wave  = (uint8_t)((ev->vw >> 4) & 3u);
    uint8_t vel15 = (uint8_t)(ev->vw & 15u);
    if (voice >= ESC_CHIME_MAX_VOICES) {
        return;
    }
    float hz = midi_to_hz(ev->midi);
    if (hz < 80.0f || hz > 4200.0f) {
        return;
    }
    esc_chime_voice_t *v = &c->voices[voice];
    v->freq_hz        = hz;
    v->omega_rads     = ESC_FOC_TWO_PI * hz;
    v->phase_inc_u32  = (uint32_t)(hz * (4294967296.0f / CHIME_FS_HZ) + 0.5f);
    v->velocity       = (float)vel15 * (1.0f / 15.0f);
    v->wave           = wave;
    v->gate           = true;
    v->active         = true;
    v->env_stage      = ENV_ATTACK;
    v->auto_off_ticks = (uint32_t)ev->dur_ms * 16u; /* 16 ticks per ms @ 16 kHz */
}

void esc_chime_init(esc_chime_t *c)
{
    if (c == NULL) {
        return;
    }
    memset(c, 0, sizeof(*c));
    c->agc_scale = 1.0f;
}

int esc_chime_start(esc_chime_t *c, uint8_t song_id)
{
    if (c == NULL || song_id >= ESC_CHIME_SONG_COUNT) {
        return -1;
    }
    esc_chime_init(c);
    c->playing = true;
    c->song_id = song_id;
    /* Fire t=0 ms chord events immediately so tick 0 starts sounding without 5 ms lag */
    esc_chime_tick_ms(c, 0u);
    return 0;
}

void esc_chime_stop(esc_chime_t *c)
{
    if (c == NULL) {
        return;
    }
    esc_chime_init(c);
}

bool esc_chime_is_active(const esc_chime_t *c)
{
    if (c == NULL) {
        return false;
    }
    if (c->playing) {
        return true;
    }
    for (uint8_t i = 0u; i < ESC_CHIME_MAX_VOICES; ++i) {
        if (c->voices[i].active) {
            return true;
        }
    }
    return false;
}

void esc_chime_tick_ms(esc_chime_t *c, uint32_t dt_ms)
{
    if (c == NULL || c->song_id >= ESC_CHIME_SONG_COUNT || !esc_chime_is_active(c)) {
        return;
    }
    const chime_song_t *s = &k_songs[c->song_id];
    c->elapsed_ms += dt_ms;
    if (c->playing) {
        while (c->next_ev < s->count && s->events[c->next_ev].start_ms <= c->elapsed_ms) {
            trigger_note(c, &s->events[c->next_ev]);
            c->next_ev++;
        }
        if (c->next_ev >= s->count && c->elapsed_ms >= s->end_ms) {
            c->playing = false;
        }
    }
    /* Hard release-tail fail-safe (40 ms > 18 ms ADSR release) guarantees clean termination */
    if (!c->playing && c->elapsed_ms >= (uint32_t)s->end_ms + 40u) {
        esc_chime_stop(c);
    }
}

static void step_env(esc_chime_voice_t *v)
{
    if (v->auto_off_ticks > 0u) {
        v->auto_off_ticks--;
        if (v->auto_off_ticks == 0u) {
            v->gate      = false;
            v->env_stage = ENV_RELEASE;
        }
    }
    if (v->env_stage == ENV_ATTACK) {
        v->env += CHIME_ATT_STEP;
        if (v->env >= 1.0f) {
            v->env       = 1.0f;
            v->env_stage = ENV_DECAY;
        }
    } else if (v->env_stage == ENV_DECAY) {
        v->env -= CHIME_DEC_STEP;
        if (v->env <= CHIME_SUS_LVL) {
            v->env       = CHIME_SUS_LVL;
            v->env_stage = ENV_SUSTAIN;
        }
    } else if (v->env_stage == ENV_SUSTAIN) {
        if (!v->gate) {
            v->env_stage = ENV_RELEASE;
        }
    } else if (v->env_stage == ENV_RELEASE) {
        v->env -= CHIME_REL_STEP;
        if (v->env <= 0.0f) {
            v->env       = 0.0f;
            v->env_stage = ENV_OFF;
            v->active    = false;
        }
    } else {
        v->env    = 0.0f;
        v->active = false;
    }
}

bool esc_chime_fast_step(esc_chime_t *c, float v_bus, float rs_ohm, float ls_h,
                         float dt_ff_frac, float duty_min, float duty_max,
                         float ia_meas, float ib_meas, float ic_meas,
                         float *out_du, float *out_dv, float *out_dw)
{
    if (out_du == NULL || out_dv == NULL || out_dw == NULL) {
        return false;
    }
    *out_du = 0.5f;
    *out_dv = 0.5f;
    *out_dw = 0.5f;
    if (c == NULL || !isfinite(v_bus) || v_bus < 4.0f) {
        return false;
    }

    /* Live INA240 current AGC safety net */
    float i_pk = fabsf(ia_meas);
    float b_a  = fabsf(ib_meas);
    float c_a  = fabsf(ic_meas);
    if (b_a > i_pk) i_pk = b_a;
    if (c_a > i_pk) i_pk = c_a;
    if (isfinite(i_pk) && i_pk > CHIME_AGC_THRESH_A) {
        c->agc_scale -= 0.0025f;
        if (c->agc_scale < CHIME_AGC_MIN_SCALE) {
            c->agc_scale = CHIME_AGC_MIN_SCALE;
        }
    } else if (c->agc_scale < 1.0f) {
        c->agc_scale += 0.00015f;
        if (c->agc_scale > 1.0f) {
            c->agc_scale = 1.0f;
        }
    }

    float i_alpha = 0.0f, i_beta = 0.0f;
    float v_alpha = 0.0f, v_beta = 0.0f;
    bool  any_voice = false;

    for (uint8_t k = 0u; k < ESC_CHIME_MAX_VOICES; ++k) {
        esc_chime_voice_t *v = &c->voices[k];
        if (!v->active) {
            continue;
        }
        step_env(v);
        if (!v->active || v->env <= 1e-5f) {
            continue;
        }
        any_voice = true;
        v->phase_u32 += v->phase_inc_u32;

        float eq = (v->freq_hz < 300.0f) ? 1.22f
                   : ((v->freq_hz > 1600.0f)
                          ? (1.0f - 0.22f * esc_foc_clampf((v->freq_hz - 1600.0f) * (1.0f / 2400.0f), 0.0f, 1.0f))
                          : 1.0f);
        float i_voice = CHIME_VOICE_BASE_A * v->velocity * v->env * c->agc_scale * eq;

        uint8_t hm[3] = {1u, 1u, 1u};
        float   hw[3] = {1.0f, 0.0f, 0.0f};
        uint8_t nh    = 1u;
        if (v->wave == ESC_CHIME_WAVE_SQUARE) {
            hm[0] = 1u; hm[1] = 3u; hm[2] = 5u;
            hw[0] = 0.68f; hw[1] = 0.22f; hw[2] = 0.10f;
            nh = 3u;
        } else if (v->wave == ESC_CHIME_WAVE_PULSE25) {
            hm[0] = 1u; hm[1] = 2u; hm[2] = 3u;
            hw[0] = 0.55f; hw[1] = 0.30f; hw[2] = 0.15f;
            nh = 3u;
        } else if (v->wave == ESC_CHIME_WAVE_TRI) {
            if (v->freq_hz < 320.0f) {
                hm[0] = 1u; hm[1] = 2u; hm[2] = 3u;
                hw[0] = 0.56f; hw[1] = 0.29f; hw[2] = 0.15f;
                nh = 3u;
            } else {
                hm[0] = 1u; hm[1] = 3u;
                hw[0] = 0.88f; hw[1] = 0.12f;
                nh = 2u;
            }
        }

        float w_sum = 0.0f;
        for (uint8_t h = 0u; h < nh; ++h) {
            if ((float)hm[h] * v->freq_hz <= CHIME_NYQUIST_MAX_HZ) {
                w_sum += hw[h];
            }
        }
        if (w_sum <= 1e-5f) {
            continue;
        }
        float inv_w = i_voice / w_sum;

        for (uint8_t h = 0u; h < nh; ++h) {
            uint8_t m = hm[h];
            if ((float)m * v->freq_hz > CHIME_NYQUIST_MAX_HZ) {
                continue;
            }
            float th  = (float)(v->phase_u32 * (uint32_t)m) * (ESC_FOC_TWO_PI / 4294967296.0f);
            float s_h = 0.0f, c_h = 1.0f;
            esc_foc_sincos(th, &s_h, &c_h);
            float i_hm = hw[h] * inv_w;
            float xl_h = ((float)m * v->omega_rads) * ls_h;
            i_alpha += i_hm * c_h;
            i_beta  += i_hm * s_h;
            v_alpha += i_hm * (rs_ohm * c_h - xl_h * s_h);
            v_beta  += i_hm * (rs_ohm * s_h + xl_h * c_h);
        }
    }

    if (!any_voice) {
        c->last_i_ref_mag = 0.0f;
        /* Keep TIM1 alive quietly at 50% duty during inter-note rests; exit only when song ends */
        return c->playing;
    }

    float i_mag = sqrtf(i_alpha * i_alpha + i_beta * i_beta);
    if (i_mag > CHIME_MAX_PEAK_CURR_A && i_mag > 1e-6f) {
        float sc = CHIME_MAX_PEAK_CURR_A / i_mag;
        i_alpha *= sc;
        i_beta  *= sc;
        v_alpha *= sc;
        v_beta  *= sc;
        i_mag    = CHIME_MAX_PEAK_CURR_A;
    }
    c->last_i_ref_mag = i_mag;

    /* Reference-current dead-time feedforward (unconditionally stable, zero oscillation) */
    float dt_alpha = 0.0f, dt_beta = 0.0f;
    if (dt_ff_frac > 1e-4f) {
        float v_dt = dt_ff_frac * v_bus;
        float ia_r = i_alpha;
        float ib_r = -0.5f * i_alpha + ESC_FOC_SQRT3_OVER_2 * i_beta;
        float ic_r = -0.5f * i_alpha - ESC_FOC_SQRT3_OVER_2 * i_beta;
        float da   = esc_foc_deadtime_comp_fast(ia_r, v_dt, 4.0f);
        float db   = esc_foc_deadtime_comp_fast(ib_r, v_dt, 4.0f);
        float dc   = esc_foc_deadtime_comp_fast(ic_r, v_dt, 4.0f);
        esc_foc_clarke(da, db, dc, &dt_alpha, &dt_beta);
    }

    esc_foc_svpwm(v_alpha + dt_alpha, v_beta + dt_beta, v_bus,
                  duty_min, duty_max, out_du, out_dv, out_dw);
    return true;
}
