#ifndef ESC_CHIME_H
#define ESC_CHIME_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ESC_CHIME_MAX_VOICES    3u
#define ESC_CHIME_SONG_COUNT    4u
#define ESC_CHIME_DEFAULT_SONG  1u /* 0=Startup Fanfare, 1=Mario Intro (default), 2=Nokia, 3=Imperial */

typedef enum {
    ESC_CHIME_WAVE_SINE    = 0u,
    ESC_CHIME_WAVE_TRI     = 1u,
    ESC_CHIME_WAVE_SQUARE  = 2u,
    ESC_CHIME_WAVE_PULSE25 = 3u
} esc_chime_wave_t;

typedef struct {
    bool     active;
    bool     gate;
    uint8_t  wave;
    uint8_t  env_stage;
    float    freq_hz;
    float    omega_rads;
    uint32_t phase_u32;
    uint32_t phase_inc_u32;
    float    velocity;
    float    env;
    uint32_t auto_off_ticks;
} esc_chime_voice_t;

typedef struct {
    bool              playing;
    uint8_t           song_id;
    uint16_t          next_ev;
    uint32_t          elapsed_ms;
    float             agc_scale;
    float             last_i_ref_mag;
    esc_chime_voice_t voices[ESC_CHIME_MAX_VOICES];
} esc_chime_t;

void    esc_chime_init(esc_chime_t *c);
int     esc_chime_start(esc_chime_t *c, uint8_t song_id);
void    esc_chime_stop(esc_chime_t *c);
bool    esc_chime_is_active(const esc_chime_t *c);

/* Advance sequencer by dt_ms (called from 200 Hz slow tick). */
void    esc_chime_tick_ms(esc_chime_t *c, uint32_t dt_ms);

/* Fast 16 kHz ISR rotating-phasor 3-voice synthesis with exact RL voltage feedforward,
 * reference-current dead-time comp, INA240 AGC, and SVPWM.
 * Returns true while song or voice release tail is active, false once fully finished. */
bool    esc_chime_fast_step(esc_chime_t *c, float v_bus, float rs_ohm, float ls_h,
                            float dt_ff_frac, float duty_min, float duty_max,
                            float ia_meas, float ib_meas, float ic_meas,
                            float *out_du, float *out_dv, float *out_dw);

#ifdef __cplusplus
}
#endif

#endif /* ESC_CHIME_H */
