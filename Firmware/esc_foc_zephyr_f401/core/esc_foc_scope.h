#ifndef ESC_FOC_SCOPE_H
#define ESC_FOC_SCOPE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ESC_FOC_SCOPE_LEN       512u
#define ESC_FOC_SCOPE_FS_HZ     16000u
#define ESC_FOC_SCOPE_MAX_AVG   8u

typedef enum {
    ESC_SCOPE_IDLE      = 0,
    ESC_SCOPE_ARMED     = 1, /* Waiting for trigger condition */
    ESC_SCOPE_CAPTURING = 2, /* Filling 512-sample buffer at 16 kHz / decim */
    ESC_SCOPE_READY     = 3, /* Frozen complete snapshot ready for lock-free USB dump */
} esc_scope_state_t;

typedef enum {
    ESC_SCOPE_TRIG_IMMED  = 0, /* Trigger immediately on next ISR tick */
    ESC_SCOPE_TRIG_THETA0 = 1, /* Trigger on electrical angle 0-deg crossing */
    ESC_SCOPE_TRIG_STEP   = 2, /* Trigger on next target RPM/Iq step */
} esc_scope_trig_t;

/* Compact 20-byte 16 kHz snapshot sample (512 * 20 B = 10,240 B total SRAM) */
typedef struct {
    int16_t  iu_ma;
    int16_t  iv_ma;
    int16_t  iw_ma;
    int16_t  id_ma;
    int16_t  iq_ma;
    int16_t  vd_mv;
    int16_t  vq_mv;
    uint16_t theta_cdeg; /* [0..35999] = 0.00..359.99 deg */
    uint16_t vbus_mv;
    int16_t  rpm;
} esc_foc_scope_sample_t;

typedef struct {
    volatile esc_scope_state_t state;
    volatile uint32_t          gen;            /* Incremented on each arm to guard async USB dump */
    esc_scope_trig_t           trig_mode;
    uint8_t                    decim;          /* 1..16 (1 = 16 kHz, 2 = 8 kHz, ...) */
    uint8_t                    decim_cnt;
    uint8_t                    avg_target;     /* Coherent phase-locked sweeps (1, 2, 4, or 8) */
    uint8_t                    avg_done;       /* Completed sweeps [0..avg_target] */
    volatile uint16_t          count;          /* Captured samples [0..512] in current/final sweep */
    uint16_t                   arm_ticks;      /* Timeout watchdog in ARMED state */
    uint16_t                   prev_theta_cdeg;
    bool                       prev_theta_valid;
    volatile bool              step_event;     /* Latched by control thread on setpoint step */
    esc_foc_scope_sample_t     buf[ESC_FOC_SCOPE_LEN];
    int32_t                    acc[ESC_FOC_SCOPE_LEN][5]; /* Sub-mA coherent accumulator: iu,iv,iw,id,iq */
} esc_foc_scope_t;

void     esc_foc_scope_init(esc_foc_scope_t *sc);
int      esc_foc_scope_arm(esc_foc_scope_t *sc, uint8_t decim, esc_scope_trig_t trig);
int      esc_foc_scope_arm_avg(esc_foc_scope_t *sc, uint8_t decim, esc_scope_trig_t trig, uint8_t avg_cycles);
void     esc_foc_scope_notify_step(esc_foc_scope_t *sc);
void     esc_foc_scope_push_isr(esc_foc_scope_t *sc,
                                float ia_a, float ib_a, float ic_a,
                                float id_a, float iq_a,
                                float vd_v, float vq_v,
                                float theta_rad, float vbus_v, float rpm);
bool     esc_foc_scope_get(const esc_foc_scope_t *sc, uint16_t idx, esc_foc_scope_sample_t *out);
uint32_t esc_foc_scope_fs_hz(const esc_foc_scope_t *sc);

#ifdef __cplusplus
}
#endif

#endif /* ESC_FOC_SCOPE_H */
