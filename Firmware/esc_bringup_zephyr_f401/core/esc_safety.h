#ifndef ESC_SAFETY_H
#define ESC_SAFETY_H

#include "esc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    esc_mode_t        mode;
    uint32_t          fault_mask;
    esc_limits_t      limits;

    /* Active drive state */
    esc_phase_drive_t static_phase[ESC_PHASE_COUNT];
    uint8_t           pwm_phase_mask;
    uint16_t          pwm_duty_permille;
    uint32_t          pwm_freq_hz;
    uint16_t          pwm_dt_ns;

    /* Open-loop 6-step state */
    uint8_t           step6_idx;
    uint8_t           step6_dir;       /* 0 = CW, 1 = CCW */
    uint16_t          step6_period_ms;
    uint16_t          step6_elapsed_ms;

    /* Timers */
    uint32_t          pulse_rem_ms;    /* 0 = hold (guarded by heartbeat) */
    bool              pulse_active;
    uint32_t          last_hb_ms;
    bool              hb_seen;
} esc_safety_t;

void esc_safety_init(esc_safety_t *sm, uint32_t now_ms);
void esc_safety_heartbeat(esc_safety_t *sm, uint32_t now_ms);
void esc_safety_estop(esc_safety_t *sm);

/* Clear latched faults only if current measurements are safe (or raw_ok is true). */
int  esc_safety_clear_fault(esc_safety_t *sm, const esc_meas_t *meas, uint32_t now_ms);

/* Configure protection limits (returns 0 on success, <0 on invalid bounds). */
int  esc_safety_set_limits(esc_safety_t *sm, const esc_limits_t *lim);

/* Command a single phase in STATIC mode. Enforces zero shoot-through and bus voltage check.
 * Setting drive=OFF disables that phase; if all phases become OFF, returns to IDLE. */
int  esc_safety_cmd_phase(esc_safety_t *sm, esc_phase_id_t phase, esc_phase_drive_t drive,
                          uint32_t pulse_ms, const esc_meas_t *meas, uint32_t now_ms);

/* Command a safe cross-phase pair (HI on hi_phase, LO on lo_phase, 3rd phase OFF).
 * Passing hi_phase == lo_phase immediately trips ESC_FAULT_SHOOT_THROUGH_REQ! */
int  esc_safety_cmd_pair(esc_safety_t *sm, esc_phase_id_t hi_phase, esc_phase_id_t lo_phase,
                         uint32_t pulse_ms, const esc_meas_t *meas, uint32_t now_ms);

/* Command TIM1 complementary PWM with hardware dead-time. */
int  esc_safety_cmd_pwm(esc_safety_t *sm, uint8_t phase_mask, uint16_t duty_permille,
                        uint32_t freq_hz, uint16_t dt_ns, const esc_meas_t *meas, uint32_t now_ms);

/* Command low-speed open-loop 6-step commutation (duty_permille == 0 stops to IDLE). */
int  esc_safety_cmd_step6(esc_safety_t *sm, uint16_t duty_permille, uint16_t step_ms,
                          uint8_t dir, const esc_meas_t *meas, uint32_t now_ms);

/* Periodic tick (call at fixed dt_ms, e.g. 5 ms): updates heartbeat watchdog,
 * pulse expiration, OCP/UVP/OVP checks, and 6-step commutation index. */
void esc_safety_tick(esc_safety_t *sm, const esc_meas_t *meas, uint32_t now_ms, uint32_t dt_ms);

/* Export safe hardware command snapshot (guaranteed mutually exclusive per phase). */
void esc_safety_get_hw_cmd(const esc_safety_t *sm, esc_hw_cmd_t *out);

#ifdef __cplusplus
}
#endif

#endif /* ESC_SAFETY_H */
