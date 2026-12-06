#ifndef ESC_SAFETY_H
#define ESC_SAFETY_H

#include "esc_sensorless.h"
#include "esc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    esc_mode_t        mode;
    uint32_t          fault_mask;
    esc_limits_t      limits;

    esc_phase_drive_t static_phase[ESC_PHASE_COUNT];
    uint8_t           pwm_phase_mask;
    uint16_t          pwm_duty_permille;
    uint32_t          pwm_freq_hz;
    uint16_t          pwm_dt_ns;

    uint8_t           step6_idx;
    uint8_t           step6_dir;
    uint16_t          step6_period_ms;
    uint16_t          step6_elapsed_ms;

    /* 2-tier OCP debounce counters (prevents 1-sample switching spike false trips) */
    uint8_t           ocp_total_cnt;
    uint8_t           ocp_phase_cnt;

    /* Sensorless 6-Step engine owned by safety coordinator */
    esc_sl_t          sl;

    uint32_t          pulse_rem_ms;
    bool              pulse_active;
    uint32_t          last_hb_ms;
    bool              hb_seen;
} esc_safety_t;

void esc_safety_init(esc_safety_t *sm, uint32_t now_ms);
void esc_safety_heartbeat(esc_safety_t *sm, uint32_t now_ms);
void esc_safety_estop(esc_safety_t *sm);

int  esc_safety_clear_fault(esc_safety_t *sm, const esc_meas_t *meas, uint32_t now_ms);
int  esc_safety_set_limits(esc_safety_t *sm, const esc_limits_t *lim);

int  esc_safety_cmd_phase(esc_safety_t *sm, esc_phase_id_t phase, esc_phase_drive_t drive,
                          uint32_t pulse_ms, const esc_meas_t *meas, uint32_t now_ms);
int  esc_safety_cmd_pair(esc_safety_t *sm, esc_phase_id_t hi_phase, esc_phase_id_t lo_phase,
                         uint32_t pulse_ms, const esc_meas_t *meas, uint32_t now_ms);
int  esc_safety_cmd_pwm(esc_safety_t *sm, uint8_t phase_mask, uint16_t duty_permille,
                        uint32_t freq_hz, uint16_t dt_ns, const esc_meas_t *meas, uint32_t now_ms);
int  esc_safety_cmd_step6(esc_safety_t *sm, uint16_t duty_permille, uint16_t step_ms,
                          uint8_t dir, const esc_meas_t *meas, uint32_t now_ms);

/* Sensorless 6-Step commands (guarded by fault, UVP/OVP, and max_duty limits) */
int  esc_safety_cmd_sl_duty(esc_safety_t *sm, uint16_t duty_pm, uint8_t dir,
                            const esc_meas_t *meas, uint32_t now_ms, uint32_t now_us);
int  esc_safety_cmd_sl_rpm(esc_safety_t *sm, uint32_t target_rpm, uint8_t dir,
                           const esc_meas_t *meas, uint32_t now_ms, uint32_t now_us);

void esc_safety_tick(esc_safety_t *sm, const esc_meas_t *meas,
                     uint32_t now_ms, uint32_t now_us, uint32_t dt_ms);
void esc_safety_get_hw_cmd(const esc_safety_t *sm, esc_hw_cmd_t *out);

#ifdef __cplusplus
}
#endif

#endif /* ESC_SAFETY_H */
