#ifndef ESC_SENSORLESS_H
#define ESC_SENSORLESS_H

#include "esc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Tunable Sensorless 6-Step parameters (defaults tuned for A2212 1000KV 12N14P) */
typedef struct {
    uint8_t  pole_pairs;         /* 7 for A2212 1000KV */
    uint16_t align_duty_pm;      /* 75 = 7.5% */
    uint16_t align_ms;           /* 250 ms */
    uint16_t ramp_duty_pm;       /* 90 = 9.0% base (Lean V/f -> ~14.1% @ 1020 RPM; load-safe) */
    uint32_t ramp_start_us;      /* 13000 us/step (~110 RPM; 0.72 s startup, zero step-2 OCP) */
    uint32_t ramp_end_us;        /* 1400 us/step (~1020 RPM) */
    uint16_t ramp_accel_pm;      /* 975 -> t_next = t * 0.975 per step */
    uint8_t  blanking_pct;       /* 10% of t_step demag blanking (capped at 120 us) */
    uint8_t  zcd_filter;         /* Consecutive PWM-ON ZCD samples (default 2, auto-1 >5100 RPM) */
    uint8_t  advance_deg;        /* 0..15 deg timing advance (bench-tuned 10 deg for RC+L lag) */
    uint16_t min_duty_pm;        /* 80 = 8.0% min closed-loop duty */
    uint16_t slew_pm_per_sec;    /* 200 permille/s (20%/s smooth throttle ramp) */
    uint16_t pi_kp_milli;        /* Speed PI Kp * 1000 (IMC-tuned 28 m‰/RPM) */
    uint16_t pi_ki_milli;        /* Speed PI Ki * 1000 (IMC-tuned 145 m‰/(RPM*s)) */
} esc_sl_params_t;

typedef struct {
    esc_sl_state_t  state;
    esc_sl_params_t par;

    uint8_t         step_idx;          /* 0..5 */
    uint8_t         dir;               /* 0 = CW, 1 = CCW */
    bool            pi_mode;           /* false = Duty throttle, true = Speed PI */
    uint16_t        target_duty_pm;
    uint16_t        active_duty_pm;
    uint32_t        target_rpm;

    /* Microsecond timing (TIM2 @ 1 MHz) */
    uint32_t        last_comm_us;
    uint32_t        last_zcd_us;
    uint32_t        prev2_zcd_us;      /* ZCD timestamp 2 steps ago (120-deg same-slope period) */
    uint32_t        t_step_us;         /* Fast 60-deg step period for commutation scheduling */
    uint32_t        t_step_filt_us;    /* Extra-smoothed step period for low-jitter RPM & PI */
    uint32_t        next_comm_us;
    bool            comm_scheduled;

    /* ZCD detection & lock tracking */
    bool            zcd_armed;
    bool            zcd_detected;
    bool            zcd_early_pulled;  /* Guards early-ZCD recovery to at most once per step */
    uint8_t         zcd_hit_cnt;
    uint16_t        zcd_lock_streak;   /* Consecutive good ZCD steps */
    uint16_t        zcd_miss_streak;   /* Consecutive missed ZCD steps */
    uint16_t        ramp_step_cnt;

    /* Speed PI integrator (scaled x1000 permille) */
    int32_t         pi_integrator;

    /* Fault signal back to esc_safety */
    bool            stall_fault;
} esc_sl_t;

typedef struct {
    uint8_t hi_phase;
    uint8_t lo_phase;
    uint8_t float_phase;
    uint8_t expected_zcd_level; /* 0 = falling (1->0), 1 = rising (0->1) */
} esc_sl_step_info_t;

void esc_sl_params_default_a2212(esc_sl_params_t *p);
int  esc_sl_params_validate(const esc_sl_params_t *p);

void esc_sl_init(esc_sl_t *sl);
void esc_sl_stop(esc_sl_t *sl);

/* Start or update Duty Throttle mode (0 on success, <0 on invalid bounds). */
int  esc_sl_start_duty(esc_sl_t *sl, uint16_t duty_pm, uint8_t dir,
                       uint16_t max_duty_pm, uint32_t now_us);

/* Start or update Closed-Loop Speed PI mode. */
int  esc_sl_start_rpm(esc_sl_t *sl, uint32_t target_rpm, uint8_t dir,
                      uint16_t max_duty_pm, uint32_t now_us);

/* Decode active HI, LO, floating sense phase, and expected ZCD target level for step+dir. */
void esc_sl_get_step_info(uint8_t step_idx, uint8_t dir, esc_sl_step_info_t *out);

/* Called in TIM1_CC4 ISR at 20 kHz (inside PWM-ON window) with ZCD bitmask (PB1/PB8/PB9).
 * Returns true if a new commutation alarm (*out_alarm_us) should be programmed into TIM2->CCR1. */
bool esc_sl_on_zcd_sample(esc_sl_t *sl, uint8_t zcd_mask, uint32_t now_us, uint32_t *out_alarm_us);

/* Called in TIM2_IRQn when commutation timer fires (or in ramp/align timeout).
 * Advances state/step, returns true if motor remains active and sets next alarm if needed. */
bool esc_sl_on_comm_timer(esc_sl_t *sl, uint32_t now_us, bool *out_set_alarm, uint32_t *out_alarm_us);

/* Called at fixed 5 ms (200 Hz) control tick: runs duty slew-rate, Speed PI, and stall watchdog. */
void esc_sl_tick_ms(esc_sl_t *sl, uint32_t now_us, uint32_t dt_ms, uint16_t max_duty_pm);

/* Compute current electrical RPM and mechanical RPM from filtered t_step_us. */
uint32_t esc_sl_get_erpm(const esc_sl_t *sl);
uint32_t esc_sl_get_rpm(const esc_sl_t *sl);

#ifdef __cplusplus
}
#endif

#endif /* ESC_SENSORLESS_H */
