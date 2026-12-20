#ifndef ESC_FOC_TYPES_H
#define ESC_FOC_TYPES_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * ESC_BTL_01122026 FOC Firmware v3.9.1 (STM32F401CCU6, Zephyr 3.7.0)
 * CCW Dial, Persistent Home, 12V Boot Chime & Classic Voltage-Mode Six-Step
 * ============================================================================ */

#define ESC_FW_VERSION_STR          "3.9.1-foc-f401"
#define ESC_SYSCLK_HZ               84000000u
#define ESC_ADC_NUM_CH              8u
#define ESC_ADC_MAX_RAW             4095u
#define ESC_ADC_DEFAULT_VDDA_MV     3300u

#define ESC_CURR_SENS_MV_PER_A      40u    /* 2 mOhm * 20 V/V = 40 mV/A */
#define ESC_CAL_ZERO_MIN_MV         1450u
#define ESC_CAL_ZERO_MAX_MV         1850u

#define ESC_VDIV_NUM                124u   /* (10k + 2.4k) / 2.4k */
#define ESC_VDIV_DEN                24u

/* Safety & OCP 2-tier defaults (safe for unregulated 12V adapter) */
#define ESC_DEFAULT_HB_TIMEOUT_MS   600u
#define ESC_DEFAULT_IMAX_MA         10000u /* 10 A continuous debounced OCP */
#define ESC_HARD_SHORT_MIN_MA       20000u /* Instant 1-sample short-circuit ceiling */
#define ESC_OCP_DEBOUNCE_TICKS      3u     /* 3 x 5 ms = 15 ms continuous OCP filter */
#define ESC_DEFAULT_VMIN_MV         9000u
#define ESC_DEFAULT_VMAX_MV         15500u
#define ESC_DEFAULT_MAX_DUTY_PM     600u   /* 60.0% cap for open-loop tests */
#define ESC_ABS_MAX_DUTY_PM         950u   /* 95.0% hard ceiling */

#define ESC_PWM_MIN_FREQ_HZ         5000u
#define ESC_PWM_MAX_FREQ_HZ         25000u
#define ESC_PWM_DEFAULT_FREQ_HZ     16000u /* 16 kHz Center-Aligned SVPWM (low loss, 62.5 us period) */
#define ESC_PWM_MIN_DT_NS           500u
#define ESC_PWM_MAX_DT_NS           4000u
#define ESC_PWM_DEFAULT_DT_NS       1200u  /* Verified 2026-12-07 post-mod PCB knee: clean down to 800 ns (+50% margin) */
#define ESC_STEP6_MIN_STEP_MS       5u
#define ESC_STEP6_MAX_STEP_MS       1000u

typedef enum {
    ESC_ADC_CH_IU     = 0u, /* PA0 */
    ESC_ADC_CH_IV     = 1u, /* PA1 */
    ESC_ADC_CH_IW     = 2u, /* PA2 */
    ESC_ADC_CH_ITOTAL = 3u, /* PA3 */
    ESC_ADC_CH_U12V   = 4u, /* PA4 */
    ESC_ADC_CH_UU     = 5u, /* PA5 */
    ESC_ADC_CH_UV     = 6u, /* PA6 */
    ESC_ADC_CH_UW     = 7u  /* PA7 */
} esc_adc_ch_t;

typedef enum {
    ESC_PHASE_U     = 0u,
    ESC_PHASE_V     = 1u,
    ESC_PHASE_W     = 2u,
    ESC_PHASE_COUNT = 3u
} esc_phase_id_t;

typedef enum {
    ESC_DRIVE_OFF = 0u,
    ESC_DRIVE_HI  = 1u,
    ESC_DRIVE_LO  = 2u
} esc_phase_drive_t;

typedef enum {
    ESC_MODE_IDLE       = 0u,
    ESC_MODE_STATIC     = 1u,
    ESC_MODE_PWM        = 2u,
    ESC_MODE_STEP6      = 3u,
    ESC_MODE_FAULT      = 4u,
    ESC_MODE_SENSORLESS = 5u,
    ESC_MODE_FOC        = 6u  /* 16 kHz Center-Aligned SVPWM Field-Oriented Control */
} esc_mode_t;

typedef enum {
    ESC_FOC_IDLE      = 0u,
    ESC_FOC_OPEN_VQ   = 1u, /* Open-loop voltage SVPWM spin (safe bring-up) */
    ESC_FOC_ALIGN     = 2u, /* d-axis rotor alignment before sensorless I-f ramp */
    ESC_FOC_IF_RAMP   = 3u, /* Current-controlled I-f ramp -> Observer handover */
    ESC_FOC_CLOSED_IQ = 4u, /* Closed-loop torque/current FOC (Id=0, Iq=ref) */
    ESC_FOC_CLOSED_RPM = 5u,/* Cascaded Speed PI -> d-q Current PI -> SVPWM */
    ESC_FOC_IDENT_RS     = 6u, /* Static 2-pt Rs + dead-time + 2 kHz DFT Ls identification */
    ESC_FOC_ALIGN_ENC    = 7u, /* Automatic MT6701 electrical zero & direction calibration */
    ESC_FOC_FLYING_START = 8u, /* Passive BEMF phase-voltage catch of already-spinning rotor */
    ESC_FOC_IDENT_FLUX   = 9u, /* Dynamic I-f spin permanent-magnet flux linkage (psi_f) ID */
    ESC_FOC_CLOSED_POS   = 10u, /* Cascaded multi-turn Position PID + braking -> Speed PI (MT6701) */
    ESC_FOC_ID_SQUARE    = 11u, /* v3.7 d-axis current square-wave step benchmark (rotor locked, Iq=0) */
    ESC_FOC_STEP6_POS    = 12u, /* v3.7 Sensored 6-Step trapezoidal commutation pos/traj control (MT6701) */
    ESC_FOC_CAL_COGGING  = 13u, /* v3.8 2-pass CW+CCW self-learning 256-bin Anti-Cogging LUT calibration */
    ESC_FOC_CHIME        = 14u  /* v3.9 3-voice rotating-phasor polyphonic motor melody (12V startup chime) */
} esc_foc_state_t;

typedef enum {
    ESC_FOC_SENSOR_OPENLOOP = 0u,
    ESC_FOC_SENSOR_OBSERVER = 1u, /* Nonlinear Ortega Flux Observer + PLL */
    ESC_FOC_SENSOR_MT6701   = 2u, /* 14-bit Magnetic Encoder on I2C1 (PB6/PB7) */
    ESC_FOC_SENSOR_SMO      = 3u, /* Continuous-boundary Sliding-Mode Observer + PLL */
    ESC_FOC_SENSOR_HYBRID   = 4u  /* Speed-blended SMO (<1400 RPM) + Ortega (>2200 RPM) */
} esc_foc_sensor_t;

enum {
    ESC_FAULT_NONE              = 0x00u,
    ESC_FAULT_OCP_TOTAL         = (1u << 0),
    ESC_FAULT_OCP_PHASE         = (1u << 1),
    ESC_FAULT_UVP               = (1u << 2),
    ESC_FAULT_OVP               = (1u << 3),
    ESC_FAULT_WATCHDOG          = (1u << 4),
    ESC_FAULT_SHOOT_THROUGH_REQ = (1u << 5),
    ESC_FAULT_SENSOR            = (1u << 6),
    ESC_FAULT_STALL             = (1u << 7) /* Observer unlock / stall */
};

#define ESC_FET_BIT_HI(ph)  ((uint8_t)(1u << ((uint8_t)(ph) * 2u)))
#define ESC_FET_BIT_LO(ph)  ((uint8_t)(1u << ((uint8_t)(ph) * 2u + 1u)))

typedef struct {
    uint16_t raw[ESC_ADC_NUM_CH];
    uint16_t vdda_mv;
    uint8_t  zcd_mask;
} esc_raw_sample_t;

typedef struct {
    uint16_t zero_mv[4];
    bool     calibrated;
} esc_cal_t;

typedef struct {
    uint16_t v_pin_mv[ESC_ADC_NUM_CH];
    int32_t  i_phase_ma[ESC_PHASE_COUNT];
    int32_t  i_total_ma;
    uint32_t v_bus_mv;
    uint32_t v_phase_mv[ESC_PHASE_COUNT];
} esc_meas_t;

typedef struct {
    uint32_t imax_ma;
    uint32_t vmin_mv;
    uint32_t vmax_mv;
    uint16_t max_duty_permille;
    uint32_t hb_timeout_ms;
} esc_limits_t;

typedef struct {
    esc_mode_t        mode;
    esc_phase_drive_t static_phase[ESC_PHASE_COUNT];
    uint8_t           pwm_phase_mask;
    uint16_t          pwm_duty_permille;
    uint32_t          pwm_freq_hz;
    uint16_t          pwm_dt_ns;
    uint8_t           step6_idx;
    uint8_t           step6_hi_phase;
    uint8_t           step6_lo_phase;
    uint8_t           fet_mask;
} esc_hw_cmd_t;

#ifdef __cplusplus
}
#endif

#endif /* ESC_FOC_TYPES_H */
