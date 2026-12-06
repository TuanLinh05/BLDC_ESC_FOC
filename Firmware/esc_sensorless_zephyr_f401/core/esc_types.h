#ifndef ESC_TYPES_H
#define ESC_TYPES_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * ESC_BTL_01122026 Sensorless 6-Step Firmware v2.0 (STM32F401CCU6, Zephyr 3.7.0)
 * Pre-tuned defaults for A2212 1000KV (12N14P -> 7 Pole Pairs)
 * ============================================================================ */

#define ESC_FW_VERSION_STR          "2.5.0-sensorless-f401"
#define ESC_SYSCLK_HZ               84000000u
#define ESC_ADC_NUM_CH              8u
#define ESC_ADC_MAX_RAW             4095u
#define ESC_ADC_DEFAULT_VDDA_MV     3300u

#define ESC_CURR_SENS_MV_PER_A      40u    /* 2 mOhm * 20 V/V = 40 mV/A */
#define ESC_CAL_ZERO_MIN_MV         1450u
#define ESC_CAL_ZERO_MAX_MV         1850u

#define ESC_VDIV_NUM                124u   /* (10k + 2.4k) / 2.4k */
#define ESC_VDIV_DEN                24u

/* Safety & OCP 2-tier defaults */
#define ESC_DEFAULT_HB_TIMEOUT_MS   600u
#define ESC_DEFAULT_IMAX_MA         10000u /* A2212 1000KV Buck phase-peak safe default (10 A) */
#define ESC_HARD_SHORT_MIN_MA       20000u /* Instant 1-sample short-circuit ceiling */
#define ESC_OCP_DEBOUNCE_TICKS      3u     /* 3 x 5 ms = 15 ms continuous OCP filter */
#define ESC_DEFAULT_VMIN_MV         9000u
#define ESC_DEFAULT_VMAX_MV         15500u
#define ESC_DEFAULT_MAX_DUTY_PM     600u   /* 60.0% default cap for Sensorless testing */
#define ESC_ABS_MAX_DUTY_PM         950u   /* 95.0% hard ceiling */

#define ESC_PWM_MIN_FREQ_HZ         5000u
#define ESC_PWM_MAX_FREQ_HZ         25000u
#define ESC_PWM_DEFAULT_FREQ_HZ     20000u /* Ultrasonic 20 kHz for silent A2212 drive */
#define ESC_PWM_MIN_DT_NS           500u
#define ESC_PWM_MAX_DT_NS           3000u
#define ESC_PWM_DEFAULT_DT_NS       1000u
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
    ESC_MODE_SENSORLESS = 5u  /* Hardware TIM1+TIM2 Sensorless 6-Step BEMF */
} esc_mode_t;

typedef enum {
    ESC_SL_IDLE   = 0u,
    ESC_SL_ALIGN  = 1u,
    ESC_SL_RAMP   = 2u,
    ESC_SL_CLOSED = 3u
} esc_sl_state_t;

enum {
    ESC_FAULT_NONE              = 0x00u,
    ESC_FAULT_OCP_TOTAL         = (1u << 0),
    ESC_FAULT_OCP_PHASE         = (1u << 1),
    ESC_FAULT_UVP               = (1u << 2),
    ESC_FAULT_OVP               = (1u << 3),
    ESC_FAULT_WATCHDOG          = (1u << 4),
    ESC_FAULT_SHOOT_THROUGH_REQ = (1u << 5),
    ESC_FAULT_SENSOR            = (1u << 6),
    ESC_FAULT_STALL             = (1u << 7) /* Sensorless startup fail / desync stall */
};

#define ESC_FET_BIT_HI(ph)  ((uint8_t)(1u << ((uint8_t)(ph) * 2u)))
#define ESC_FET_BIT_LO(ph)  ((uint8_t)(1u << ((uint8_t)(ph) * 2u + 1u)))

typedef struct {
    uint16_t raw[ESC_ADC_NUM_CH];
    uint16_t vdda_mv;
    uint8_t  zcd_mask; /* bit0=ZCD_U (PB1), bit1=ZCD_V (PB8), bit2=ZCD_W (PB9) */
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

#endif /* ESC_TYPES_H */
