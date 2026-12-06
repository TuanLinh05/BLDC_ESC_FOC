#ifndef ESC_TYPES_H
#define ESC_TYPES_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * Hardware constants verified against ESC_BTL_01122026 schematic & netlist:
 *   - MCU:        STM32F401CCU6 (WeAct Black Pill, 84 MHz SYSCLK, 25 MHz HSE)
 *   - Gate Drv:   3x TC4428ACOA (IN_A inverting -> IRF4905 P-FET, IN_B non-inv -> IRF3205 N-FET)
 *   - Shunts:     R4, R13, R21, R30 = 0.002 Ohm (2 mOhm)
 *   - Curr Amp:   4x INA240A1DR (Gain = 20 V/V, REF1=3V3, REF2=GND => Vref = VDDA/2)
 *                 Sensitivity = 40 mV/A.
 *                 Polarity: I_Total (U6) = +40 mV/A; I_U/V/W (U1/U3/U4) = -40 mV/A (out to motor)
 *   - Dividers:   10 kOhm / 2.4 kOhm => V_bus = V_pin * (12400 / 2400) = V_pin * 5.16667
 *   - ZCD Comp:   U9 LM339DR -> PB1 (ZCD_U), PB8 (ZCD_V), PB9 (ZCD_W)
 * ============================================================================ */

#define ESC_FW_VERSION_STR          "1.0.0-zephyr-f401"
#define ESC_SYSCLK_HZ               84000000u
#define ESC_ADC_NUM_CH              8u
#define ESC_ADC_MAX_RAW             4095u
#define ESC_ADC_DEFAULT_VDDA_MV     3300u

/* Current sensor: Rshunt = 2 mOhm, Gain = 20 V/V -> 40 mV/A = 40 uV/mA */
#define ESC_CURR_SENS_MV_PER_A      40u
#define ESC_CAL_ZERO_MIN_MV         1450u
#define ESC_CAL_ZERO_MAX_MV         1850u

/* Voltage divider: Rtop = 10000 Ohm, Rbot = 2400 Ohm */
#define ESC_VDIV_NUM                124u
#define ESC_VDIV_DEN                24u

/* Bring-up safety defaults */
#define ESC_DEFAULT_HB_TIMEOUT_MS   600u
#define ESC_DEFAULT_IMAX_MA         2000u
#define ESC_DEFAULT_VMIN_MV         9000u
#define ESC_DEFAULT_VMAX_MV         15500u
#define ESC_DEFAULT_MAX_DUTY_PM     300u   /* 30.0% cap during bring-up */
#define ESC_ABS_MAX_DUTY_PM         950u   /* 95.0% absolute hard ceiling */
#define ESC_PWM_MIN_FREQ_HZ         5000u
#define ESC_PWM_MAX_FREQ_HZ         25000u
#define ESC_PWM_DEFAULT_FREQ_HZ     16000u
#define ESC_PWM_MIN_DT_NS           500u   /* Minimum safe dead-time for IRF4905/IRF3205 */
#define ESC_PWM_MAX_DT_NS           3000u
#define ESC_PWM_DEFAULT_DT_NS       1000u
#define ESC_STEP6_MIN_STEP_MS       5u
#define ESC_STEP6_MAX_STEP_MS       1000u

/* ADC channel indices matching PA0..PA7 (ADC1_IN0..IN7) */
typedef enum {
    ESC_ADC_CH_IU     = 0u, /* PA0 (CAUTION: BlackPill KEY button pin) */
    ESC_ADC_CH_IV     = 1u, /* PA1 */
    ESC_ADC_CH_IW     = 2u, /* PA2 */
    ESC_ADC_CH_ITOTAL = 3u, /* PA3 */
    ESC_ADC_CH_U12V   = 4u, /* PA4 */
    ESC_ADC_CH_UU     = 5u, /* PA5 */
    ESC_ADC_CH_UV     = 6u, /* PA6 */
    ESC_ADC_CH_UW     = 7u  /* PA7 */
} esc_adc_ch_t;

typedef enum {
    ESC_PHASE_U = 0u,
    ESC_PHASE_V = 1u,
    ESC_PHASE_W = 2u,
    ESC_PHASE_COUNT = 3u
} esc_phase_id_t;

/* Mutually-exclusive phase drive state (architecturally impossible to command HI+LO) */
typedef enum {
    ESC_DRIVE_OFF = 0u,
    ESC_DRIVE_HI  = 1u,
    ESC_DRIVE_LO  = 2u
} esc_phase_drive_t;

typedef enum {
    ESC_MODE_IDLE   = 0u, /* All 6 FETs OFF, sensors read-only */
    ESC_MODE_STATIC = 1u, /* Manual static single-FET or cross-phase pair */
    ESC_MODE_PWM    = 2u, /* TIM1 complementary PWM with hardware dead-time */
    ESC_MODE_STEP6  = 3u, /* Low-speed open-loop 6-step commutation */
    ESC_MODE_FAULT  = 4u  /* Latched fault state, all 6 FETs forced OFF */
} esc_mode_t;

/* Latched fault bitmask */
enum {
    ESC_FAULT_NONE              = 0x00u,
    ESC_FAULT_OCP_TOTAL         = (1u << 0),
    ESC_FAULT_OCP_PHASE         = (1u << 1),
    ESC_FAULT_UVP               = (1u << 2),
    ESC_FAULT_OVP               = (1u << 3),
    ESC_FAULT_WATCHDOG          = (1u << 4),
    ESC_FAULT_SHOOT_THROUGH_REQ = (1u << 5),
    ESC_FAULT_SENSOR            = (1u << 6)
};

/* FET active bitmask for telemetry reporting:
 * bit0=HI_U, bit1=LO_U, bit2=HI_V, bit3=LO_V, bit4=HI_W, bit5=LO_W */
#define ESC_FET_BIT_HI(ph)  ((uint8_t)(1u << ((uint8_t)(ph) * 2u)))
#define ESC_FET_BIT_LO(ph)  ((uint8_t)(1u << ((uint8_t)(ph) * 2u + 1u)))

typedef struct {
    uint16_t raw[ESC_ADC_NUM_CH];
    uint16_t vdda_mv;
    uint8_t  zcd_mask; /* bit0=ZCD_U (PB1), bit1=ZCD_V (PB8), bit2=ZCD_W (PB9) */
} esc_raw_sample_t;

typedef struct {
    uint16_t zero_mv[4];  /* Zero-current baseline mV for IU, IV, IW, ITOTAL */
    bool     calibrated;
} esc_cal_t;

typedef struct {
    uint16_t v_pin_mv[ESC_ADC_NUM_CH];
    int32_t  i_phase_ma[ESC_PHASE_COUNT]; /* Positive = flowing OUT of ESC into motor */
    int32_t  i_total_ma;                  /* Positive = flowing FROM 12V input into bus */
    uint32_t v_bus_mv;
    uint32_t v_phase_mv[ESC_PHASE_COUNT]; /* Naive 5.167x scaling (note R39-R41 loading) */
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
    uint8_t           pwm_phase_mask;   /* bit0=U, bit1=V, bit2=W */
    uint16_t          pwm_duty_permille;
    uint32_t          pwm_freq_hz;
    uint16_t          pwm_dt_ns;
    uint8_t           step6_idx;        /* 0..5 */
    uint8_t           step6_hi_phase;
    uint8_t           step6_lo_phase;
    uint8_t           fet_mask;
} esc_hw_cmd_t;

#ifdef __cplusplus
}
#endif

#endif /* ESC_TYPES_H */
