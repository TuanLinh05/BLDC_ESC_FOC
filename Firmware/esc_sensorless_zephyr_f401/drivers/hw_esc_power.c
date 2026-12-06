/*
 * hw_esc_power.c — Hardware gate-drive & microsecond commutation layer for ESC_BTL_01122026.
 *
 * Pin mapping (verified against ESC_BTL_01122026.SchDoc / .NET):
 *   HI_U = PA8  (TIM1_CH1,  AF1) -> U2 IN_A (inv)  -> Q1 IRF4905 (Active HIGH)
 *   HI_V = PA9  (TIM1_CH2,  AF1) -> U5 IN_A (inv)  -> Q3 IRF4905 (Active HIGH)
 *   HI_W = PA10 (TIM1_CH3,  AF1) -> U7 IN_A (inv)  -> Q5 IRF4905 (Active HIGH)
 *   LO_U = PB13 (TIM1_CH1N, AF1) -> U2 IN_B (non)  -> Q2 IRF3205 (Active HIGH)
 *   LO_V = PB14 (TIM1_CH2N, AF1) -> U5 IN_B (non)  -> Q4 IRF3205 (Active HIGH)
 *   LO_W = PB15 (TIM1_CH3N, AF1) -> U7 IN_B (non)  -> Q6 IRF3205 (Active HIGH)
 *
 * Timers:
 *   - TIM1 (APB2 = 84 MHz): 20 kHz PWM + BDTR dead-time + CH4 ISR inside PWM-ON window
 *       -> Samples LM339 ZCD (PB1/PB8/PB9) at 20 kHz and triggers ADC1+DMA2 at 2 kHz.
 *   - TIM2 (APB1x2 = 84 MHz, PSC=83 -> 1 MHz = 1 us/tick): Free-running 32-bit clock
 *       + CC1 one-shot compare ISR for microsecond 6-step commutation.
 */

#include "hw_esc_power.h"

#include <stddef.h>
#include <string.h>
#include <stm32f4xx_ll_bus.h>
#include <stm32f4xx_ll_gpio.h>
#include <stm32f4xx_ll_tim.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>

#include "esc_sensors_math.h"
#include "hw_esc_sensors.h"

#define STATIC_DEADTIME_US      15u  /* Mode/polarity transition guard */
#define COMM_SWITCH_GUARD_US    2u   /* >10x IRF4905/IRF3205 fall time during 6-step swap */
#define ADC_SYNC_DECIM          10u  /* 20 kHz / 10 = 2 kHz PWM-synchronized ADC1 DMA */

static const uint32_t k_hi_pins[ESC_PHASE_COUNT] = {
    LL_GPIO_PIN_8,
    LL_GPIO_PIN_9,
    LL_GPIO_PIN_10,
};

static const uint32_t k_lo_pins[ESC_PHASE_COUNT] = {
    LL_GPIO_PIN_13,
    LL_GPIO_PIN_14,
    LL_GPIO_PIN_15,
};

static const uint32_t k_tim_ch[ESC_PHASE_COUNT] = {
    LL_TIM_CHANNEL_CH1,
    LL_TIM_CHANNEL_CH2,
    LL_TIM_CHANNEL_CH3,
};

static const uint32_t k_tim_chn[ESC_PHASE_COUNT] = {
    LL_TIM_CHANNEL_CH1N,
    LL_TIM_CHANNEL_CH2N,
    LL_TIM_CHANNEL_CH3N,
};

static esc_hw_cmd_t          g_applied;
static bool                  g_initialized  = false;
static volatile bool         g_sl_active    = false;
static volatile uint8_t      g_sl_hi_ph     = 0xFFu;
static volatile uint8_t      g_sl_lo_ph      = 0xFFu;
static volatile uint8_t      g_adc_decim     = 0u;
static volatile uint8_t      g_comm_adc_blank = 0u;
static hw_esc_zcd_isr_cb_t   g_zcd_cb        = NULL;
static hw_esc_comm_isr_cb_t  g_comm_cb      = NULL;

static void spin_us(uint32_t us)
{
    uint32_t start = TIM2->CNT;
    while ((uint32_t)(TIM2->CNT - start) < us) {
    }
}

static void force_pins_gpio_low(void)
{
    LL_GPIO_ResetOutputPin(GPIOA, LL_GPIO_PIN_8 | LL_GPIO_PIN_9 | LL_GPIO_PIN_10);
    LL_GPIO_ResetOutputPin(GPIOB, LL_GPIO_PIN_13 | LL_GPIO_PIN_14 | LL_GPIO_PIN_15);

    for (uint8_t ph = 0u; ph < ESC_PHASE_COUNT; ++ph) {
        LL_GPIO_SetPinMode(GPIOA, k_hi_pins[ph], LL_GPIO_MODE_OUTPUT);
        LL_GPIO_SetPinMode(GPIOB, k_lo_pins[ph], LL_GPIO_MODE_OUTPUT);
    }
}

static void set_tim1_ccr(uint8_t ph, uint32_t ccr)
{
    if (ph == ESC_PHASE_U) {
        LL_TIM_OC_SetCompareCH1(TIM1, ccr);
    } else if (ph == ESC_PHASE_V) {
        LL_TIM_OC_SetCompareCH2(TIM1, ccr);
    } else if (ph == ESC_PHASE_W) {
        LL_TIM_OC_SetCompareCH3(TIM1, ccr);
    }
}

static uint32_t calc_ccr4_sample_point(uint32_t ccr, uint32_t arr)
{
    /* Trigger ZCD + 15-cycle ADC1 at ~40% of PWM-ON for duty >= 9.5% (ccr >= 400):
     * past MOSFET turn-on ringing (>=1.9 us) while giving all 4 current ranks (5.14 us)
     * clean margin BEFORE the PWM turn-off edge across 18-25%+ duty. */
    uint32_t ccr4 = (ccr >= 400u) ? ((ccr * 2u) / 5u) : (ccr / 2u);
    if (ccr4 < 120u) {
        ccr4 = (ccr > 40u) ? (ccr - 20u) : 60u;
    }
    if (arr > 80u && ccr4 > arr - 60u) {
        ccr4 = arr - 60u;
    }
    return ccr4;
}

static void configure_tim1_base(uint32_t freq_hz, uint16_t dt_ns, uint16_t duty_permille)
{
    uint32_t arr = (ESC_SYSCLK_HZ / freq_hz) - 1u;
    uint32_t ccr = (uint32_t)(((uint64_t)(arr + 1u) * (uint64_t)duty_permille) / 1000ULL);
    if (ccr > arr) {
        ccr = arr;
    }

    uint8_t dtg = esc_tim1_encode_dtg((uint32_t)dt_ns, ESC_SYSCLK_HZ, NULL);

    LL_TIM_DisableIT_CC4(TIM1);
    LL_TIM_DisableAllOutputs(TIM1);
    LL_TIM_DisableCounter(TIM1);
    LL_TIM_CC_DisableChannel(TIM1,
                             LL_TIM_CHANNEL_CH1 | LL_TIM_CHANNEL_CH1N |
                             LL_TIM_CHANNEL_CH2 | LL_TIM_CHANNEL_CH2N |
                             LL_TIM_CHANNEL_CH3 | LL_TIM_CHANNEL_CH3N |
                             LL_TIM_CHANNEL_CH4);

    LL_TIM_SetPrescaler(TIM1, 0u);
    LL_TIM_SetClockDivision(TIM1, LL_TIM_CLOCKDIVISION_DIV1);
    LL_TIM_SetCounterMode(TIM1, LL_TIM_COUNTERMODE_UP);
    LL_TIM_SetAutoReload(TIM1, arr);
    LL_TIM_EnableARRPreload(TIM1);

    for (uint8_t ph = 0u; ph < ESC_PHASE_COUNT; ++ph) {
        uint32_t ch = k_tim_ch[ph];
        LL_TIM_OC_SetMode(TIM1, ch, LL_TIM_OCMODE_PWM1);
        LL_TIM_OC_EnablePreload(TIM1, ch);
        LL_TIM_OC_SetPolarity(TIM1, ch, LL_TIM_OCPOLARITY_HIGH);
        LL_TIM_OC_SetPolarity(TIM1, k_tim_chn[ph], LL_TIM_OCPOLARITY_HIGH);
        LL_TIM_OC_SetIdleState(TIM1, ch, LL_TIM_OCIDLESTATE_LOW);
        LL_TIM_OC_SetIdleState(TIM1, k_tim_chn[ph], LL_TIM_OCIDLESTATE_LOW);
        set_tim1_ccr(ph, ccr);
    }

    /* Internal CH4 compare event inside PWM-ON window for ZCD + synchronized ADC1 DMA */
    LL_TIM_OC_SetMode(TIM1, LL_TIM_CHANNEL_CH4, LL_TIM_OCMODE_FROZEN);
    LL_TIM_OC_EnablePreload(TIM1, LL_TIM_CHANNEL_CH4);
    LL_TIM_OC_SetCompareCH4(TIM1, calc_ccr4_sample_point(ccr, arr));

    LL_TIM_OC_SetDeadTime(TIM1, dtg);
    LL_TIM_SetOffStates(TIM1, LL_TIM_OSSI_ENABLE, LL_TIM_OSSR_ENABLE);
    LL_TIM_DisableAutomaticOutput(TIM1);
    LL_TIM_SetCounter(TIM1, 0u);
    LL_TIM_GenerateEvent_UPDATE(TIM1);
    LL_TIM_ClearFlag_CC4(TIM1);
    g_adc_decim = 0u;
    LL_TIM_EnableIT_CC4(TIM1);
}

static void tim1_cc_isr(const void *arg)
{
    ARG_UNUSED(arg);

    if (LL_TIM_IsActiveFlag_CC4(TIM1)) {
        LL_TIM_ClearFlag_CC4(TIM1);

        /* Trigger phase-locked 9-rank ADC1 DMA scan at 2 kHz inside PWM-ON window,
         * deferring 2 PWM cycles (100 us) right after any 6-step commutation edge to avoid
         * phase-switching ground-bounce spikes in INA240 readings. */
        if (g_comm_adc_blank > 0u) {
            g_comm_adc_blank--;
        } else {
            g_adc_decim++;
            if (g_adc_decim >= ADC_SYNC_DECIM) {
                g_adc_decim = 0u;
                hw_esc_sensors_trigger_isr();
            }
        }

        /* Sample LM339 ZCD comparators at full 20 kHz PWM rate during Sensorless mode */
        if (g_sl_active && g_zcd_cb != NULL) {
            uint8_t  zcd    = hw_esc_zcd_read_fast();
            uint32_t now_us = TIM2->CNT;
            g_zcd_cb(zcd, now_us);
        }
    }
}

static void tim2_isr(const void *arg)
{
    ARG_UNUSED(arg);

    if (LL_TIM_IsActiveFlag_CC1(TIM2)) {
        LL_TIM_ClearFlag_CC1(TIM2);
        LL_TIM_DisableIT_CC1(TIM2);
        if (g_sl_active && g_comm_cb != NULL) {
            g_comm_cb(TIM2->CNT);
        }
    }
}

int hw_esc_power_init(hw_esc_zcd_isr_cb_t zcd_cb, hw_esc_comm_isr_cb_t comm_cb)
{
    g_zcd_cb  = zcd_cb;
    g_comm_cb = comm_cb;

    LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_GPIOA);
    LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_GPIOB);
    LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_TIM1);
    LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_TIM2);

    /* Guarantee LOW latches BEFORE enabling outputs (TC4428A safe default = ALL OFF) */
    LL_GPIO_ResetOutputPin(GPIOA, LL_GPIO_PIN_8 | LL_GPIO_PIN_9 | LL_GPIO_PIN_10);
    LL_GPIO_ResetOutputPin(GPIOB, LL_GPIO_PIN_13 | LL_GPIO_PIN_14 | LL_GPIO_PIN_15);

    for (uint8_t ph = 0u; ph < ESC_PHASE_COUNT; ++ph) {
        LL_GPIO_SetPinOutputType(GPIOA, k_hi_pins[ph], LL_GPIO_OUTPUT_PUSHPULL);
        LL_GPIO_SetPinSpeed(GPIOA, k_hi_pins[ph], LL_GPIO_SPEED_FREQ_HIGH);
        LL_GPIO_SetPinPull(GPIOA, k_hi_pins[ph], LL_GPIO_PULL_DOWN);
        LL_GPIO_SetAFPin_8_15(GPIOA, k_hi_pins[ph], LL_GPIO_AF_1);
        LL_GPIO_SetPinMode(GPIOA, k_hi_pins[ph], LL_GPIO_MODE_OUTPUT);

        LL_GPIO_SetPinOutputType(GPIOB, k_lo_pins[ph], LL_GPIO_OUTPUT_PUSHPULL);
        LL_GPIO_SetPinSpeed(GPIOB, k_lo_pins[ph], LL_GPIO_SPEED_FREQ_HIGH);
        LL_GPIO_SetPinPull(GPIOB, k_lo_pins[ph], LL_GPIO_PULL_DOWN);
        LL_GPIO_SetAFPin_8_15(GPIOB, k_lo_pins[ph], LL_GPIO_AF_1);
        LL_GPIO_SetPinMode(GPIOB, k_lo_pins[ph], LL_GPIO_MODE_OUTPUT);
    }

    /* Configure 32-bit TIM2 as free-running 1 MHz (1 us/tick) clock + CC1 commutation alarm.
     * APB1 prescaler = /2 (42 MHz) -> TIM2CLK = 2 * 42 MHz = 84 MHz -> PSC = 83 => 1.000 MHz. */
    LL_TIM_DisableCounter(TIM2);
    LL_TIM_DisableIT_CC1(TIM2);
    LL_TIM_SetPrescaler(TIM2, (ESC_SYSCLK_HZ / 1000000u) - 1u);
    LL_TIM_SetCounterMode(TIM2, LL_TIM_COUNTERMODE_UP);
    LL_TIM_SetAutoReload(TIM2, 0xFFFFFFFFu);
    LL_TIM_OC_SetMode(TIM2, LL_TIM_CHANNEL_CH1, LL_TIM_OCMODE_FROZEN);
    LL_TIM_SetCounter(TIM2, 0u);
    LL_TIM_GenerateEvent_UPDATE(TIM2);
    LL_TIM_ClearFlag_CC1(TIM2);
    LL_TIM_EnableCounter(TIM2);

    /* Same NVIC priority (1) for TIM1_CC and TIM2 -> zero ISR-to-ISR preemption race */
    IRQ_CONNECT(TIM1_CC_IRQn, 1, tim1_cc_isr, NULL, 0);
    IRQ_CONNECT(TIM2_IRQn, 1, tim2_isr, NULL, 0);
    irq_enable(TIM1_CC_IRQn);
    irq_enable(TIM2_IRQn);

    memset(&g_applied, 0, sizeof(g_applied));
    g_applied.mode = ESC_MODE_IDLE;
    g_sl_active    = false;
    g_sl_hi_ph     = 0xFFu;
    g_sl_lo_ph     = 0xFFu;
    g_initialized  = true;

    hw_esc_power_all_off();
    return 0;
}

uint32_t hw_esc_time_us(void)
{
    return TIM2->CNT;
}

bool hw_esc_power_is_sensorless_active(void)
{
    return g_sl_active;
}

void hw_esc_power_all_off(void)
{
    if (!g_initialized) {
        return;
    }

    unsigned int key = irq_lock();
    g_sl_active = false;
    g_sl_hi_ph  = 0xFFu;
    g_sl_lo_ph  = 0xFFu;

    LL_TIM_DisableIT_CC1(TIM2);
    LL_TIM_ClearFlag_CC1(TIM2);
    LL_TIM_DisableIT_CC4(TIM1);
    LL_TIM_ClearFlag_CC4(TIM1);
    LL_TIM_DisableAllOutputs(TIM1);
    LL_TIM_DisableCounter(TIM1);
    LL_TIM_CC_DisableChannel(TIM1,
                             LL_TIM_CHANNEL_CH1 | LL_TIM_CHANNEL_CH1N |
                             LL_TIM_CHANNEL_CH2 | LL_TIM_CHANNEL_CH2N |
                             LL_TIM_CHANNEL_CH3 | LL_TIM_CHANNEL_CH3N |
                             LL_TIM_CHANNEL_CH4);
    force_pins_gpio_low();
    memset(&g_applied, 0, sizeof(g_applied));
    g_applied.mode = ESC_MODE_IDLE;
    irq_unlock(key);
}

void hw_esc_power_set_comm_alarm_isr(uint32_t alarm_us)
{
    LL_TIM_DisableIT_CC1(TIM2);
    LL_TIM_ClearFlag_CC1(TIM2);
    LL_TIM_OC_SetCompareCH1(TIM2, alarm_us);
    /* Guard against race where alarm_us has already passed -> fire in 4 us instead of 71 min! */
    uint32_t now = TIM2->CNT;
    if ((int32_t)(alarm_us - now) <= 2) {
        LL_TIM_OC_SetCompareCH1(TIM2, now + 4u);
    }
    LL_TIM_ClearFlag_CC1(TIM2);
    LL_TIM_EnableIT_CC1(TIM2);
}

void hw_esc_power_sensorless_set_duty(uint16_t duty_pm)
{
    if (!g_sl_active) {
        return;
    }
    uint32_t arr = LL_TIM_GetAutoReload(TIM1);
    uint32_t ccr = (uint32_t)(((uint64_t)(arr + 1u) * (uint64_t)duty_pm) / 1000ULL);
    if (ccr > arr) {
        ccr = arr;
    }
    for (uint8_t ph = 0u; ph < ESC_PHASE_COUNT; ++ph) {
        set_tim1_ccr(ph, ccr);
    }
    LL_TIM_OC_SetCompareCH4(TIM1, calc_ccr4_sample_point(ccr, arr));
}

void hw_esc_power_commutate_isr(uint8_t hi_ph, uint8_t lo_ph, uint16_t duty_pm)
{
    /* Defensive hardware invariant: HI and LO must NEVER share a phase */
    if (!g_sl_active || hi_ph >= ESC_PHASE_COUNT || lo_ph >= ESC_PHASE_COUNT || hi_ph == lo_ph) {
        hw_esc_power_all_off();
        return;
    }

    bool changed = (hi_ph != g_sl_hi_ph) || (lo_ph != g_sl_lo_ph);

    /* Step 1: Turn OFF outgoing phase(s) BEFORE energizing any incoming phase */
    for (uint8_t ph = 0u; ph < ESC_PHASE_COUNT; ++ph) {
        if (ph != hi_ph) {
            LL_TIM_CC_DisableChannel(TIM1, k_tim_ch[ph]);
            LL_GPIO_ResetOutputPin(GPIOA, k_hi_pins[ph]);
            LL_GPIO_SetPinMode(GPIOA, k_hi_pins[ph], LL_GPIO_MODE_OUTPUT);
        }
        if (ph != lo_ph) {
            LL_GPIO_ResetOutputPin(GPIOB, k_lo_pins[ph]);
        }
    }

    /* 2 us non-overlap guard (>10x MOSFET fall time) whenever phase switches */
    if (changed) {
        spin_us(COMM_SWITCH_GUARD_US);
        g_comm_adc_blank = 2u;
    }

    /* Step 2: Update PWM duty + CH4 sample point, then energize new (hi_ph, lo_ph) */
    hw_esc_power_sensorless_set_duty(duty_pm);
    LL_GPIO_SetPinMode(GPIOA, k_hi_pins[hi_ph], LL_GPIO_MODE_ALTERNATE);
    LL_TIM_CC_EnableChannel(TIM1, k_tim_ch[hi_ph]);
    LL_GPIO_SetOutputPin(GPIOB, k_lo_pins[lo_ph]);

    g_sl_hi_ph = hi_ph;
    g_sl_lo_ph = lo_ph;
}

void hw_esc_power_sensorless_start(uint8_t hi_ph, uint8_t lo_ph,
                                   uint16_t duty_pm, uint32_t first_alarm_us)
{
    if (!g_initialized || hi_ph >= ESC_PHASE_COUNT || lo_ph >= ESC_PHASE_COUNT || hi_ph == lo_ph) {
        hw_esc_power_all_off();
        return;
    }

    hw_esc_power_all_off();
    spin_us(STATIC_DEADTIME_US);

    unsigned int key = irq_lock();
    configure_tim1_base(ESC_PWM_DEFAULT_FREQ_HZ, ESC_PWM_DEFAULT_DT_NS, duty_pm);
    g_sl_active = true;
    g_sl_hi_ph  = 0xFFu;
    g_sl_lo_ph  = 0xFFu;

    /* Energize initial alignment pair (hi_ph PWM chop + lo_ph static ON) */
    LL_GPIO_SetPinMode(GPIOA, k_hi_pins[hi_ph], LL_GPIO_MODE_ALTERNATE);
    LL_TIM_CC_EnableChannel(TIM1, k_tim_ch[hi_ph]);
    LL_GPIO_SetOutputPin(GPIOB, k_lo_pins[lo_ph]);
    g_sl_hi_ph = hi_ph;
    g_sl_lo_ph = lo_ph;

    LL_TIM_EnableCounter(TIM1);
    LL_TIM_EnableAllOutputs(TIM1);
    hw_esc_power_set_comm_alarm_isr(first_alarm_us);
    g_applied.mode = ESC_MODE_SENSORLESS;
    irq_unlock(key);
}

void hw_esc_power_apply(const esc_hw_cmd_t *cmd)
{
    if (!g_initialized || cmd == NULL) {
        return;
    }

    if (cmd->mode == ESC_MODE_IDLE || cmd->mode == ESC_MODE_FAULT) {
        if (g_applied.mode != ESC_MODE_IDLE || g_sl_active) {
            hw_esc_power_all_off();
        }
        return;
    }

    /* Sensorless mode is owned by TIM1_CC4 / TIM2 ISRs once started */
    if (cmd->mode == ESC_MODE_SENSORLESS) {
        return;
    }

    if (memcmp(&g_applied, cmd, sizeof(g_applied)) == 0) {
        return;
    }

    if (cmd->mode == ESC_MODE_PWM && g_applied.mode == ESC_MODE_PWM &&
        cmd->pwm_phase_mask == g_applied.pwm_phase_mask &&
        cmd->pwm_freq_hz == g_applied.pwm_freq_hz &&
        cmd->pwm_dt_ns == g_applied.pwm_dt_ns) {
        uint32_t arr = LL_TIM_GetAutoReload(TIM1);
        uint32_t ccr = (uint32_t)(((uint64_t)(arr + 1u) * (uint64_t)cmd->pwm_duty_permille) / 1000ULL);
        if (ccr > arr) {
            ccr = arr;
        }
        for (uint8_t ph = 0u; ph < ESC_PHASE_COUNT; ++ph) {
            set_tim1_ccr(ph, ccr);
        }
        LL_TIM_OC_SetCompareCH4(TIM1, calc_ccr4_sample_point(ccr, arr));
        g_applied = *cmd;
        return;
    }

    hw_esc_power_all_off();
    spin_us(STATIC_DEADTIME_US);

    unsigned int key = irq_lock();

    if (cmd->mode == ESC_MODE_STATIC) {
        uint32_t hi_set = 0u;
        uint32_t lo_set = 0u;
        for (uint8_t ph = 0u; ph < ESC_PHASE_COUNT; ++ph) {
            if (cmd->static_phase[ph] == ESC_DRIVE_HI) {
                hi_set |= k_hi_pins[ph];
            } else if (cmd->static_phase[ph] == ESC_DRIVE_LO) {
                lo_set |= k_lo_pins[ph];
            }
        }
        if (hi_set != 0u) {
            LL_GPIO_SetOutputPin(GPIOA, hi_set);
        }
        if (lo_set != 0u) {
            LL_GPIO_SetOutputPin(GPIOB, lo_set);
        }
        g_applied = *cmd;
    } else if (cmd->mode == ESC_MODE_PWM) {
        configure_tim1_base(cmd->pwm_freq_hz, cmd->pwm_dt_ns, cmd->pwm_duty_permille);
        uint32_t ch_en = 0u;
        for (uint8_t ph = 0u; ph < ESC_PHASE_COUNT; ++ph) {
            if ((cmd->pwm_phase_mask & (uint8_t)(1u << ph)) != 0u) {
                LL_GPIO_SetPinMode(GPIOA, k_hi_pins[ph], LL_GPIO_MODE_ALTERNATE);
                LL_GPIO_SetPinMode(GPIOB, k_lo_pins[ph], LL_GPIO_MODE_ALTERNATE);
                ch_en |= (k_tim_ch[ph] | k_tim_chn[ph]);
            }
        }
        if (ch_en != 0u) {
            LL_TIM_CC_EnableChannel(TIM1, ch_en);
            LL_TIM_EnableCounter(TIM1);
            LL_TIM_EnableAllOutputs(TIM1);
        }
        g_applied = *cmd;
    } else if (cmd->mode == ESC_MODE_STEP6) {
        uint8_t hi_ph = cmd->step6_hi_phase;
        uint8_t lo_ph = cmd->step6_lo_phase;
        if (hi_ph < ESC_PHASE_COUNT && lo_ph < ESC_PHASE_COUNT && hi_ph != lo_ph) {
            configure_tim1_base(cmd->pwm_freq_hz, cmd->pwm_dt_ns, cmd->pwm_duty_permille);
            LL_GPIO_SetPinMode(GPIOA, k_hi_pins[hi_ph], LL_GPIO_MODE_ALTERNATE);
            LL_TIM_CC_EnableChannel(TIM1, k_tim_ch[hi_ph]);
            LL_GPIO_SetOutputPin(GPIOB, k_lo_pins[lo_ph]);
            LL_TIM_EnableCounter(TIM1);
            LL_TIM_EnableAllOutputs(TIM1);
            g_applied = *cmd;
        }
    }

    irq_unlock(key);
}
