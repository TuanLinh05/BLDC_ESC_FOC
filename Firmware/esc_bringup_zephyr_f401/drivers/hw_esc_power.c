/*
 * hw_esc_power.c — Hardware gate-drive layer for ESC_BTL_01122026 (STM32F401CCU6).
 *
 * Pin mapping (verified against ESC_BTL_01122026.SchDoc / .NET):
 *   HI_U = PA8  (TIM1_CH1,  AF1) -> U2 IN_A (inv)  -> Q1 IRF4905 (Active HIGH)
 *   HI_V = PA9  (TIM1_CH2,  AF1) -> U5 IN_A (inv)  -> Q3 IRF4905 (Active HIGH)
 *   HI_W = PA10 (TIM1_CH3,  AF1) -> U7 IN_A (inv)  -> Q5 IRF4905 (Active HIGH)
 *   LO_U = PB13 (TIM1_CH1N, AF1) -> U2 IN_B (non)  -> Q2 IRF3205 (Active HIGH)
 *   LO_V = PB14 (TIM1_CH2N, AF1) -> U5 IN_B (non)  -> Q4 IRF3205 (Active HIGH)
 *   LO_W = PB15 (TIM1_CH3N, AF1) -> U7 IN_B (non)  -> Q6 IRF3205 (Active HIGH)
 */

#include "hw_esc_power.h"

#include <string.h>
#include <stm32f4xx_ll_bus.h>
#include <stm32f4xx_ll_gpio.h>
#include <stm32f4xx_ll_tim.h>
#include <zephyr/kernel.h>

#include "esc_sensors_math.h"

#define STATIC_DEADTIME_US  15u  /* >60x IRF4905/IRF3205 fall time for zero shoot-through */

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

static esc_hw_cmd_t g_applied;
static bool         g_initialized = false;

static void force_pins_gpio_low(void)
{
    /* Write output latches LOW first, then switch all 6 pins to Push-Pull Output */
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

static void configure_tim1_base(uint32_t freq_hz, uint16_t dt_ns, uint16_t duty_permille)
{
    uint32_t arr = (ESC_SYSCLK_HZ / freq_hz) - 1u;
    uint32_t ccr = (uint32_t)(((uint64_t)(arr + 1u) * (uint64_t)duty_permille) / 1000ULL);
    if (ccr > arr) {
        ccr = arr;
    }

    uint8_t dtg = esc_tim1_encode_dtg((uint32_t)dt_ns, ESC_SYSCLK_HZ, NULL);

    LL_TIM_DisableAllOutputs(TIM1);
    LL_TIM_DisableCounter(TIM1);
    LL_TIM_CC_DisableChannel(TIM1,
                             LL_TIM_CHANNEL_CH1 | LL_TIM_CHANNEL_CH1N |
                             LL_TIM_CHANNEL_CH2 | LL_TIM_CHANNEL_CH2N |
                             LL_TIM_CHANNEL_CH3 | LL_TIM_CHANNEL_CH3N);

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

    LL_TIM_OC_SetDeadTime(TIM1, dtg);
    LL_TIM_SetOffStates(TIM1, LL_TIM_OSSI_ENABLE, LL_TIM_OSSR_ENABLE);
    LL_TIM_DisableAutomaticOutput(TIM1);
    LL_TIM_SetCounter(TIM1, 0u);
    LL_TIM_GenerateEvent_UPDATE(TIM1);
}

int hw_esc_power_init(void)
{
    LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_GPIOA);
    LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_GPIOB);
    LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_TIM1);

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

    memset(&g_applied, 0, sizeof(g_applied));
    g_applied.mode = ESC_MODE_IDLE;
    g_initialized  = true;

    hw_esc_power_all_off();
    return 0;
}

void hw_esc_power_all_off(void)
{
    if (!g_initialized) {
        return;
    }

    unsigned int key = irq_lock();
    LL_TIM_DisableAllOutputs(TIM1);
    LL_TIM_DisableCounter(TIM1);
    LL_TIM_CC_DisableChannel(TIM1,
                             LL_TIM_CHANNEL_CH1 | LL_TIM_CHANNEL_CH1N |
                             LL_TIM_CHANNEL_CH2 | LL_TIM_CHANNEL_CH2N |
                             LL_TIM_CHANNEL_CH3 | LL_TIM_CHANNEL_CH3N);
    force_pins_gpio_low();
    memset(&g_applied, 0, sizeof(g_applied));
    g_applied.mode = ESC_MODE_IDLE;
    irq_unlock(key);
}

void hw_esc_power_apply(const esc_hw_cmd_t *cmd)
{
    if (!g_initialized || cmd == NULL) {
        return;
    }

    if (cmd->mode == ESC_MODE_IDLE || cmd->mode == ESC_MODE_FAULT) {
        if (g_applied.mode != ESC_MODE_IDLE) {
            hw_esc_power_all_off();
        }
        return;
    }

    /* Fast path: identical command already applied */
    if (memcmp(&g_applied, cmd, sizeof(g_applied)) == 0) {
        return;
    }

    /* Fast duty-only update while staying in same PWM phase mask/freq/dt */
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
        g_applied = *cmd;
        return;
    }

    /* Any topology or polarity transition MUST pass through ALL_OFF + 15 us dead-time */
    hw_esc_power_all_off();
    k_busy_wait(STATIC_DEADTIME_US);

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
        /* Defensive invariant: HI and LO must NEVER share a phase */
        if (hi_ph < ESC_PHASE_COUNT && lo_ph < ESC_PHASE_COUNT && hi_ph != lo_ph) {
            configure_tim1_base(cmd->pwm_freq_hz, cmd->pwm_dt_ns, cmd->pwm_duty_permille);
            /* High-side PWM chop on hi_ph (CHx only; CHxN stays OFF), static ON on lo_ph */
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
