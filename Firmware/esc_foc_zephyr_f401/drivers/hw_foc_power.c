/*
 * hw_foc_power.c — STM32F401 TIM1 Center-Aligned 16 kHz Complementary SVPWM + bring-up driver.
 *
 * Pinout verified against ESC_BTL_01122026.NET:
 *   HI_U/V/W = PA8/PA9/PA10   (TIM1_CH1/2/3,  AF1) -> TC4428A inv -> IRF4905 (Active HIGH)
 *   LO_U/V/W = PB13/PB14/PB15 (TIM1_CH1N/2N/3N, AF1) -> TC4428A non -> IRF3205 (Active HIGH)
 *
 * In FOC mode:
 *   - TIM1 runs Center-Aligned UP-DOWN @ 16.000 kHz (ARR = 2625 @ 84 MHz, RCR = 0) with 1202 ns BDTR dead-time.
 *   - TIM1_CC4 (CCR4 = 2480, triggered ONLY on UP-count) triggers ADC1+DMA2 right as the
 *     inverter enters the quiet (0,0,0) low-side zero vector (zero dv/dt during 5.14 us current scan).
 *   - Passive Flying Start runs TIM1+CC4 at 16 kHz with MOE=0 and all 6 gates GPIO LOW (phases floating).
 */

#include "hw_foc_power.h"

#include <stddef.h>
#include <string.h>
#include <stm32f4xx_ll_bus.h>
#include <stm32f4xx_ll_gpio.h>
#include <stm32f4xx_ll_tim.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>

#include "esc_foc_math.h"
#include "esc_sensors_math.h"
#include "hw_esc_sensors.h"

#define STATIC_DEADTIME_US  15u
#define FOC_CENTER_ARR      2625u /* 84 MHz / (2 * 2625) = 16.000 kHz Center-Aligned (62.5 us period) */
#define FOC_VALLEY_CCR4     2463u /* 1.93 us before ARR peak -> centers 3.86 us Iu/Iv/Iw scan (+/-1.93 us) in (0,0,0) */
#define NON_FOC_ADC_DECIM   8u    /* 2 kHz ADC trigger in non-FOC 16 kHz PWM/STEP6 modes */

static const uint32_t k_hi_pins[ESC_PHASE_COUNT] = {
    LL_GPIO_PIN_8, LL_GPIO_PIN_9, LL_GPIO_PIN_10,
};
static const uint32_t k_lo_pins[ESC_PHASE_COUNT] = {
    LL_GPIO_PIN_13, LL_GPIO_PIN_14, LL_GPIO_PIN_15,
};
static const uint32_t k_tim_ch[ESC_PHASE_COUNT] = {
    LL_TIM_CHANNEL_CH1, LL_TIM_CHANNEL_CH2, LL_TIM_CHANNEL_CH3,
};
static const uint32_t k_tim_chn[ESC_PHASE_COUNT] = {
    LL_TIM_CHANNEL_CH1N, LL_TIM_CHANNEL_CH2N, LL_TIM_CHANNEL_CH3N,
};

static esc_hw_cmd_t     g_applied;
static bool             g_initialized    = false;
static volatile bool    g_foc_active         = false;
static volatile bool    g_foc_outputs_en     = false;
static volatile uint8_t g_adc_decim          = 0u;
static volatile uint8_t g_step6_disabled_ph  = 0xFFu;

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

static void tim1_cc_isr(const void *arg)
{
    ARG_UNUSED(arg);

    if (LL_TIM_IsActiveFlag_CC4(TIM1)) {
        LL_TIM_ClearFlag_CC4(TIM1);
        if (g_foc_active) {
            /* TIM1 runs LL_TIM_COUNTERMODE_CENTER_UP, so hardware ONLY sets CC4IF on UP-count
             * (once per 62.5 us PWM period). No racy DIR check needed! */
            hw_esc_sensors_trigger_isr();
        } else {
            g_adc_decim++;
            if (g_adc_decim >= NON_FOC_ADC_DECIM) {
                g_adc_decim = 0u;
                hw_esc_sensors_trigger_isr();
            }
        }
    }
}

static void configure_tim1_edge_aligned(uint32_t freq_hz, uint16_t dt_ns, uint16_t duty_pm)
{
    uint32_t arr = (ESC_SYSCLK_HZ / freq_hz) - 1u;
    uint32_t ccr = (uint32_t)(((uint64_t)(arr + 1u) * (uint64_t)duty_pm) / 1000ULL);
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

    uint32_t ccr4 = (ccr >= 400u) ? ((ccr * 2u) / 5u) : (ccr / 2u);
    if (ccr4 < 120u) {
        ccr4 = (ccr > 40u) ? (ccr - 20u) : 60u;
    }
    LL_TIM_OC_SetMode(TIM1, LL_TIM_CHANNEL_CH4, LL_TIM_OCMODE_FROZEN);
    LL_TIM_OC_EnablePreload(TIM1, LL_TIM_CHANNEL_CH4);
    LL_TIM_OC_SetCompareCH4(TIM1, ccr4);

    LL_TIM_OC_SetDeadTime(TIM1, dtg);
    LL_TIM_SetOffStates(TIM1, LL_TIM_OSSI_ENABLE, LL_TIM_OSSR_ENABLE);
    LL_TIM_DisableAutomaticOutput(TIM1);
    LL_TIM_SetCounter(TIM1, 0u);
    LL_TIM_GenerateEvent_UPDATE(TIM1);
    LL_TIM_ClearFlag_CC4(TIM1);
    g_adc_decim = 0u;
    LL_TIM_EnableIT_CC4(TIM1);
}

int hw_foc_power_init(void)
{
    LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_GPIOA);
    LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_GPIOB);
    LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_TIM1);
    LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_TIM2);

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

    /* Priority 0 (only active in non-FOC PWM/STEP6; FOC uses zero-jitter hardware TIM1->TIM2->ADC1) */
    IRQ_CONNECT(TIM1_CC_IRQn, 0, tim1_cc_isr, NULL, 0);
    irq_enable(TIM1_CC_IRQn);

    memset(&g_applied, 0, sizeof(g_applied));
    g_applied.mode   = ESC_MODE_IDLE;
    g_foc_active        = false;
    g_foc_outputs_en    = false;
    g_step6_disabled_ph = 0xFFu;
    g_initialized    = true;

    hw_foc_power_all_off();
    return 0;
}

bool hw_foc_power_is_foc_active(void)
{
    return g_foc_active;
}

bool hw_foc_power_is_any_active(void)
{
    return g_foc_active || (g_applied.mode != ESC_MODE_IDLE);
}

void hw_foc_power_all_off(void)
{
    if (!g_initialized) {
        return;
    }
    unsigned int key = irq_lock();
    g_foc_active        = false;
    g_foc_outputs_en    = false;
    g_step6_disabled_ph = 0xFFu;
    LL_TIM_DisableIT_CC4(TIM1);
    LL_TIM_ClearFlag_CC4(TIM1);
    LL_TIM_DisableAllOutputs(TIM1);
    LL_TIM_DisableCounter(TIM1);
    LL_TIM_SetTriggerOutput(TIM1, LL_TIM_TRGO_RESET);
    LL_TIM_DisableCounter(TIM2);
    LL_TIM_SetSlaveMode(TIM2, LL_TIM_SLAVEMODE_DISABLED);
    LL_TIM_SetTriggerOutput(TIM2, LL_TIM_TRGO_RESET);
    LL_TIM_CC_DisableChannel(TIM1,
                             LL_TIM_CHANNEL_CH1 | LL_TIM_CHANNEL_CH1N |
                             LL_TIM_CHANNEL_CH2 | LL_TIM_CHANNEL_CH2N |
                             LL_TIM_CHANNEL_CH3 | LL_TIM_CHANNEL_CH3N |
                             LL_TIM_CHANNEL_CH4);
    force_pins_gpio_low();
    memset(&g_applied, 0, sizeof(g_applied));
    g_applied.mode = ESC_MODE_IDLE;
    /* Restore ADC1 to clean software-triggered mode atomically before releasing lock */
    hw_esc_sensors_set_hw_trigger(false);
    irq_unlock(key);
}

void hw_foc_power_foc_start(bool enable_outputs)
{
    if (!g_initialized) {
        return;
    }
    hw_foc_power_all_off();
    k_busy_wait(STATIC_DEADTIME_US);

    uint8_t dtg = esc_tim1_encode_dtg(ESC_PWM_DEFAULT_DT_NS, ESC_SYSCLK_HZ, NULL);

    unsigned int key = irq_lock();
    LL_TIM_SetPrescaler(TIM1, 0u);
    LL_TIM_SetClockDivision(TIM1, LL_TIM_CLOCKDIVISION_DIV1);
    LL_TIM_SetCounterMode(TIM1, LL_TIM_COUNTERMODE_CENTER_UP);
    LL_TIM_SetAutoReload(TIM1, FOC_CENTER_ARR);
    LL_TIM_EnableARRPreload(TIM1);

    uint32_t mid = FOC_CENTER_ARR / 2u; /* 50% duty = zero phase-to-phase voltage */
    for (uint8_t ph = 0u; ph < ESC_PHASE_COUNT; ++ph) {
        uint32_t ch = k_tim_ch[ph];
        LL_TIM_OC_SetMode(TIM1, ch, LL_TIM_OCMODE_PWM1);
        LL_TIM_OC_EnablePreload(TIM1, ch);
        LL_TIM_OC_SetPolarity(TIM1, ch, LL_TIM_OCPOLARITY_HIGH);
        LL_TIM_OC_SetPolarity(TIM1, k_tim_chn[ph], LL_TIM_OCPOLARITY_HIGH);
        LL_TIM_OC_SetIdleState(TIM1, ch, LL_TIM_OCIDLESTATE_LOW);
        LL_TIM_OC_SetIdleState(TIM1, k_tim_chn[ph], LL_TIM_OCIDLESTATE_LOW);
        set_tim1_ccr(ph, mid);

        if (enable_outputs) {
            LL_GPIO_SetPinMode(GPIOA, k_hi_pins[ph], LL_GPIO_MODE_ALTERNATE);
            LL_GPIO_SetPinMode(GPIOB, k_lo_pins[ph], LL_GPIO_MODE_ALTERNATE);
        }
    }

    /* Step A: Configure TIM1 CH4 PWM2 & latch CCR4=2463 via UG BEFORE arming TIM2 slave trigger,
     * so TIM1_TRGO (OC4REF) is guaranteed LOW (CNT=0 < CCR4) with zero spurious initial TIM2 pulse!
     * CC4E stays disabled so PA11 remains strictly USB_DM AF10. */
    LL_TIM_OC_SetMode(TIM1, LL_TIM_CHANNEL_CH4, LL_TIM_OCMODE_PWM2);
    LL_TIM_OC_EnablePreload(TIM1, LL_TIM_CHANNEL_CH4);
    LL_TIM_OC_SetCompareCH4(TIM1, FOC_VALLEY_CCR4);
    LL_TIM_CC_DisableChannel(TIM1, LL_TIM_CHANNEL_CH4);
    LL_TIM_SetTriggerOutput(TIM1, LL_TIM_TRGO_OC4REF);

    LL_TIM_OC_SetDeadTime(TIM1, dtg);
    LL_TIM_SetOffStates(TIM1, LL_TIM_OSSI_ENABLE, LL_TIM_OSSR_ENABLE);
    LL_TIM_DisableAutomaticOutput(TIM1);
    LL_TIM_SetCounter(TIM1, 0u);
    LL_TIM_GenerateEvent_UPDATE(TIM1);
    LL_TIM_ClearFlag_CC4(TIM1);
    LL_TIM_DisableIT_CC4(TIM1); /* Zero TIM1_CC ISR overhead in FOC mode! */

    /* Step B: Configure TIM2 as zero-jitter One-Pulse hardware trigger repeater
     * (TIM1_OC4REF -> ITR0 -> TIM2_TRGO -> ADC1). CC1E stays disabled so PA0 remains strictly analog! */
    LL_TIM_DisableCounter(TIM2);
    LL_TIM_SetPrescaler(TIM2, 0u);
    LL_TIM_SetCounterMode(TIM2, LL_TIM_COUNTERMODE_UP);
    LL_TIM_SetAutoReload(TIM2, 16u);
    LL_TIM_SetOnePulseMode(TIM2, LL_TIM_ONEPULSEMODE_SINGLE);
    LL_TIM_OC_SetMode(TIM2, LL_TIM_CHANNEL_CH1, LL_TIM_OCMODE_PWM2);
    LL_TIM_OC_SetCompareCH1(TIM2, 2u); /* 24 ns delay -> 167 ns clean HIGH pulse on TIM2_TRGO */
    LL_TIM_CC_DisableChannel(TIM2, LL_TIM_CHANNEL_CH1);
    LL_TIM_SetTriggerOutput(TIM2, LL_TIM_TRGO_OC1REF);
    LL_TIM_SetTriggerInput(TIM2, LL_TIM_TS_ITR0); /* RM0368 Table 83: TIM2 ITR0 = TIM1_TRGO */
    LL_TIM_SetCounter(TIM2, 0u);
    LL_TIM_GenerateEvent_UPDATE(TIM2);
    LL_TIM_ClearFlag_UPDATE(TIM2);
    LL_TIM_SetSlaveMode(TIM2, LL_TIM_SLAVEMODE_TRIGGER);

    g_foc_active        = true;
    g_foc_outputs_en    = enable_outputs;
    g_step6_disabled_ph = 0xFFu;
    g_applied.mode      = ESC_MODE_FOC;

    if (enable_outputs) {
        LL_TIM_CC_EnableChannel(TIM1,
                                LL_TIM_CHANNEL_CH1 | LL_TIM_CHANNEL_CH1N |
                                LL_TIM_CHANNEL_CH2 | LL_TIM_CHANNEL_CH2N |
                                LL_TIM_CHANNEL_CH3 | LL_TIM_CHANNEL_CH3N);
    }
    irq_unlock(key);

    /* Arm ADC1 hardware TIM2_TRGO trigger BEFORE starting TIM1 counter so tick 0 hits dead-center */
    hw_esc_sensors_set_hw_trigger(true);

    key = irq_lock();
    if (g_foc_active) {
        LL_TIM_EnableCounter(TIM1);
        if (enable_outputs) {
            LL_TIM_EnableAllOutputs(TIM1);
        }
    }
    irq_unlock(key);
}

void hw_foc_power_set_svpwm_isr(float du, float dv, float dw)
{
    if (!g_foc_active) {
        return;
    }
    const float arr_f = (float)FOC_CENTER_ARR;
    uint32_t    c1    = (uint32_t)(esc_foc_clampf(du, 0.05f, 0.95f) * arr_f + 0.5f);
    uint32_t    c2    = (uint32_t)(esc_foc_clampf(dv, 0.05f, 0.95f) * arr_f + 0.5f);
    uint32_t    c3    = (uint32_t)(esc_foc_clampf(dw, 0.05f, 0.95f) * arr_f + 0.5f);

    if (!g_foc_outputs_en) {
        /* First active tick exiting Passive Flying Start: load CCR1..3 directly into active registers
         * while MOE=0, then enable AF1 + CH1..3N + MOE cleanly with zero 50%-duty braking glitch! */
        LL_TIM_OC_DisablePreload(TIM1, LL_TIM_CHANNEL_CH1);
        LL_TIM_OC_DisablePreload(TIM1, LL_TIM_CHANNEL_CH2);
        LL_TIM_OC_DisablePreload(TIM1, LL_TIM_CHANNEL_CH3);
        LL_TIM_OC_SetCompareCH1(TIM1, c1);
        LL_TIM_OC_SetCompareCH2(TIM1, c2);
        LL_TIM_OC_SetCompareCH3(TIM1, c3);
        LL_TIM_OC_EnablePreload(TIM1, LL_TIM_CHANNEL_CH1);
        LL_TIM_OC_EnablePreload(TIM1, LL_TIM_CHANNEL_CH2);
        LL_TIM_OC_EnablePreload(TIM1, LL_TIM_CHANNEL_CH3);
        for (uint8_t ph = 0u; ph < ESC_PHASE_COUNT; ++ph) {
            LL_GPIO_SetPinMode(GPIOA, k_hi_pins[ph], LL_GPIO_MODE_ALTERNATE);
            LL_GPIO_SetPinMode(GPIOB, k_lo_pins[ph], LL_GPIO_MODE_ALTERNATE);
        }
        LL_TIM_CC_EnableChannel(TIM1,
                                LL_TIM_CHANNEL_CH1 | LL_TIM_CHANNEL_CH1N |
                                LL_TIM_CHANNEL_CH2 | LL_TIM_CHANNEL_CH2N |
                                LL_TIM_CHANNEL_CH3 | LL_TIM_CHANNEL_CH3N);
        LL_TIM_EnableAllOutputs(TIM1);
        g_foc_outputs_en = true;
        return;
    }

    /* Restore any Hi-Z phase disabled by Sensored 6-Step back to full 3-phase SVPWM */
    if (g_step6_disabled_ph < ESC_PHASE_COUNT) {
        uint8_t rp = g_step6_disabled_ph;
        LL_GPIO_SetPinMode(GPIOA, k_hi_pins[rp], LL_GPIO_MODE_ALTERNATE);
        LL_GPIO_SetPinMode(GPIOB, k_lo_pins[rp], LL_GPIO_MODE_ALTERNATE);
        LL_TIM_CC_EnableChannel(TIM1, k_tim_ch[rp] | k_tim_chn[rp]);
        g_step6_disabled_ph = 0xFFu;
    }

    /* CCR preload is enabled -> all 3 channels latch synchronously at TIM1 Update! */
    LL_TIM_OC_SetCompareCH1(TIM1, c1);
    LL_TIM_OC_SetCompareCH2(TIM1, c2);
    LL_TIM_OC_SetCompareCH3(TIM1, c3);
}

void hw_foc_power_set_step6_isr(uint8_t hi_ph, uint8_t lo_ph, float duty)
{
    if (!g_foc_active || hi_ph >= ESC_PHASE_COUNT || lo_ph >= ESC_PHASE_COUNT || hi_ph == lo_ph) {
        return;
    }
    uint8_t  z_ph = (uint8_t)(3u - hi_ph - lo_ph);
    uint32_t c_hi = (uint32_t)(esc_foc_clampf(duty, 0.0f, 0.85f) * (float)FOC_CENTER_ARR + 0.5f);

    /* Preload active phase CCRs: hi_ph = H-PWM/L-freewheel (1202 ns BDTR dead-time), lo_ph = solid LO-ON */
    set_tim1_ccr(hi_ph, c_hi);
    set_tim1_ccr(lo_ph, 0u);
    set_tim1_ccr(z_ph, 0u);

    if (!g_foc_outputs_en) {
        LL_TIM_EnableAllOutputs(TIM1);
        g_foc_outputs_en = true;
    }

    if (z_ph != g_step6_disabled_ph) {
        /* Actively drive floating z_ph gate inputs LOW (<10 ns) and disable TIM1 outputs = hard Hi-Z */
        LL_TIM_CC_DisableChannel(TIM1, k_tim_ch[z_ph] | k_tim_chn[z_ph]);
        LL_GPIO_SetPinMode(GPIOA, k_hi_pins[z_ph], LL_GPIO_MODE_OUTPUT);
        LL_GPIO_SetPinMode(GPIOB, k_lo_pins[z_ph], LL_GPIO_MODE_OUTPUT);

        /* Enable active commutation pair (hi_ph, lo_ph) with hardware BDTR dead-time protection */
        LL_GPIO_SetPinMode(GPIOA, k_hi_pins[hi_ph], LL_GPIO_MODE_ALTERNATE);
        LL_GPIO_SetPinMode(GPIOB, k_lo_pins[hi_ph], LL_GPIO_MODE_ALTERNATE);
        LL_GPIO_SetPinMode(GPIOA, k_hi_pins[lo_ph], LL_GPIO_MODE_ALTERNATE);
        LL_GPIO_SetPinMode(GPIOB, k_lo_pins[lo_ph], LL_GPIO_MODE_ALTERNATE);
        LL_TIM_CC_EnableChannel(TIM1, k_tim_ch[hi_ph] | k_tim_chn[hi_ph] |
                                      k_tim_ch[lo_ph] | k_tim_chn[lo_ph]);
        g_step6_disabled_ph = z_ph;
    }
}

void hw_foc_power_apply(const esc_hw_cmd_t *cmd)
{
    if (!g_initialized || cmd == NULL) {
        return;
    }
    if (cmd->mode == ESC_MODE_IDLE || cmd->mode == ESC_MODE_FAULT) {
        if (g_applied.mode != ESC_MODE_IDLE || g_foc_active) {
            hw_foc_power_all_off();
        }
        return;
    }
    if (cmd->mode == ESC_MODE_FOC) {
        return;
    }
    if (memcmp(&g_applied, cmd, sizeof(g_applied)) == 0) {
        return;
    }

    hw_foc_power_all_off();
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
        configure_tim1_edge_aligned(cmd->pwm_freq_hz, cmd->pwm_dt_ns, cmd->pwm_duty_permille);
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
            configure_tim1_edge_aligned(cmd->pwm_freq_hz, cmd->pwm_dt_ns, cmd->pwm_duty_permille);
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
