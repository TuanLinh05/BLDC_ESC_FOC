/*
 * hw_esc_sensors.c — STM32F401 LL ADC1 + DMA2_Stream0 (8-rank 15-cycle circular scan: PA0..PA7).
 *
 * Timing at ADCCLK = 21 MHz (84 MHz / 4):
 *   - 8 channels x (15 + 12) cycles = 216 cycles = 10.29 us total scan time!
 *   - Leaves ~39.7 us inside the 50 us (20 kHz) FOC period for single-precision FPU FOC ISR.
 *   - Internal VREFINT (IN17, 480 cycles) is sampled once cleanly at boot to calibrate VDDA.
 */

#include "hw_esc_sensors.h"

#include <errno.h>
#include <stddef.h>
#include <stm32f4xx_ll_adc.h>
#include <stm32f4xx_ll_bus.h>
#include <stm32f4xx_ll_dma.h>
#include <stm32f4xx_ll_gpio.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>

#include "esc_sensors_math.h"

#define ZEPHYR_USER_NODE  DT_PATH(zephyr_user)

static const struct gpio_dt_spec g_zcd_u = GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, zcd_u_gpios);
static const struct gpio_dt_spec g_zcd_v = GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, zcd_v_gpios);
static const struct gpio_dt_spec g_zcd_w = GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, zcd_w_gpios);
static const struct gpio_dt_spec g_led   = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);

static volatile uint16_t    g_dma_buf[ESC_ADC_NUM_CH];
static volatile uint16_t    g_ring[4][ESC_ADC_NUM_CH];
static volatile uint8_t     g_ring_idx      = 0u;
static volatile uint32_t    g_dma_seq       = 0u;
static volatile bool        g_adc_busy      = false;
static hw_esc_foc_isr_cb_t  g_foc_cb        = NULL;

static uint32_t g_last_consumed_seq = 0u;
static uint16_t g_vdda_mv           = ESC_ADC_DEFAULT_VDDA_MV;
static bool     g_ready             = false;

static void dma2_stream0_isr(const void *arg)
{
    ARG_UNUSED(arg);

    if (LL_DMA_IsActiveFlag_TC0(DMA2)) {
        LL_DMA_ClearFlag_TC0(DMA2);
        uint16_t local[ESC_ADC_NUM_CH];
        uint8_t  slot = (uint8_t)(g_ring_idx & 3u);
        for (uint8_t ch = 0u; ch < ESC_ADC_NUM_CH; ++ch) {
            uint16_t v       = g_dma_buf[ch];
            uint16_t clamped = (v > ESC_ADC_MAX_RAW) ? ESC_ADC_MAX_RAW : v;
            local[ch]        = clamped;
            g_ring[slot][ch] = clamped;
        }
        g_ring_idx = (uint8_t)((slot + 1u) & 3u);
        g_dma_seq++;
        g_adc_busy = false;

        /* Execute deterministic 20 kHz FOC fast loop right after fresh phase currents arrive */
        if (g_foc_cb != NULL) {
            g_foc_cb(local, g_vdda_mv);
        }
    }
    if (LL_DMA_IsActiveFlag_TE0(DMA2)) {
        LL_DMA_ClearFlag_TE0(DMA2);
        g_adc_busy = false;
    }
    if (LL_ADC_IsActiveFlag_OVR(ADC1)) {
        LL_ADC_ClearFlag_OVR(ADC1);
        g_adc_busy = false;
    }
}

static void calibrate_vdda_once_at_boot(void)
{
    /* Single blocking 4-sample VREFINT measurement BEFORE DMA scan starts */
    LL_ADC_Disable(ADC1);
    LL_ADC_SetCommonPathInternalCh(__LL_ADC_COMMON_INSTANCE(ADC1), LL_ADC_PATH_INTERNAL_VREFINT);
    LL_ADC_SetSequencersScanMode(ADC1, LL_ADC_SEQ_SCAN_DISABLE);
    LL_ADC_REG_SetSequencerLength(ADC1, LL_ADC_REG_SEQ_SCAN_DISABLE);
    LL_ADC_REG_SetDMATransfer(ADC1, LL_ADC_REG_DMA_TRANSFER_NONE);
    LL_ADC_REG_SetSequencerRanks(ADC1, LL_ADC_REG_RANK_1, LL_ADC_CHANNEL_VREFINT);
    LL_ADC_SetChannelSamplingTime(ADC1, LL_ADC_CHANNEL_VREFINT, LL_ADC_SAMPLINGTIME_480CYCLES);
    LL_ADC_Enable(ADC1);
    k_busy_wait(25u);

    uint32_t sum = 0u;
    uint32_t ok  = 0u;
    for (uint8_t k = 0u; k < 4u; ++k) {
        LL_ADC_ClearFlag_EOCS(ADC1);
        LL_ADC_REG_StartConversionSWStart(ADC1);
        for (uint32_t w = 0u; w < 500u; ++w) {
            if (LL_ADC_IsActiveFlag_EOCS(ADC1)) {
                sum += LL_ADC_REG_ReadConversionData12(ADC1);
                ok++;
                break;
            }
            k_busy_wait(1u);
        }
    }
    LL_ADC_Disable(ADC1);

    if (ok == 4u) {
        uint16_t vref_raw = (uint16_t)((sum + 2u) / 4u);
        if (vref_raw >= 800u && vref_raw <= 2500u) {
            uint16_t vref_cal = *VREFINT_CAL_ADDR;
            if (vref_cal < 1100u || vref_cal > 1900u) {
                vref_cal = 1495u;
            }
            uint32_t mv = ((uint32_t)VREFINT_CAL_VREF * (uint32_t)vref_cal + ((uint32_t)vref_raw / 2u)) /
                          (uint32_t)vref_raw;
            if (mv >= 2700u && mv <= 3600u) {
                g_vdda_mv = (uint16_t)mv;
            }
        }
    }
}

static bool trigger_and_wait_one_scan(void)
{
    uint32_t     seq_before = g_dma_seq;
    unsigned int key        = irq_lock();
    if (!g_adc_busy) {
        if (LL_ADC_IsActiveFlag_OVR(ADC1)) {
            LL_ADC_ClearFlag_OVR(ADC1);
        }
        g_adc_busy = true;
        LL_ADC_REG_StartConversionSWStart(ADC1);
    }
    irq_unlock(key);

    for (uint32_t wait = 0u; wait < 300u; ++wait) {
        if (g_dma_seq != seq_before) {
            return true;
        }
        k_busy_wait(2u);
    }
    g_adc_busy = false;
    return false;
}

int hw_esc_sensors_init(hw_esc_foc_isr_cb_t foc_cb)
{
    g_foc_cb = foc_cb;

    if (!gpio_is_ready_dt(&g_zcd_u) || !gpio_is_ready_dt(&g_zcd_v) ||
        !gpio_is_ready_dt(&g_zcd_w) || !gpio_is_ready_dt(&g_led)) {
        return -ENODEV;
    }

    (void)gpio_pin_configure_dt(&g_zcd_u, GPIO_INPUT);
    (void)gpio_pin_configure_dt(&g_zcd_v, GPIO_INPUT);
    (void)gpio_pin_configure_dt(&g_zcd_w, GPIO_INPUT);
    (void)gpio_pin_configure_dt(&g_led, GPIO_OUTPUT_INACTIVE);

    LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_GPIOA);
    LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_GPIOB);
    LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_DMA2);
    LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_ADC1);

    static const uint32_t k_adc_pins[ESC_ADC_NUM_CH] = {
        LL_GPIO_PIN_0, LL_GPIO_PIN_1, LL_GPIO_PIN_2, LL_GPIO_PIN_3,
        LL_GPIO_PIN_4, LL_GPIO_PIN_5, LL_GPIO_PIN_6, LL_GPIO_PIN_7,
    };
    for (uint8_t i = 0u; i < ESC_ADC_NUM_CH; ++i) {
        LL_GPIO_SetPinMode(GPIOA, k_adc_pins[i], LL_GPIO_MODE_ANALOG);
        LL_GPIO_SetPinPull(GPIOA, k_adc_pins[i], LL_GPIO_PULL_NO);
    }

    LL_ADC_SetCommonClock(__LL_ADC_COMMON_INSTANCE(ADC1), LL_ADC_CLOCK_SYNC_PCLK_DIV4);
    LL_ADC_SetResolution(ADC1, LL_ADC_RESOLUTION_12B);
    LL_ADC_SetDataAlignment(ADC1, LL_ADC_DATA_ALIGN_RIGHT);
    LL_ADC_REG_SetTriggerSource(ADC1, LL_ADC_REG_TRIG_SOFTWARE);
    LL_ADC_REG_SetContinuousMode(ADC1, LL_ADC_REG_CONV_SINGLE);

    /* Measure exact factory-calibrated VDDA once while IDLE */
    calibrate_vdda_once_at_boot();

    /* Configure DMA2 Stream 0 (Channel 0 = ADC1) for 8-rank fast circular scan */
    LL_DMA_DisableStream(DMA2, LL_DMA_STREAM_0);
    while (LL_DMA_IsEnabledStream(DMA2, LL_DMA_STREAM_0)) {
    }
    LL_DMA_ClearFlag_TC0(DMA2);
    LL_DMA_ClearFlag_HT0(DMA2);
    LL_DMA_ClearFlag_TE0(DMA2);
    LL_DMA_ClearFlag_DME0(DMA2);
    LL_DMA_ClearFlag_FE0(DMA2);

    LL_DMA_SetChannelSelection(DMA2, LL_DMA_STREAM_0, LL_DMA_CHANNEL_0);
    LL_DMA_SetDataTransferDirection(DMA2, LL_DMA_STREAM_0, LL_DMA_DIRECTION_PERIPH_TO_MEMORY);
    LL_DMA_SetStreamPriorityLevel(DMA2, LL_DMA_STREAM_0, LL_DMA_PRIORITY_VERYHIGH);
    LL_DMA_SetMode(DMA2, LL_DMA_STREAM_0, LL_DMA_MODE_CIRCULAR);
    LL_DMA_SetPeriphIncMode(DMA2, LL_DMA_STREAM_0, LL_DMA_PERIPH_NOINCREMENT);
    LL_DMA_SetMemoryIncMode(DMA2, LL_DMA_STREAM_0, LL_DMA_MEMORY_INCREMENT);
    LL_DMA_SetPeriphSize(DMA2, LL_DMA_STREAM_0, LL_DMA_PDATAALIGN_HALFWORD);
    LL_DMA_SetMemorySize(DMA2, LL_DMA_STREAM_0, LL_DMA_MDATAALIGN_HALFWORD);
    LL_DMA_DisableFifoMode(DMA2, LL_DMA_STREAM_0);
    LL_DMA_ConfigAddresses(
        DMA2, LL_DMA_STREAM_0,
        LL_ADC_DMA_GetRegAddr(ADC1, LL_ADC_DMA_REG_REGULAR_DATA),
        (uint32_t)(uintptr_t)g_dma_buf,
        LL_DMA_DIRECTION_PERIPH_TO_MEMORY);
    LL_DMA_SetDataLength(DMA2, LL_DMA_STREAM_0, ESC_ADC_NUM_CH);
    LL_DMA_EnableIT_TC(DMA2, LL_DMA_STREAM_0);
    LL_DMA_EnableIT_TE(DMA2, LL_DMA_STREAM_0);

    /* Same prio (1) as TIM1_CC -> zero preemption race between TIM1 trigger and FOC DMA ISR */
    IRQ_CONNECT(DMA2_Stream0_IRQn, 1, dma2_stream0_isr, NULL, 0);
    irq_enable(DMA2_Stream0_IRQn);
    LL_DMA_EnableStream(DMA2, LL_DMA_STREAM_0);

    LL_ADC_SetSequencersScanMode(ADC1, LL_ADC_SEQ_SCAN_ENABLE);
    LL_ADC_REG_SetDMATransfer(ADC1, LL_ADC_REG_DMA_TRANSFER_UNLIMITED);
    LL_ADC_REG_SetSequencerLength(ADC1, LL_ADC_REG_SEQ_SCAN_ENABLE_8RANKS);

    static const uint32_t k_ranks[ESC_ADC_NUM_CH] = {
        LL_ADC_REG_RANK_1, LL_ADC_REG_RANK_2, LL_ADC_REG_RANK_3, LL_ADC_REG_RANK_4,
        LL_ADC_REG_RANK_5, LL_ADC_REG_RANK_6, LL_ADC_REG_RANK_7, LL_ADC_REG_RANK_8,
    };
    static const uint32_t k_channels[ESC_ADC_NUM_CH] = {
        LL_ADC_CHANNEL_0, LL_ADC_CHANNEL_1, LL_ADC_CHANNEL_2, LL_ADC_CHANNEL_3,
        LL_ADC_CHANNEL_4, LL_ADC_CHANNEL_5, LL_ADC_CHANNEL_6, LL_ADC_CHANNEL_7,
    };
    for (uint8_t r = 0u; r < ESC_ADC_NUM_CH; ++r) {
        LL_ADC_REG_SetSequencerRanks(ADC1, k_ranks[r], k_channels[r]);
        LL_ADC_SetChannelSamplingTime(ADC1, k_channels[r], LL_ADC_SAMPLINGTIME_15CYCLES);
    }

    LL_ADC_Enable(ADC1);
    k_busy_wait(15u);

    for (uint8_t k = 0u; k < 4u; ++k) {
        (void)trigger_and_wait_one_scan();
    }
    g_last_consumed_seq = g_dma_seq;
    g_ready             = true;
    return 0;
}

void hw_esc_sensors_trigger_isr(void)
{
    if (!g_ready || g_adc_busy) {
        return;
    }
    if (LL_ADC_IsActiveFlag_OVR(ADC1)) {
        LL_ADC_ClearFlag_OVR(ADC1);
    }
    g_adc_busy = true;
    LL_ADC_REG_StartConversionSWStart(ADC1);
}

int hw_esc_sensors_sample(esc_raw_sample_t *out)
{
    if (out == NULL || !g_ready) {
        return -EINVAL;
    }
    if (g_dma_seq == g_last_consumed_seq) {
        for (uint8_t k = 0u; k < 4u; ++k) {
            (void)trigger_and_wait_one_scan();
        }
    }
    g_last_consumed_seq = g_dma_seq;

    uint16_t     snap[4][ESC_ADC_NUM_CH];
    unsigned int key = irq_lock();
    for (uint8_t s = 0u; s < 4u; ++s) {
        for (uint8_t ch = 0u; ch < ESC_ADC_NUM_CH; ++ch) {
            snap[s][ch] = g_ring[s][ch];
        }
    }
    irq_unlock(key);

    for (uint8_t ch = 0u; ch < ESC_ADC_NUM_CH; ++ch) {
        uint16_t burst[4] = {snap[0][ch], snap[1][ch], snap[2][ch], snap[3][ch]};
        out->raw[ch]      = esc_adc_trimmed_mean4(burst);
    }
    out->vdda_mv  = g_vdda_mv;
    out->zcd_mask = hw_esc_zcd_read_fast();
    return 0;
}

uint8_t hw_esc_zcd_read_fast(void)
{
    uint32_t idr  = GPIOB->IDR;
    uint8_t  mask = 0u;
    if ((idr & (1u << 1)) != 0u) {
        mask |= (1u << 0);
    }
    if ((idr & (1u << 8)) != 0u) {
        mask |= (1u << 1);
    }
    if ((idr & (1u << 9)) != 0u) {
        mask |= (1u << 2);
    }
    return mask;
}

void hw_esc_led_set(uint8_t on)
{
    if (!g_ready) {
        return;
    }
    (void)gpio_pin_set_dt(&g_led, (on != 0u) ? 1 : 0);
}
