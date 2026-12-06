/*
 * hw_esc_sensors.c — STM32F401 LL ADC1 + DMA2_Stream0 (Channel 0, 9-rank circular scan:
 *                    PA0..PA7 + IN17 VREFINT), fast GPIOB->IDR ZCD reader, and PC13 LED.
 *
 * When TIM1 is running (PWM / STEP6 / Sensorless), TIM1_CC4 ISR calls
 * hw_esc_sensors_trigger_isr() at 2 kHz right inside the PWM-ON window so current samples
 * are phase-locked and free from stroboscopic switching aliasing.
 * When TIM1 is idle (Stage 1 / STATIC), hw_esc_sensors_sample() runs 4 clean SW-triggered
 * DMA scans on demand.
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

#define ZEPHYR_USER_NODE   DT_PATH(zephyr_user)
#define ADC_DMA_NUM_RANKS  9u /* PA0..PA7 (0..7) + IN17 VREFINT (8) */

static const struct gpio_dt_spec g_zcd_u = GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, zcd_u_gpios);
static const struct gpio_dt_spec g_zcd_v = GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, zcd_v_gpios);
static const struct gpio_dt_spec g_zcd_w = GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, zcd_w_gpios);
static const struct gpio_dt_spec g_led   = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);

static volatile uint16_t g_dma_buf[ADC_DMA_NUM_RANKS];
static volatile uint16_t g_ring[4][ESC_ADC_NUM_CH];
static volatile uint8_t  g_ring_idx      = 0u;
static volatile uint16_t g_vref_raw      = 1495u;
static volatile uint32_t g_dma_seq       = 0u;
static volatile bool     g_adc_busy      = false;

static uint32_t g_last_consumed_seq = 0u;
static uint16_t g_vdda_mv           = ESC_ADC_DEFAULT_VDDA_MV;
static bool     g_ready             = false;

static void dma2_stream0_isr(const void *arg)
{
    ARG_UNUSED(arg);

    if (LL_DMA_IsActiveFlag_TC0(DMA2)) {
        LL_DMA_ClearFlag_TC0(DMA2);
        uint8_t slot = (uint8_t)(g_ring_idx & 3u);
        for (uint8_t ch = 0u; ch < ESC_ADC_NUM_CH; ++ch) {
            uint16_t v = g_dma_buf[ch];
            g_ring[slot][ch] = (v > ESC_ADC_MAX_RAW) ? ESC_ADC_MAX_RAW : v;
        }
        g_vref_raw = g_dma_buf[8];
        g_ring_idx = (uint8_t)((slot + 1u) & 3u);
        g_dma_seq++;
        g_adc_busy = false;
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

static void update_vdda_from_vref(uint16_t vref_raw)
{
    if (vref_raw < 800u || vref_raw > 2500u) {
        return;
    }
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

static bool trigger_and_wait_one_scan(void)
{
    uint32_t seq_before = g_dma_seq;
    unsigned int key = irq_lock();
    if (!g_adc_busy) {
        if (LL_ADC_IsActiveFlag_OVR(ADC1)) {
            LL_ADC_ClearFlag_OVR(ADC1);
        }
        g_adc_busy = true;
        LL_ADC_REG_StartConversionSWStart(ADC1);
    }
    irq_unlock(key);

    for (uint32_t wait = 0u; wait < 400u; ++wait) {
        if (g_dma_seq != seq_before) {
            return true;
        }
        k_busy_wait(2u);
    }
    g_adc_busy = false;
    return false;
}

int hw_esc_sensors_init(void)
{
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

    /* Configure PA0..PA7 strictly as Analog, NO PULL (PA0 shares KEY button on BlackPill!) */
    static const uint32_t k_adc_pins[ESC_ADC_NUM_CH] = {
        LL_GPIO_PIN_0, LL_GPIO_PIN_1, LL_GPIO_PIN_2, LL_GPIO_PIN_3,
        LL_GPIO_PIN_4, LL_GPIO_PIN_5, LL_GPIO_PIN_6, LL_GPIO_PIN_7,
    };
    for (uint8_t i = 0u; i < ESC_ADC_NUM_CH; ++i) {
        LL_GPIO_SetPinMode(GPIOA, k_adc_pins[i], LL_GPIO_MODE_ANALOG);
        LL_GPIO_SetPinPull(GPIOA, k_adc_pins[i], LL_GPIO_PULL_NO);
    }

    /* Reset DMA2 Stream 0 (Channel 0 = ADC1 on STM32F401) */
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
    LL_DMA_SetStreamPriorityLevel(DMA2, LL_DMA_STREAM_0, LL_DMA_PRIORITY_HIGH);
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
    LL_DMA_SetDataLength(DMA2, LL_DMA_STREAM_0, ADC_DMA_NUM_RANKS);
    LL_DMA_EnableIT_TC(DMA2, LL_DMA_STREAM_0);
    LL_DMA_EnableIT_TE(DMA2, LL_DMA_STREAM_0);

    IRQ_CONNECT(DMA2_Stream0_IRQn, 2, dma2_stream0_isr, NULL, 0);
    irq_enable(DMA2_Stream0_IRQn);
    LL_DMA_EnableStream(DMA2, LL_DMA_STREAM_0);

    /* Configure ADC1: 12-bit, ADCCLK = 84 / 4 = 21 MHz, 9-rank scan + DMA Unlimited */
    LL_ADC_Disable(ADC1);
    LL_ADC_SetCommonClock(__LL_ADC_COMMON_INSTANCE(ADC1), LL_ADC_CLOCK_SYNC_PCLK_DIV4);
    LL_ADC_SetCommonPathInternalCh(__LL_ADC_COMMON_INSTANCE(ADC1), LL_ADC_PATH_INTERNAL_VREFINT);

    LL_ADC_SetResolution(ADC1, LL_ADC_RESOLUTION_12B);
    LL_ADC_SetDataAlignment(ADC1, LL_ADC_DATA_ALIGN_RIGHT);
    LL_ADC_SetSequencersScanMode(ADC1, LL_ADC_SEQ_SCAN_ENABLE);
    LL_ADC_REG_SetTriggerSource(ADC1, LL_ADC_REG_TRIG_SOFTWARE);
    LL_ADC_REG_SetContinuousMode(ADC1, LL_ADC_REG_CONV_SINGLE);
    LL_ADC_REG_SetDMATransfer(ADC1, LL_ADC_REG_DMA_TRANSFER_UNLIMITED);
    LL_ADC_REG_SetSequencerLength(ADC1, LL_ADC_REG_SEQ_SCAN_ENABLE_9RANKS);

    static const uint32_t k_ranks[ADC_DMA_NUM_RANKS] = {
        LL_ADC_REG_RANK_1, LL_ADC_REG_RANK_2, LL_ADC_REG_RANK_3,
        LL_ADC_REG_RANK_4, LL_ADC_REG_RANK_5, LL_ADC_REG_RANK_6,
        LL_ADC_REG_RANK_7, LL_ADC_REG_RANK_8, LL_ADC_REG_RANK_9,
    };
    static const uint32_t k_channels[ADC_DMA_NUM_RANKS] = {
        LL_ADC_CHANNEL_0, LL_ADC_CHANNEL_1, LL_ADC_CHANNEL_2, LL_ADC_CHANNEL_3,
        LL_ADC_CHANNEL_4, LL_ADC_CHANNEL_5, LL_ADC_CHANNEL_6, LL_ADC_CHANNEL_7,
        LL_ADC_CHANNEL_VREFINT,
    };

    for (uint8_t r = 0u; r < ADC_DMA_NUM_RANKS; ++r) {
        LL_ADC_REG_SetSequencerRanks(ADC1, k_ranks[r], k_channels[r]);
    }
    /* Fast 15-cycle sampling (1.286 us/ch, 5.14 us for all 4 low-Z INA240 channels) so PA0..PA3
     * finish cleanly inside PWM-ON windows across 15-25%+ duty without hitting the turn-off edge;
     * 56 cycles on higher-Z voltage dividers; 480 cycles on internal VREFINT. */
    for (uint8_t ch = 0u; ch < 4u; ++ch) {
        LL_ADC_SetChannelSamplingTime(ADC1, k_channels[ch], LL_ADC_SAMPLINGTIME_15CYCLES);
    }
    for (uint8_t ch = 4u; ch < 8u; ++ch) {
        LL_ADC_SetChannelSamplingTime(ADC1, k_channels[ch], LL_ADC_SAMPLINGTIME_56CYCLES);
    }
    LL_ADC_SetChannelSamplingTime(ADC1, LL_ADC_CHANNEL_VREFINT, LL_ADC_SAMPLINGTIME_480CYCLES);

    LL_ADC_Enable(ADC1);
    k_busy_wait(20u); /* Wait t_STAB + VREFINT wakeup (>10 us) */

    /* Prime 4-slot rolling ring buffer and initial VDDA measurement */
    for (uint8_t k = 0u; k < 4u; ++k) {
        (void)trigger_and_wait_one_scan();
    }
    update_vdda_from_vref(g_vref_raw);
    g_last_consumed_seq = g_dma_seq;
    g_ready = true;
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

int hw_esc_sensors_sample(esc_raw_sample_t *out, bool refresh_vdda)
{
    if (out == NULL || !g_ready) {
        return -EINVAL;
    }

    /* If TIM1_CC4 is not actively streaming DMA frames (IDLE / STATIC mode),
     * run 4 fresh software-triggered DMA scans now. */
    if (g_dma_seq == g_last_consumed_seq) {
        for (uint8_t k = 0u; k < 4u; ++k) {
            (void)trigger_and_wait_one_scan();
        }
    }
    g_last_consumed_seq = g_dma_seq;

    uint16_t snap[4][ESC_ADC_NUM_CH];
    uint16_t vref_snap;
    unsigned int key = irq_lock();
    for (uint8_t s = 0u; s < 4u; ++s) {
        for (uint8_t ch = 0u; ch < ESC_ADC_NUM_CH; ++ch) {
            snap[s][ch] = g_ring[s][ch];
        }
    }
    vref_snap = g_vref_raw;
    irq_unlock(key);

    if (refresh_vdda) {
        update_vdda_from_vref(vref_snap);
    }

    for (uint8_t ch = 0u; ch < ESC_ADC_NUM_CH; ++ch) {
        uint16_t burst[4] = {snap[0][ch], snap[1][ch], snap[2][ch], snap[3][ch]};
        out->raw[ch] = esc_adc_trimmed_mean4(burst);
    }
    out->vdda_mv  = g_vdda_mv;
    out->zcd_mask = hw_esc_zcd_read_fast();
    return 0;
}

uint8_t hw_esc_zcd_read_fast(void)
{
    uint32_t idr = GPIOB->IDR;
    uint8_t mask = 0u;
    if ((idr & (1u << 1)) != 0u) {
        mask |= (1u << 0); /* PB1 = ZCD_U */
    }
    if ((idr & (1u << 8)) != 0u) {
        mask |= (1u << 1); /* PB8 = ZCD_V */
    }
    if ((idr & (1u << 9)) != 0u) {
        mask |= (1u << 2); /* PB9 = ZCD_W */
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
