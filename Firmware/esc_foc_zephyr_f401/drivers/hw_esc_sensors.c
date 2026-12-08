/*
 * hw_esc_sensors.c — STM32F401 LL ADC1 + DMA2_Stream0 (8-rank 15-cycle circular scan: PA0..PA7).
 *
 * v3.5 Zero-Jitter Hardware Trigger & DWT Cycle Profiler:
 *   - FOC mode: ADC1 is triggered directly in hardware by TIM2_TRGO (bridged from TIM1_OC4REF
 *     at CCR4=2463 via ITR0 One-Pulse Mode -> 0 ns CPU jitter, dead-centered in (0,0,0) valley!).
 *   - DMA2_Stream0 TC IRQ runs at NVIC priority 0 (higher than USB OTG_FS prio 5).
 *   - Timing at ADCCLK = 21 MHz (84 MHz / 4):
 *       I_U..I_W (ranks 1..3) = 3 x 27 = 81 cycles = 3.86 us (+/-1.93 us around ARR peak).
 *       Full 8-ch scan        = 8 x 27 = 216 cycles = 10.29 us, leaving 52.2 us in 62.5 us period.
 *   - Cortex-M4 DWT->CYCCNT measures exact FOC ISR execution time (0.1 us) + overrun counter.
 */

#include "hw_esc_sensors.h"

#include <errno.h>
#include <stddef.h>
#include <stm32f4xx.h>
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

#define ZEPHYR_USER_NODE          DT_PATH(zephyr_user)
#define FOC_ISR_BUDGET_CYCLES     3360u /* 40.0 us @ 84 MHz warning budget (64% of 62.5 us period) */
#define FOC_ISR_HARD_LIMIT_CYCLES 4620u /* 55.0 us @ 84 MHz hard safety ceiling (below 62.5 us cliff!) */
#define FOC_ISR_HARD_TRIP_TICKS   8u    /* 8 consecutive >55 us ticks (0.5 ms) -> immediate FET cutoff! */

static const struct gpio_dt_spec g_zcd_u = GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, zcd_u_gpios);
static const struct gpio_dt_spec g_zcd_v = GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, zcd_v_gpios);
static const struct gpio_dt_spec g_zcd_w = GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, zcd_w_gpios);
static const struct gpio_dt_spec g_led   = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);

static volatile uint16_t    g_dma_buf[ESC_ADC_NUM_CH];
static volatile uint16_t    g_ring[4][ESC_ADC_NUM_CH];
static volatile uint8_t     g_ring_idx       = 0u;
static volatile uint32_t    g_dma_seq        = 0u;
static volatile bool        g_adc_busy       = false;
static volatile bool        g_hw_trig_active = false;
static hw_esc_foc_isr_cb_t  g_foc_cb         = NULL;

/* Cortex-M4 DWT cycle profiler telemetry */
static volatile uint16_t    g_isr_last_us_x10     = 0u;
static volatile uint16_t    g_isr_max_us_x10      = 0u;
static volatile uint32_t    g_isr_overruns        = 0u;
static volatile uint8_t     g_isr_hard_consec     = 0u;
static volatile bool        g_isr_hard_fault      = false;
static uint32_t             g_perf_prev_seq       = 0u;
static uint32_t             g_perf_prev_ms        = 0u;
static uint32_t             g_perf_rate_hz        = 0u;

static uint32_t g_last_consumed_seq = 0u;
static uint8_t  g_hw_stale_ticks    = 0u;
static uint16_t g_vdda_mv           = ESC_ADC_DEFAULT_VDDA_MV;
static bool     g_ready             = false;

static void init_dwt_cycle_counter(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0u;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static void dma2_stream0_isr(const void *arg)
{
    ARG_UNUSED(arg);
    uint32_t t0 = DWT->CYCCNT;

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

        /* Execute deterministic priority-0 16 kHz FOC fast loop right after fresh currents arrive */
        if (g_foc_cb != NULL) {
            g_foc_cb(local, g_vdda_mv);
        }

        uint32_t dt_cyc = DWT->CYCCNT - t0;
        uint32_t us_x10 = (dt_cyc * 10u + 42u) / 84u;
        if (us_x10 > 65535u) {
            us_x10 = 65535u;
        }
        g_isr_last_us_x10 = (uint16_t)us_x10;
        if ((uint16_t)us_x10 > g_isr_max_us_x10) {
            g_isr_max_us_x10 = (uint16_t)us_x10;
        }
        if (dt_cyc > FOC_ISR_BUDGET_CYCLES) {
            g_isr_overruns++;
        }
        if (g_hw_trig_active && dt_cyc > FOC_ISR_HARD_LIMIT_CYCLES) {
            if (g_isr_hard_consec < FOC_ISR_HARD_TRIP_TICKS) {
                g_isr_hard_consec++;
            }
            if (g_isr_hard_consec >= FOC_ISR_HARD_TRIP_TICKS) {
                g_isr_hard_fault = true;
            }
        } else {
            g_isr_hard_consec = 0u;
        }
    }
    if (LL_DMA_IsActiveFlag_TE0(DMA2)) {
        LL_DMA_ClearFlag_TE0(DMA2);
        g_adc_busy = false;
        g_isr_overruns++;
        if (g_hw_trig_active) {
            g_isr_hard_fault = true;
        }
    }
    if (LL_ADC_IsActiveFlag_OVR(ADC1)) {
        LL_ADC_ClearFlag_OVR(ADC1);
        g_adc_busy = false;
        g_isr_overruns++;
        if (g_hw_trig_active) {
            g_isr_hard_fault = true;
        }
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
    if (g_hw_trig_active) {
        irq_unlock(key);
        return true;
    }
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
    init_dwt_cycle_counter();
    /* Explicitly ensure STM32F401 ART Flash Prefetch + I-Cache + D-Cache are active */
    FLASH->ACR |= (FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN);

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

    /* Priority 0 (highest Zephyr IRQ, strictly above USB OTG_FS prio 5) -> zero preemption! */
    IRQ_CONNECT(DMA2_Stream0_IRQn, 0, dma2_stream0_isr, NULL, 0);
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
    g_perf_prev_seq     = g_dma_seq;
    g_perf_prev_ms      = k_uptime_get_32();
    g_ready             = true;
    return 0;
}

static void reset_adc1_dma_locked(bool enable_hw_trig)
{
    /* Stop any external trigger and disable ADC1 to abort any in-flight scan & reset rank to 0 */
    CLEAR_BIT(ADC1->CR2, ADC_CR2_EXTEN);
    LL_ADC_REG_SetTriggerSource(ADC1, LL_ADC_REG_TRIG_SOFTWARE);
    LL_ADC_Disable(ADC1);

    /* RM0368 §11.8.1 + §9.3.17: clear ADC_CR2_DMA, stop DMA stream, clear ALL 5 stream flags,
     * reload NDTR=8, clear ADC OVR/EOC, then re-arm DMA + ADC1 cleanly so channels never shift! */
    LL_ADC_REG_SetDMATransfer(ADC1, LL_ADC_REG_DMA_TRANSFER_NONE);
    LL_DMA_DisableStream(DMA2, LL_DMA_STREAM_0);
    for (uint32_t w = 0u; w < 2000u && LL_DMA_IsEnabledStream(DMA2, LL_DMA_STREAM_0); ++w) {
    }
    LL_DMA_ClearFlag_TC0(DMA2);
    LL_DMA_ClearFlag_HT0(DMA2);
    LL_DMA_ClearFlag_TE0(DMA2);
    LL_DMA_ClearFlag_DME0(DMA2);
    LL_DMA_ClearFlag_FE0(DMA2);
    LL_DMA_SetDataLength(DMA2, LL_DMA_STREAM_0, ESC_ADC_NUM_CH);

    if (LL_ADC_IsActiveFlag_OVR(ADC1)) {
        LL_ADC_ClearFlag_OVR(ADC1);
    }
    if (LL_ADC_IsActiveFlag_EOCS(ADC1)) {
        LL_ADC_ClearFlag_EOCS(ADC1);
    }
    (void)ADC1->DR;

    LL_ADC_REG_SetDMATransfer(ADC1, LL_ADC_REG_DMA_TRANSFER_UNLIMITED);
    LL_DMA_EnableStream(DMA2, LL_DMA_STREAM_0);
    LL_ADC_Enable(ADC1);
    k_busy_wait(15u); /* >= t_STAB (3 us max on STM32F401) */

    if (enable_hw_trig) {
        LL_ADC_REG_SetTriggerSource(ADC1, LL_ADC_REG_TRIG_EXT_TIM2_TRGO);
        LL_ADC_REG_StartConversionExtTrig(ADC1, LL_ADC_REG_TRIG_EXT_RISING);
        g_hw_trig_active = true;
    } else {
        LL_ADC_REG_SetTriggerSource(ADC1, LL_ADC_REG_TRIG_SOFTWARE);
        g_hw_trig_active = false;
    }
    g_hw_stale_ticks  = 0u;
    g_adc_busy        = false;
    g_isr_hard_consec = 0u;
    if (enable_hw_trig) {
        g_isr_hard_fault = false;
    }
}

void hw_esc_sensors_set_hw_trigger(bool enable)
{
    if (!g_ready) {
        return;
    }
    unsigned int key = irq_lock();
    reset_adc1_dma_locked(enable);
    irq_unlock(key);
}

void hw_esc_sensors_trigger_isr(void)
{
    if (!g_ready || g_adc_busy || g_hw_trig_active) {
        return;
    }
    if (LL_ADC_IsActiveFlag_OVR(ADC1)) {
        reset_adc1_dma_locked(false);
    }
    g_adc_busy = true;
    LL_ADC_REG_StartConversionSWStart(ADC1);
}

int hw_esc_sensors_sample(esc_raw_sample_t *out)
{
    if (out == NULL || !g_ready) {
        return -EINVAL;
    }
    if (g_hw_trig_active) {
        bool ovr = (LL_ADC_IsActiveFlag_OVR(ADC1) != 0u) || g_isr_hard_fault;
        if (ovr || g_dma_seq == g_last_consumed_seq) {
            if (ovr || (++g_hw_stale_ticks >= 2u)) {
                /* ADC1 OVR, hard ISR overrun (>55 us x8), or stalled DMA chain: cut & latch fault! */
                g_isr_overruns++;
                g_isr_hard_fault = false;
                hw_esc_sensors_set_hw_trigger(false);
                return -EIO;
            }
        } else {
            g_hw_stale_ticks = 0u;
        }
    } else if (g_dma_seq == g_last_consumed_seq) {
        if (LL_ADC_IsActiveFlag_OVR(ADC1)) {
            hw_esc_sensors_set_hw_trigger(false);
        }
        for (uint8_t k = 0u; k < 4u; ++k) {
            if (!trigger_and_wait_one_scan()) {
                hw_esc_sensors_set_hw_trigger(false);
                return -EIO;
            }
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

void hw_esc_sensors_get_perf(bool reset, esc_perf_stats_t *out)
{
    uint32_t now_ms = k_uptime_get_32();
    uint32_t seq    = g_dma_seq;
    uint32_t dt_ms  = now_ms - g_perf_prev_ms;
    if (dt_ms >= 50u) {
        uint32_t dseq    = seq - g_perf_prev_seq;
        g_perf_rate_hz   = (uint32_t)(((uint64_t)dseq * 1000ULL) / (uint64_t)dt_ms);
        g_perf_prev_seq  = seq;
        g_perf_prev_ms   = now_ms;
    }

    if (out != NULL) {
        out->isr_last_us_x10 = g_isr_last_us_x10;
        out->isr_max_us_x10  = g_isr_max_us_x10;
        out->isr_overruns    = g_isr_overruns;
        out->dma_rate_hz     = g_perf_rate_hz;
    }
    if (reset) {
        unsigned int key = irq_lock();
        g_isr_max_us_x10 = g_isr_last_us_x10;
        g_isr_overruns   = 0u;
        irq_unlock(key);
    }
}

bool hw_esc_sensors_consume_hard_overrun(void)
{
    if (!g_isr_hard_fault) {
        return false;
    }
    g_isr_hard_fault = false;
    return true;
}

uint32_t hw_esc_sensors_get_cycles(void)
{
    return DWT->CYCCNT;
}

uint32_t hw_esc_sensors_get_flash_acr(void)
{
    return FLASH->ACR;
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
