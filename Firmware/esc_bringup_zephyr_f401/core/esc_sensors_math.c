#include "esc_sensors_math.h"

#include <stddef.h>

static uint16_t raw_to_mv(uint16_t raw, uint16_t vdda_mv)
{
    uint32_t clamped = (raw > ESC_ADC_MAX_RAW) ? ESC_ADC_MAX_RAW : (uint32_t)raw;
    uint32_t eff_vdda = (vdda_mv >= 2500u && vdda_mv <= 3800u)
                            ? (uint32_t)vdda_mv
                            : ESC_ADC_DEFAULT_VDDA_MV;
    return (uint16_t)((clamped * eff_vdda + (ESC_ADC_MAX_RAW / 2u)) / ESC_ADC_MAX_RAW);
}

uint16_t esc_adc_trimmed_mean4(const uint16_t samples[4])
{
    if (samples == NULL) {
        return 0u;
    }

    uint16_t min_v = samples[0];
    uint16_t max_v = samples[0];
    uint32_t sum   = (uint32_t)samples[0];

    for (uint8_t i = 1u; i < 4u; ++i) {
        uint16_t v = samples[i];
        if (v < min_v) {
            min_v = v;
        }
        if (v > max_v) {
            max_v = v;
        }
        sum += (uint32_t)v;
    }

    uint32_t mid_sum = sum - (uint32_t)min_v - (uint32_t)max_v;
    return (uint16_t)((mid_sum + 1u) / 2u);
}

void esc_cal_init_default(esc_cal_t *cal, uint16_t vdda_mv)
{
    if (cal == NULL) {
        return;
    }
    uint16_t eff_vdda = (vdda_mv >= 2500u && vdda_mv <= 3800u)
                            ? vdda_mv
                            : (uint16_t)ESC_ADC_DEFAULT_VDDA_MV;
    uint16_t mid_mv   = (uint16_t)(eff_vdda / 2u);
    for (uint8_t i = 0u; i < 4u; ++i) {
        cal->zero_mv[i] = mid_mv;
    }
    cal->calibrated = false;
}

void esc_cal_accum_start(esc_cal_accum_t *acc, uint16_t target_samples)
{
    if (acc == NULL) {
        return;
    }
    for (uint8_t i = 0u; i < 4u; ++i) {
        acc->sum_mv[i] = 0u;
    }
    acc->count  = 0u;
    acc->target = (target_samples == 0u) ? 1u : target_samples;
    acc->active = true;
}

int esc_cal_accum_feed(esc_cal_accum_t *acc, const esc_raw_sample_t *raw, esc_cal_t *out_cal)
{
    if (acc == NULL || raw == NULL || out_cal == NULL || !acc->active) {
        return -1;
    }

    for (uint8_t i = 0u; i < 4u; ++i) {
        acc->sum_mv[i] += (uint32_t)raw_to_mv(raw->raw[i], raw->vdda_mv);
    }
    acc->count++;

    if (acc->count < acc->target) {
        return 0;
    }

    acc->active = false;
    uint16_t avg_mv[4];
    for (uint8_t i = 0u; i < 4u; ++i) {
        avg_mv[i] = (uint16_t)((acc->sum_mv[i] + (acc->target / 2u)) / acc->target);
        if (avg_mv[i] < ESC_CAL_ZERO_MIN_MV || avg_mv[i] > ESC_CAL_ZERO_MAX_MV) {
            return -1;
        }
    }

    for (uint8_t i = 0u; i < 4u; ++i) {
        out_cal->zero_mv[i] = avg_mv[i];
    }
    out_cal->calibrated = true;
    return 1;
}

void esc_sensors_convert(const esc_raw_sample_t *raw, const esc_cal_t *cal, esc_meas_t *out)
{
    if (raw == NULL || cal == NULL || out == NULL) {
        return;
    }

    for (uint8_t i = 0u; i < ESC_ADC_NUM_CH; ++i) {
        out->v_pin_mv[i] = raw_to_mv(raw->raw[i], raw->vdda_mv);
    }

    /* Phase current sensors U1, U3, U4 (INA240A1DR, 2 mOhm):
     * IN- is on FET midpoint side, IN+ is on MOTOR terminal side.
     * Current flowing OUT into motor makes V_pin < V_zero (-40 mV/A),
     * so we negate delta_mv to report positive mA = flowing out into motor. */
    for (uint8_t ph = 0u; ph < ESC_PHASE_COUNT; ++ph) {
        int32_t delta_mv   = (int32_t)out->v_pin_mv[ph] - (int32_t)cal->zero_mv[ph];
        int32_t num        = -delta_mv * 1000;
        int32_t bias       = (num >= 0) ? (int32_t)(ESC_CURR_SENS_MV_PER_A / 2u)
                                        : -(int32_t)(ESC_CURR_SENS_MV_PER_A / 2u);
        out->i_phase_ma[ph] = (num + bias) / (int32_t)ESC_CURR_SENS_MV_PER_A;
    }

    /* Bus total current sensor U6 (INA240A1DR, R30 = 2 mOhm):
     * IN+ is on fuse F1 side, IN- is on 12V_MBUS side -> +40 mV/A positive. */
    {
        int32_t delta_mv = (int32_t)out->v_pin_mv[ESC_ADC_CH_ITOTAL] -
                           (int32_t)cal->zero_mv[ESC_ADC_CH_ITOTAL];
        int32_t num      = delta_mv * 1000;
        int32_t bias     = (num >= 0) ? (int32_t)(ESC_CURR_SENS_MV_PER_A / 2u)
                                      : -(int32_t)(ESC_CURR_SENS_MV_PER_A / 2u);
        out->i_total_ma  = (num + bias) / (int32_t)ESC_CURR_SENS_MV_PER_A;
    }

    /* Voltage dividers: 10 kOhm top, 2.4 kOhm bottom -> V_actual = V_pin * 124 / 24 */
    out->v_bus_mv = ((uint32_t)out->v_pin_mv[ESC_ADC_CH_U12V] * ESC_VDIV_NUM +
                     (ESC_VDIV_DEN / 2u)) /
                    ESC_VDIV_DEN;

    for (uint8_t ph = 0u; ph < ESC_PHASE_COUNT; ++ph) {
        uint32_t pin_mv    = (uint32_t)out->v_pin_mv[ESC_ADC_CH_UU + ph];
        out->v_phase_mv[ph] = (pin_mv * ESC_VDIV_NUM + (ESC_VDIV_DEN / 2u)) / ESC_VDIV_DEN;
    }
}

uint8_t esc_tim1_encode_dtg(uint32_t dt_ns, uint32_t tim_clk_hz, uint32_t *out_actual_ns)
{
    if (tim_clk_hz == 0u) {
        if (out_actual_ns != NULL) {
            *out_actual_ns = 0u;
        }
        return 0u;
    }

    /* Ceiling tick count so hardware dead-time is NEVER shorter than requested dt_ns */
    uint64_t ticks = ((uint64_t)dt_ns * (uint64_t)tim_clk_hz + 999999999ULL) / 1000000000ULL;
    uint8_t  dtg   = 0u;
    uint64_t actual_ticks = 0u;

    if (ticks <= 127ULL) {
        /* Range 0: DTG[7] = 0 -> DT = DTG[6:0] * T_dts (0..127 ticks) */
        dtg          = (uint8_t)ticks;
        actual_ticks = ticks;
    } else if (ticks <= 254ULL) {
        /* Range 1: DTG[7:6] = 10 -> DT = (64 + DTG[5:0]) * 2 * T_dts (128..254 ticks) */
        uint64_t step = (ticks + 1ULL) / 2ULL;
        uint64_t k    = (step > 64ULL) ? (step - 64ULL) : 0ULL;
        if (k > 63ULL) {
            k = 63ULL;
        }
        dtg          = (uint8_t)(0x80u | (uint8_t)k);
        actual_ticks = (64ULL + k) * 2ULL;
    } else if (ticks <= 504ULL) {
        /* Range 2: DTG[7:5] = 110 -> DT = (32 + DTG[4:0]) * 8 * T_dts (256..504 ticks) */
        uint64_t step = (ticks + 7ULL) / 8ULL;
        uint64_t k    = (step > 32ULL) ? (step - 32ULL) : 0ULL;
        if (k > 31ULL) {
            k = 31ULL;
        }
        dtg          = (uint8_t)(0xC0u | (uint8_t)k);
        actual_ticks = (32ULL + k) * 8ULL;
    } else {
        /* Range 3: DTG[7:5] = 111 -> DT = (32 + DTG[4:0]) * 16 * T_dts (512..1008 ticks) */
        uint64_t step = (ticks + 15ULL) / 16ULL;
        uint64_t k    = (step > 32ULL) ? (step - 32ULL) : 0ULL;
        if (k > 31ULL) {
            k = 31ULL;
        }
        dtg          = (uint8_t)(0xE0u | (uint8_t)k);
        actual_ticks = (32ULL + k) * 16ULL;
    }

    if (out_actual_ns != NULL) {
        *out_actual_ns = (uint32_t)((actual_ticks * 1000000000ULL + (uint64_t)(tim_clk_hz / 2u)) /
                                    (uint64_t)tim_clk_hz);
    }
    return dtg;
}
