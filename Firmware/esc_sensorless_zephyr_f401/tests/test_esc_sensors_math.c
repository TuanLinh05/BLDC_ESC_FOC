#include <assert.h>
#include <stdio.h>
#include <stdlib.h>

#include "esc_sensors_math.h"

static void test_trimmed_mean4(void)
{
    const uint16_t s1[4] = {100u, 2048u, 2050u, 4095u};
    assert(esc_adc_trimmed_mean4(s1) == 2049u);

    const uint16_t s2[4] = {2048u, 2048u, 2048u, 2048u};
    assert(esc_adc_trimmed_mean4(s2) == 2048u);

    const uint16_t s3[4] = {0u, 1002u, 1001u, 3000u};
    assert(esc_adc_trimmed_mean4(s3) == 1002u);
}

static void test_voltage_and_current_polarity_conversion(void)
{
    esc_cal_t cal;
    esc_cal_init_default(&cal, 3300u);
    assert(cal.zero_mv[0] == 1650u);
    assert(cal.zero_mv[3] == 1650u);
    assert(!cal.calibrated);

    esc_raw_sample_t raw = {0};
    raw.vdda_mv = 3300u;
    raw.raw[ESC_ADC_CH_IU]     = 2048u;
    raw.raw[ESC_ADC_CH_IV]     = 2048u;
    raw.raw[ESC_ADC_CH_IW]     = 2048u;
    raw.raw[ESC_ADC_CH_ITOTAL] = 2048u;
    raw.raw[ESC_ADC_CH_U12V]   = 2882u;
    raw.raw[ESC_ADC_CH_UU]     = 2575u;
    raw.raw[ESC_ADC_CH_UV]     = 191u;
    raw.raw[ESC_ADC_CH_UW]     = 191u;

    esc_meas_t m;
    esc_sensors_convert(&raw, &cal, &m);

    assert(abs((int)m.v_bus_mv - 12000) <= 25);
    assert(abs(m.i_total_ma) <= 25);
    assert(abs(m.i_phase_ma[ESC_PHASE_U]) <= 25);
    assert(abs(m.i_phase_ma[ESC_PHASE_V]) <= 25);
    assert(abs(m.i_phase_ma[ESC_PHASE_W]) <= 25);

    raw.raw[ESC_ADC_CH_ITOTAL] = 2122u;
    raw.raw[ESC_ADC_CH_IU]     = 1973u;
    raw.raw[ESC_ADC_CH_IV]     = 2122u;
    raw.raw[ESC_ADC_CH_IW]     = 2048u;

    esc_sensors_convert(&raw, &cal, &m);
    assert(abs(m.i_total_ma - 1500) <= 30);
    assert(abs(m.i_phase_ma[ESC_PHASE_U] - 1500) <= 30);
    assert(abs(m.i_phase_ma[ESC_PHASE_V] - (-1500)) <= 30);
    assert(abs(m.i_phase_ma[ESC_PHASE_W]) <= 30);
    assert(abs(m.i_phase_ma[0] + m.i_phase_ma[1] + m.i_phase_ma[2]) <= 30);
}

static void test_zero_calibration_valid_and_invalid(void)
{
    esc_cal_accum_t acc;
    esc_cal_t       cal;
    esc_cal_init_default(&cal, 3300u);

    esc_cal_accum_start(&acc, 8u);
    esc_raw_sample_t raw = {0};
    raw.vdda_mv = 3300u;
    raw.raw[0]  = 2060u;
    raw.raw[1]  = 2036u;
    raw.raw[2]  = 2048u;
    raw.raw[3]  = 2055u;

    int rc = 0;
    for (int i = 0; i < 8; ++i) {
        rc = esc_cal_accum_feed(&acc, &raw, &cal);
        if (i < 7) {
            assert(rc == 0);
        }
    }
    assert(rc == 1);
    assert(cal.calibrated);
    assert(abs((int)cal.zero_mv[0] - 1660) <= 2);
    assert(abs((int)cal.zero_mv[1] - 1641) <= 2);

    esc_cal_t bad_cal;
    esc_cal_init_default(&bad_cal, 3300u);
    esc_cal_accum_start(&acc, 4u);
    raw.raw[0] = 10u;
    for (int i = 0; i < 4; ++i) {
        rc = esc_cal_accum_feed(&acc, &raw, &bad_cal);
    }
    assert(rc < 0);
    assert(!bad_cal.calibrated);
    assert(bad_cal.zero_mv[0] == 1650u);
}

static void test_tim1_dtg_encoding(void)
{
    uint32_t actual_ns = 0u;
    uint8_t dtg = esc_tim1_encode_dtg(1000u, 84000000u, &actual_ns);
    assert(dtg == 84u);
    assert(actual_ns >= 1000u && actual_ns <= 1015u);

    dtg = esc_tim1_encode_dtg(500u, 84000000u, &actual_ns);
    assert(dtg == 42u);
    assert(actual_ns >= 500u && actual_ns <= 515u);

    dtg = esc_tim1_encode_dtg(2000u, 84000000u, &actual_ns);
    assert(dtg == (uint8_t)(0x80u | 20u));
    assert(actual_ns >= 2000u && actual_ns <= 2030u);

    dtg = esc_tim1_encode_dtg(3000u, 84000000u, &actual_ns);
    assert(dtg == (uint8_t)(0x80u | 62u));
    assert(actual_ns >= 3000u && actual_ns <= 3030u);

    dtg = esc_tim1_encode_dtg(5000u, 84000000u, &actual_ns);
    assert((dtg & 0xE0u) == 0xC0u);
    assert(actual_ns >= 5000u && actual_ns <= 5120u);
}

int main(void)
{
    test_trimmed_mean4();
    test_voltage_and_current_polarity_conversion();
    test_zero_calibration_valid_and_invalid();
    test_tim1_dtg_encoding();
    printf("PASS: test_esc_sensors_math (4 suites)\n");
    return 0;
}
