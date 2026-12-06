#include <assert.h>
#include <stdio.h>
#include <stdlib.h>

#include "esc_sensors_math.h"

static void test_trimmed_mean4(void)
{
    /* Rejects high spike and low glitch */
    const uint16_t s1[4] = {100u, 2048u, 2050u, 4095u};
    assert(esc_adc_trimmed_mean4(s1) == 2049u);

    /* Identical values */
    const uint16_t s2[4] = {2048u, 2048u, 2048u, 2048u};
    assert(esc_adc_trimmed_mean4(s2) == 2048u);

    /* Rounding half-up check: (1001 + 1002 + 1) / 2 = 1002 */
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
    /* At 0A: INA240 out = 1650 mV -> raw = 2048 */
    raw.raw[ESC_ADC_CH_IU]     = 2048u;
    raw.raw[ESC_ADC_CH_IV]     = 2048u;
    raw.raw[ESC_ADC_CH_IW]     = 2048u;
    raw.raw[ESC_ADC_CH_ITOTAL] = 2048u;
    /* At 12.000V bus: V_pin = 12000 * 24 / 124 = 2322.58 mV -> raw = 2882 */
    raw.raw[ESC_ADC_CH_U12V]   = 2882u;
    /* HI_U alone with R39-R41 star load: V_pin = 2075 mV -> raw = 2575 */
    raw.raw[ESC_ADC_CH_UU]     = 2575u;
    raw.raw[ESC_ADC_CH_UV]     = 191u;  /* ~154 mV crosstalk */
    raw.raw[ESC_ADC_CH_UW]     = 191u;

    esc_meas_t m;
    esc_sensors_convert(&raw, &cal, &m);

    assert(abs((int)m.v_bus_mv - 12000) <= 25);
    assert(abs(m.i_total_ma) <= 25);
    assert(abs(m.i_phase_ma[ESC_PHASE_U]) <= 25);
    assert(abs(m.i_phase_ma[ESC_PHASE_V]) <= 25);
    assert(abs(m.i_phase_ma[ESC_PHASE_W]) <= 25);

    /* Now simulate +1.500 A flowing from 12V bus -> HI_U -> load -> LO_V -> MGND:
     *   - I_Total (+40 mV/A): V_pin = 1650 + 60 = 1710 mV -> raw = 2122
     *   - I_U out to motor (IN- at FET, IN+ at MOTOR -> -40 mV/A):
     *       V_pin = 1650 - 60 = 1590 mV -> raw = 1973 => converted i_phase_ma[U] = +1500 mA
     *   - I_V returning from motor to MGND (+40 mV/A at pin -> negative motor current):
     *       V_pin = 1650 + 60 = 1710 mV -> raw = 2122 => converted i_phase_ma[V] = -1500 mA */
    raw.raw[ESC_ADC_CH_ITOTAL] = 2122u;
    raw.raw[ESC_ADC_CH_IU]     = 1973u;
    raw.raw[ESC_ADC_CH_IV]     = 2122u;
    raw.raw[ESC_ADC_CH_IW]     = 2048u;

    esc_sensors_convert(&raw, &cal, &m);
    assert(abs(m.i_total_ma - 1500) <= 30);
    assert(abs(m.i_phase_ma[ESC_PHASE_U] - 1500) <= 30);
    assert(abs(m.i_phase_ma[ESC_PHASE_V] - (-1500)) <= 30);
    assert(abs(m.i_phase_ma[ESC_PHASE_W]) <= 30);
    /* Kirchhoff sum I_U + I_V + I_W == 0 */
    assert(abs(m.i_phase_ma[0] + m.i_phase_ma[1] + m.i_phase_ma[2]) <= 30);
}

static void test_zero_calibration_valid_and_invalid(void)
{
    esc_cal_accum_t acc;
    esc_cal_t       cal;
    esc_cal_init_default(&cal, 3300u);

    /* Valid calibration around ~1660 mV */
    esc_cal_accum_start(&acc, 8u);
    esc_raw_sample_t raw = {0};
    raw.vdda_mv = 3300u;
    raw.raw[0]  = 2060u; /* ~1660 mV */
    raw.raw[1]  = 2036u; /* ~1641 mV */
    raw.raw[2]  = 2048u; /* ~1650 mV */
    raw.raw[3]  = 2055u; /* ~1656 mV */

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

    /* Invalid calibration (e.g. PA0 KEY button held down -> 0 mV!) must fail */
    esc_cal_t bad_cal;
    esc_cal_init_default(&bad_cal, 3300u);
    esc_cal_accum_start(&acc, 4u);
    raw.raw[0] = 10u; /* ~8 mV, shorted to GND */
    for (int i = 0; i < 4; ++i) {
        rc = esc_cal_accum_feed(&acc, &raw, &bad_cal);
    }
    assert(rc < 0);
    assert(!bad_cal.calibrated);
    assert(bad_cal.zero_mv[0] == 1650u); /* unchanged */
}

static void test_tim1_dtg_encoding(void)
{
    uint32_t actual_ns = 0u;

    /* At 84 MHz, T_dts = 11.9048 ns.
     * 1000 ns -> 84 ticks -> Range 0 (0..127), DTG = 84 -> actual = 1000 ns */
    uint8_t dtg = esc_tim1_encode_dtg(1000u, 84000000u, &actual_ns);
    assert(dtg == 84u);
    assert(actual_ns >= 1000u && actual_ns <= 1015u);

    /* 500 ns -> ceil(42) = 42 ticks */
    dtg = esc_tim1_encode_dtg(500u, 84000000u, &actual_ns);
    assert(dtg == 42u);
    assert(actual_ns >= 500u && actual_ns <= 515u);

    /* 2000 ns -> 168 ticks -> Range 1: (64 + k) * 2 >= 168 => 64 + k = 84 => k = 20 -> 0x80 | 20 = 148 */
    dtg = esc_tim1_encode_dtg(2000u, 84000000u, &actual_ns);
    assert(dtg == (uint8_t)(0x80u | 20u));
    assert(actual_ns >= 2000u && actual_ns <= 2030u);

    /* 3000 ns -> 252 ticks -> Range 1: (64 + 62) * 2 = 252 -> 0x80 | 62 = 190 */
    dtg = esc_tim1_encode_dtg(3000u, 84000000u, &actual_ns);
    assert(dtg == (uint8_t)(0x80u | 62u));
    assert(actual_ns >= 3000u && actual_ns <= 3030u);

    /* Large value 5000 ns -> Range 2 (32 + k)*8*T_dts: >= 420 ticks -> 32+21=53, 53*8=424 -> 0xC0 | 21 */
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
