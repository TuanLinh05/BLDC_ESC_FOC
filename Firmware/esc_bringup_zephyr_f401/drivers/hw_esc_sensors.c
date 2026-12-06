/*
 * hw_esc_sensors.c — 8-channel ADC1 (PA0..PA7), VREFINT (VDDA), LM339 ZCD (PB1/8/9),
 *                    and PC13 status LED driver for ESC_BTL_01122026 on Zephyr 3.7.0.
 */

#include "hw_esc_sensors.h"

#include <errno.h>
#include <stddef.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/sensor.h>

#include "esc_sensors_math.h"

#define ZEPHYR_USER_NODE DT_PATH(zephyr_user)

static const struct adc_dt_spec g_adc_ch[ESC_ADC_NUM_CH] = {
    ADC_DT_SPEC_GET_BY_IDX(ZEPHYR_USER_NODE, 0),
    ADC_DT_SPEC_GET_BY_IDX(ZEPHYR_USER_NODE, 1),
    ADC_DT_SPEC_GET_BY_IDX(ZEPHYR_USER_NODE, 2),
    ADC_DT_SPEC_GET_BY_IDX(ZEPHYR_USER_NODE, 3),
    ADC_DT_SPEC_GET_BY_IDX(ZEPHYR_USER_NODE, 4),
    ADC_DT_SPEC_GET_BY_IDX(ZEPHYR_USER_NODE, 5),
    ADC_DT_SPEC_GET_BY_IDX(ZEPHYR_USER_NODE, 6),
    ADC_DT_SPEC_GET_BY_IDX(ZEPHYR_USER_NODE, 7),
};

static const struct device *const g_vref_dev = DEVICE_DT_GET(DT_ALIAS(volt_sensor0));

static const struct gpio_dt_spec g_zcd_u = GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, zcd_u_gpios);
static const struct gpio_dt_spec g_zcd_v = GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, zcd_v_gpios);
static const struct gpio_dt_spec g_zcd_w = GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, zcd_w_gpios);
static const struct gpio_dt_spec g_led   = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);

static uint16_t g_vdda_mv = ESC_ADC_DEFAULT_VDDA_MV;
static bool     g_ready   = false;

static void refresh_vdda_mv(void)
{
    if (!device_is_ready(g_vref_dev)) {
        return;
    }
    if (sensor_sample_fetch(g_vref_dev) != 0) {
        return;
    }
    struct sensor_value val;
    if (sensor_channel_get(g_vref_dev, SENSOR_CHAN_VOLTAGE, &val) != 0) {
        return;
    }
    int32_t mv = val.val1 * 1000 + (val.val2 / 1000);
    if (mv >= 2700 && mv <= 3600) {
        g_vdda_mv = (uint16_t)mv;
    }
}

int hw_esc_sensors_init(void)
{
    for (uint8_t i = 0u; i < ESC_ADC_NUM_CH; ++i) {
        if (!adc_is_ready_dt(&g_adc_ch[i])) {
            return -ENODEV;
        }
        int rc = adc_channel_setup_dt(&g_adc_ch[i]);
        if (rc != 0) {
            return rc;
        }
    }

    if (!gpio_is_ready_dt(&g_zcd_u) || !gpio_is_ready_dt(&g_zcd_v) ||
        !gpio_is_ready_dt(&g_zcd_w) || !gpio_is_ready_dt(&g_led)) {
        return -ENODEV;
    }

    /* External 4.7k pull-ups (R36/R37/R38) are already fitted on PCB -> plain GPIO_INPUT */
    (void)gpio_pin_configure_dt(&g_zcd_u, GPIO_INPUT);
    (void)gpio_pin_configure_dt(&g_zcd_v, GPIO_INPUT);
    (void)gpio_pin_configure_dt(&g_zcd_w, GPIO_INPUT);
    (void)gpio_pin_configure_dt(&g_led, GPIO_OUTPUT_INACTIVE);

    refresh_vdda_mv();
    g_ready = true;
    return 0;
}

int hw_esc_sensors_sample(esc_raw_sample_t *out, bool refresh_vdda)
{
    if (out == NULL || !g_ready) {
        return -EINVAL;
    }

    if (refresh_vdda) {
        refresh_vdda_mv();
    }

    int16_t sample_buf = 0;
    for (uint8_t ch = 0u; ch < ESC_ADC_NUM_CH; ++ch) {
        uint16_t burst[4];
        struct adc_sequence seq = {
            .buffer      = &sample_buf,
            .buffer_size = sizeof(sample_buf),
        };
        (void)adc_sequence_init_dt(&g_adc_ch[ch], &seq);

        for (uint8_t k = 0u; k < 4u; ++k) {
            int rc = adc_read_dt(&g_adc_ch[ch], &seq);
            if (rc != 0) {
                return rc;
            }
            if (sample_buf < 0) {
                burst[k] = 0u;
            } else if (sample_buf > (int16_t)ESC_ADC_MAX_RAW) {
                burst[k] = ESC_ADC_MAX_RAW;
            } else {
                burst[k] = (uint16_t)sample_buf;
            }
        }
        out->raw[ch] = esc_adc_trimmed_mean4(burst);
    }

    out->vdda_mv  = g_vdda_mv;
    out->zcd_mask = 0u;
    if (gpio_pin_get_dt(&g_zcd_u) > 0) {
        out->zcd_mask |= (1u << 0);
    }
    if (gpio_pin_get_dt(&g_zcd_v) > 0) {
        out->zcd_mask |= (1u << 1);
    }
    if (gpio_pin_get_dt(&g_zcd_w) > 0) {
        out->zcd_mask |= (1u << 2);
    }
    return 0;
}

void hw_esc_led_set(uint8_t on)
{
    if (!g_ready) {
        return;
    }
    (void)gpio_pin_set_dt(&g_led, (on != 0u) ? 1 : 0);
}
