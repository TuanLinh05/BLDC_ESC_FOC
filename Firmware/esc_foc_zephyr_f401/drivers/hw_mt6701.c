/*
 * hw_mt6701.c — STM32F401 LL I2C1 400 kHz driver for MT6701 14-bit Magnetic Encoder on Header J1.
 *
 * Pinout verified against ESC_BTL_01122026.NET:
 *   J1.1 -> STM1.15 = PB6 (I2C1_SCL, AF4, Open-Drain + Pull-Up)
 *   J1.2 -> STM1.14 = PB7 (I2C1_SDA, AF4, Open-Drain + Pull-Up)
 *   (PB8/PB9 remain completely untouched for ZCD_V/ZCD_W.)
 */

#include "hw_mt6701.h"

#include <stddef.h>
#include <stm32f4xx_ll_bus.h>
#include <stm32f4xx_ll_gpio.h>
#include <stm32f4xx_ll_i2c.h>
#include <zephyr/irq.h>

#include "esc_foc_math.h"
#include "hw_esc_sensors.h"

#define MT6701_I2C_ADDR_W   (0x06u << 1)
#define MT6701_I2C_ADDR_R   ((0x06u << 1) | 1u)
#define MT6701_REG_ANGLE_H  0x03u
#define I2C_APB1_HZ         42000000u
#define I2C_SPEED_HZ        400000u
#define I2C_WAIT_LOOPS      2500u /* ~100-150 us hard timeout at 84 MHz */

static volatile uint16_t g_raw_14b   = 0u;
static volatile float    g_mech_rad  = 0.0f;
static volatile uint32_t g_seq       = 0u;
static volatile uint32_t g_stamp_cyc = 0u;
static volatile bool     g_present   = false;
static bool              g_ready     = false;

static bool wait_flag_sb(void)
{
    for (uint32_t i = 0u; i < I2C_WAIT_LOOPS; ++i) {
        if (LL_I2C_IsActiveFlag_SB(I2C1)) {
            return true;
        }
    }
    return false;
}

static bool wait_flag_addr(void)
{
    for (uint32_t i = 0u; i < I2C_WAIT_LOOPS; ++i) {
        if (LL_I2C_IsActiveFlag_ADDR(I2C1)) {
            return true;
        }
        if (LL_I2C_IsActiveFlag_AF(I2C1)) {
            return false;
        }
    }
    return false;
}

static bool wait_flag_txe(void)
{
    for (uint32_t i = 0u; i < I2C_WAIT_LOOPS; ++i) {
        if (LL_I2C_IsActiveFlag_TXE(I2C1)) {
            return true;
        }
        if (LL_I2C_IsActiveFlag_AF(I2C1)) {
            return false;
        }
    }
    return false;
}

static bool wait_flag_btf(void)
{
    for (uint32_t i = 0u; i < I2C_WAIT_LOOPS; ++i) {
        if (LL_I2C_IsActiveFlag_BTF(I2C1)) {
            return true;
        }
        if (LL_I2C_IsActiveFlag_AF(I2C1)) {
            return false;
        }
    }
    return false;
}

static void i2c1_delay_us(uint32_t us)
{
    /* Approximate busy delay @ 84 MHz (~12 loop iterations/us), used ONLY during rare bus recovery */
    uint32_t loops = us * 14u;
    for (volatile uint32_t i = 0u; i < loops; ++i) {
        __asm__ volatile("nop");
    }
}

static void i2c1_config_pins_af4(void)
{
    /* Configure PB6 (SCL) & PB7 (SDA) strictly to AF4 Open-Drain + Pull-Up (never touch PB8/PB9) */
    static const uint32_t k_pins[2] = {LL_GPIO_PIN_6, LL_GPIO_PIN_7};
    for (uint8_t i = 0u; i < 2u; ++i) {
        LL_GPIO_SetPinMode(GPIOB, k_pins[i], LL_GPIO_MODE_ALTERNATE);
        LL_GPIO_SetAFPin_0_7(GPIOB, k_pins[i], LL_GPIO_AF_4);
        LL_GPIO_SetPinOutputType(GPIOB, k_pins[i], LL_GPIO_OUTPUT_OPENDRAIN);
        LL_GPIO_SetPinSpeed(GPIOB, k_pins[i], LL_GPIO_SPEED_FREQ_HIGH);
        LL_GPIO_SetPinPull(GPIOB, k_pins[i], LL_GPIO_PULL_UP);
    }
}

static void i2c1_init_periph(void)
{
    LL_I2C_Disable(I2C1);
    LL_I2C_EnableReset(I2C1);
    i2c1_delay_us(5u);
    LL_I2C_DisableReset(I2C1);

    LL_I2C_ConfigSpeed(I2C1, I2C_APB1_HZ, I2C_SPEED_HZ, LL_I2C_DUTYCYCLE_2);
    LL_I2C_SetMode(I2C1, LL_I2C_MODE_I2C);
    LL_I2C_Enable(I2C1);
}

/* Full STM32F4 I2C1 bus unlock:
 *   1. Disable I2C1 and switch PB6/PB7 to GPIO Open-Drain
 *   2. Clock out 9 SCL pulses so any mid-byte slave releases SDA
 *   3. Emit manual GPIO STOP condition (SDA low -> SCL high -> SDA high)
 *   4. Restore AF4 + assert I2C1 SWRST + re-init 400 kHz timing (clears latched SR2.BUSY!) */
static void i2c1_recover_bus(void)
{
    LL_I2C_DisableBitPOS(I2C1);
    LL_I2C_Disable(I2C1);

    static const uint32_t k_pins[2] = {LL_GPIO_PIN_6, LL_GPIO_PIN_7};
    for (uint8_t i = 0u; i < 2u; ++i) {
        LL_GPIO_SetPinOutputType(GPIOB, k_pins[i], LL_GPIO_OUTPUT_OPENDRAIN);
        LL_GPIO_SetPinPull(GPIOB, k_pins[i], LL_GPIO_PULL_UP);
        LL_GPIO_SetOutputPin(GPIOB, k_pins[i]);
        LL_GPIO_SetPinMode(GPIOB, k_pins[i], LL_GPIO_MODE_OUTPUT);
    }
    i2c1_delay_us(5u);

    for (uint8_t clk = 0u; clk < 9u; ++clk) {
        LL_GPIO_ResetOutputPin(GPIOB, LL_GPIO_PIN_6);
        i2c1_delay_us(5u);
        LL_GPIO_SetOutputPin(GPIOB, LL_GPIO_PIN_6);
        i2c1_delay_us(5u);
    }

    /* Manual STOP on GPIO */
    LL_GPIO_ResetOutputPin(GPIOB, LL_GPIO_PIN_6);
    i2c1_delay_us(5u);
    LL_GPIO_ResetOutputPin(GPIOB, LL_GPIO_PIN_7);
    i2c1_delay_us(5u);
    LL_GPIO_SetOutputPin(GPIOB, LL_GPIO_PIN_6);
    i2c1_delay_us(5u);
    LL_GPIO_SetOutputPin(GPIOB, LL_GPIO_PIN_7);
    i2c1_delay_us(5u);

    i2c1_config_pins_af4();
    i2c1_init_periph();
}

int hw_mt6701_init(void)
{
    LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_GPIOB);
    LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_I2C1);

    /* Run 9-clock bus release on boot too in case MCU reset mid-I2C transaction */
    i2c1_recover_bus();

    g_ready   = true;
    g_present = false;
    (void)hw_mt6701_poll(NULL);
    return 0;
}

bool hw_mt6701_poll(hw_mt6701_sample_t *out)
{
    if (!g_ready) {
        return false;
    }

    if (LL_I2C_IsActiveFlag_BUSY(I2C1)) {
        i2c1_recover_bus();
        g_present = false;
        if (out != NULL) {
            out->present   = false;
            out->raw_14b   = 0u;
            out->mech_rad  = 0.0f;
            out->seq       = g_seq;
            out->stamp_cyc = g_stamp_cyc;
        }
        return false;
    }

    /* 1. Write register address 0x03 (ANGLE_H) */
    LL_I2C_AcknowledgeNextData(I2C1, LL_I2C_ACK);
    LL_I2C_GenerateStartCondition(I2C1);
    if (!wait_flag_sb()) {
        goto fail;
    }
    LL_I2C_TransmitData8(I2C1, MT6701_I2C_ADDR_W);
    if (!wait_flag_addr()) {
        goto fail;
    }
    LL_I2C_ClearFlag_ADDR(I2C1);

    if (!wait_flag_txe()) {
        goto fail;
    }
    LL_I2C_TransmitData8(I2C1, MT6701_REG_ANGLE_H);
    if (!wait_flag_txe()) {
        goto fail;
    }

    /* 2. Repeated START -> STM32 RM0368 2-byte receive (POS=1, NACK before clearing ADDR)
     *    100% immune to preemption by the 20 kHz FOC DMA ISR. */
    LL_I2C_GenerateStartCondition(I2C1);
    if (!wait_flag_sb()) {
        goto fail;
    }
    LL_I2C_TransmitData8(I2C1, MT6701_I2C_ADDR_R);
    if (!wait_flag_addr()) {
        goto fail;
    }

    unsigned int key = irq_lock();
    LL_I2C_AcknowledgeNextData(I2C1, LL_I2C_NACK);
    LL_I2C_EnableBitPOS(I2C1);
    LL_I2C_ClearFlag_ADDR(I2C1);
    irq_unlock(key);

    if (!wait_flag_btf()) {
        goto fail;
    }

    key = irq_lock();
    LL_I2C_GenerateStopCondition(I2C1);
    uint8_t b0 = LL_I2C_ReceiveData8(I2C1);
    uint8_t b1 = LL_I2C_ReceiveData8(I2C1);
    LL_I2C_DisableBitPOS(I2C1);
    irq_unlock(key);

    uint32_t cyc = hw_esc_sensors_get_cycles();
    uint16_t raw = (uint16_t)(((uint16_t)b0 << 6) | ((uint16_t)b1 >> 2));
    float    rad = (float)raw * (ESC_FOC_TWO_PI / 16384.0f);

    key         = irq_lock();
    g_raw_14b   = raw;
    g_mech_rad  = rad;
    g_stamp_cyc = cyc;
    uint32_t nseq = g_seq + 1u;
    __asm__ volatile("dmb" ::: "memory");
    g_seq       = nseq;
    g_present   = true;
    irq_unlock(key);

    if (out != NULL) {
        out->present   = true;
        out->raw_14b   = raw;
        out->mech_rad  = rad;
        out->seq       = nseq;
        out->stamp_cyc = cyc;
    }
    return true;

fail:
    i2c1_recover_bus();
    g_present = false;
    if (out != NULL) {
        out->present   = false;
        out->raw_14b   = 0u;
        out->mech_rad  = 0.0f;
        out->seq       = g_seq;
        out->stamp_cyc = g_stamp_cyc;
    }
    return false;
}

void hw_mt6701_get_latest(hw_mt6701_sample_t *out)
{
    if (out == NULL) {
        return;
    }
    unsigned int key = irq_lock();
    out->present   = g_present;
    out->raw_14b   = g_raw_14b;
    out->mech_rad  = g_mech_rad;
    out->seq       = g_seq;
    out->stamp_cyc = g_stamp_cyc;
    irq_unlock(key);
}

void hw_mt6701_get_latest_isr(hw_mt6701_sample_t *out)
{
    if (out == NULL) {
        return;
    }
    if (!g_present) {
        out->present   = false;
        out->raw_14b   = 0u;
        out->mech_rad  = 0.0f;
        out->seq       = g_seq;
        out->stamp_cyc = g_stamp_cyc;
        return;
    }
    out->present   = true;
    out->raw_14b   = g_raw_14b;
    out->mech_rad  = g_mech_rad;
    out->seq       = g_seq;
    out->stamp_cyc = g_stamp_cyc;
}
