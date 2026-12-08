#ifndef HW_MT6701_H
#define HW_MT6701_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bool     present;
    uint16_t raw_14b;   /* 0..16383 */
    float    mech_rad;  /* [0, 2*pi) */
    uint32_t seq;       /* Monotonic fresh-sample sequence counter (increments per valid I2C read) */
    uint32_t stamp_cyc; /* DWT->CYCCNT @ 84 MHz captured immediately after I2C STOP */
} hw_mt6701_sample_t;

/* Initialize STM32 LL I2C1 on PB6 (SCL) / PB7 (SDA) @ 400 kHz (Header J1).
 * Explicitly avoids PB8/PB9 which remain owned by ZCD_V/ZCD_W. */
int  hw_mt6701_init(void);

/* Bounded-timeout (~150 us max) 2-byte I2C read from MT6701 reg 0x03..0x04.
 * Safe when encoder is unplugged: marks present=false without hanging MCU. */
bool hw_mt6701_poll(hw_mt6701_sample_t *out);

/* Thread-safe getter of most recent encoder snapshot. */
void hw_mt6701_get_latest(hw_mt6701_sample_t *out);

/* Priority-0 ISR fast getter (no irq_lock needed; instant early-out when encoder absent). */
void hw_mt6701_get_latest_isr(hw_mt6701_sample_t *out);

#ifdef __cplusplus
}
#endif

#endif /* HW_MT6701_H */
