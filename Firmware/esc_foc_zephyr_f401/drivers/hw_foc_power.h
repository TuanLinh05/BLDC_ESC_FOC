#ifndef HW_FOC_POWER_H
#define HW_FOC_POWER_H

#include <stdbool.h>
#include <stdint.h>

#include "esc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

int  hw_foc_power_init(void);
void hw_foc_power_all_off(void);
bool hw_foc_power_is_foc_active(void);
bool hw_foc_power_is_any_active(void);

/* Enter 16 kHz Center-Aligned Complementary SVPWM mode (all 3 half-bridges + 1202 ns dead-time).
 * TIM1_CC4 fires once per 62.5 us PWM period in the quiet (0,0,0) zero-vector valley to trigger ADC1.
 * When enable_outputs == false (Passive Flying Start), TIM1+CC4 runs at 16 kHz while MOE=0 and all
 * 6 gate pins remain forced GPIO LOW so motor phases float freely for BEMF sensing. */
void hw_foc_power_foc_start(bool enable_outputs);

/* Fast ISR-context SVPWM duty update (du, dv, dw in [0.0, 1.0]).
 * If started passively (MOE=0), atomically preloads CCR1..3 and enables outputs on the first active tick. */
void hw_foc_power_set_svpwm_isr(float du, float dv, float dw);

/* Fast ISR-context Sensored 6-Step trapezoidal update (hi_ph PWM, lo_ph LO-ON, 3rd phase Hi-Z). */
void hw_foc_power_set_step6_isr(uint8_t hi_ph, uint8_t lo_ph, float duty);

/* Apply non-FOC bring-up modes (IDLE, STATIC, PWM, STEP6, FAULT). */
void hw_foc_power_apply(const esc_hw_cmd_t *cmd);

#ifdef __cplusplus
}
#endif

#endif /* HW_FOC_POWER_H */
