#ifndef HW_ESC_POWER_H
#define HW_ESC_POWER_H

#include "esc_types.h"

int  hw_esc_power_init(void);
void hw_esc_power_all_off(void);
void hw_esc_power_apply(const esc_hw_cmd_t *cmd);

#endif /* HW_ESC_POWER_H */
