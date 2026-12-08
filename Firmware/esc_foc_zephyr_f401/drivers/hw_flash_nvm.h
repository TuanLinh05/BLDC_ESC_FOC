#ifndef HW_FLASH_NVM_H
#define HW_FLASH_NVM_H

#include "esc_nvm.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*hw_flash_wdt_feed_fn)(void);

/* Initialize STM32F401 Sector 5 (0x08020000, 128 KB) Flash NVM backend.
 * feed_wdt is invoked immediately before & after Sector-5 erase (~1-2 s stall). */
void hw_flash_nvm_init(esc_nvm_backend_t *out_be, hw_flash_wdt_feed_fn feed_wdt);

#ifdef __cplusplus
}
#endif

#endif /* HW_FLASH_NVM_H */
