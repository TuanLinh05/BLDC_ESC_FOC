#ifndef USB_LINK_H
#define USB_LINK_H

#include <stdbool.h>
#include <stdint.h>

int      usb_link_init(void);
bool     usb_link_is_configured(void);
bool     usb_link_is_open(void);
uint32_t usb_link_tx_space(void);
bool     usb_link_write_str(const char *text);
bool     usb_link_read_byte(uint8_t *out_ch);
int      usb_link_wait_rx(int32_t timeout_ms);

#endif /* USB_LINK_H */
