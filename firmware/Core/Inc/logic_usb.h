#ifndef LOGIC_USB_H
#define LOGIC_USB_H
#include <stdint.h>
void logic_usb_init(void);
/* Hooks in generated CDC callbacks. */
void logic_usb_rx(const uint8_t *buf, uint32_t len);
void logic_usb_session(void);
int logic_usb_rx_ready(void);
void logic_usb_rearm(void);
uint32_t logic_usb_generation(void);
int logic_usb_get(void); /* -1 empty, -2 overflow */
int logic_usb_state(void); /* -1 offline, 0 idle, 1 busy */
int logic_usb_try_tx(uint8_t *buf, uint16_t len, uint32_t expected_generation); /* 1 submitted, 0 busy, -1 error */
#endif
