#ifndef USB_H
#define USB_H

#include <stdint.h>

void BSP_USB_Init(void);
void BSP_USB_Tx(const uint8_t *buf, uint16_t len);
void BSP_USB_OnRxBytes(const uint8_t *buf, uint32_t len);

#endif