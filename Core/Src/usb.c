#include "usb.h"
#include "app_proto.h"  
#include "usbd_cdc_if.h"
#include "usb_device.h"
#include <string.h>

void BSP_USB_Init(void) 
{ 
    MX_USB_DEVICE_Init(); 
}

void BSP_USB_Tx(const uint8_t *buf, uint16_t len)
{
    CDC_Transmit_FS((uint8_t *)buf, len);
}
// CDC 接收回调
void BSP_USB_OnRxBytes(const uint8_t *buf, uint32_t len)
{
    for (uint32_t i = 0; i < len; i++)
        Protocol_FeedByte(buf[i]);
}