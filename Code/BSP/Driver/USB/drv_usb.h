/**
 * @file drv_usb.h
 * @brief STM32F407 USB FS CDC 收发接口。
 */

#ifndef DRV_USB_H
#define DRV_USB_H

#include "usb_device.h"
#include "usbd_cdc_if.h"

#include <stdint.h>

#define USB_BUFFER_SIZE 512U

typedef void (*USB_Callback)(uint8_t *Buffer, uint16_t Length);

struct Struct_USB_Manage_Object
{
  uint8_t *Rx_Buffer = nullptr;
  uint16_t Rx_Length = 0U;
  USB_Callback Callback_Function = nullptr;
  uint32_t Rx_Time_Stamp = 0U;
};

extern Struct_USB_Manage_Object USB_Manage_Object;

void USB_Init(USB_Callback Callback_Function);
uint8_t USB_Transmit_Data(uint8_t *Data, uint16_t Length);
void USB_ReceiveCallback(uint16_t Size);

#endif
