/**
 * @file drv_usb.cpp
 * @brief STM32F407 USB FS CDC 收发适配。
 */

#include "drv_usb.h"

#include <string.h>

Struct_USB_Manage_Object USB_Manage_Object;
static uint8_t USB_Tx_Buffer[USB_BUFFER_SIZE];

extern "C" USBD_HandleTypeDef hUsbDeviceFS;

namespace
{
int8_t (*Original_CDC_Receive_FS)(uint8_t *Buffer, uint32_t *Length) = nullptr;

int8_t USB_Hook_Receive_FS(uint8_t *Buffer, uint32_t *Length)
{
  USB_Manage_Object.Rx_Buffer = Buffer;
  USB_ReceiveCallback(static_cast<uint16_t>(*Length));
  return Original_CDC_Receive_FS(Buffer, Length);
}
} // namespace

void USB_Init(USB_Callback Callback_Function)
{
  USB_Manage_Object.Callback_Function = Callback_Function;

  // 可在 MX_USB_DEVICE_Init 前安装。Cube 初始化时会注册同一个 FS 接口对象。
  if (USBD_Interface_fops_FS.Receive != USB_Hook_Receive_FS)
  {
    Original_CDC_Receive_FS = USBD_Interface_fops_FS.Receive;
    USBD_Interface_fops_FS.Receive = USB_Hook_Receive_FS;
  }
}

uint8_t USB_Transmit_Data(uint8_t *Data, uint16_t Length)
{
  if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED ||
      hUsbDeviceFS.pClassData == nullptr)
  {
    return USBD_FAIL;
  }

  auto *cdc = static_cast<USBD_CDC_HandleTypeDef *>(hUsbDeviceFS.pClassData);
  if (cdc->TxState != 0U)
  {
    return USBD_BUSY;
  }

  memcpy(USB_Tx_Buffer, Data, Length);
  return CDC_Transmit_FS(USB_Tx_Buffer, Length);
}

void USB_ReceiveCallback(uint16_t Size)
{
  USB_Manage_Object.Rx_Length = Size;
  USB_Manage_Object.Rx_Time_Stamp = HAL_GetTick();
  USB_Manage_Object.Callback_Function(USB_Manage_Object.Rx_Buffer, Size);
}
