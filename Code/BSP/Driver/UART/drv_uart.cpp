/**
 * @file drv_uart.cpp
 * @author Techos (3069104675@qq.com)
 * @brief 仿照 USTC-RoboWalker改写的UART通信初始化与配置流程
 * @version 1.0
 * @date 2026-03-29 1.1 去除帧头标,适配vofa+串口调试软件
 * @date 2026-04-01 1.2 适配vofa+的justfloat协议,新增了关闭DMA传输过半中断
 * @date 2026-11-02 1.3 更加精简的代码和更好的移植性（编译期常量映射表 + 单一查找函数）
 *
 * @copyright SUST-Robozb
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "drv_uart.h"
#include <string.h>

/* Private macros ------------------------------------------------------------*/

#define UART_DMA_BUFFER_ATTRIBUTE __attribute__((aligned(32)))

/* Private variables ---------------------------------------------------------*/

UART_DMA_BUFFER_ATTRIBUTE Struct_UART_Manage_Object UART1_Manage_Object;
UART_DMA_BUFFER_ATTRIBUTE Struct_UART_Manage_Object UART2_Manage_Object;
UART_DMA_BUFFER_ATTRIBUTE Struct_UART_Manage_Object UART3_Manage_Object;
UART_DMA_BUFFER_ATTRIBUTE Struct_UART_Manage_Object UART4_Manage_Object;
UART_DMA_BUFFER_ATTRIBUTE Struct_UART_Manage_Object UART5_Manage_Object;
UART_DMA_BUFFER_ATTRIBUTE Struct_UART_Manage_Object UART6_Manage_Object;
// UART_DMA_BUFFER_ATTRIBUTE Struct_UART_Manage_Object UART7_Manage_Object;
// UART_DMA_BUFFER_ATTRIBUTE Struct_UART_Manage_Object UART10_Manage_Object;

/* Private types -------------------------------------------------------------*/

namespace
{
/**
 * @brief 外设实例与管理对象的绑定关系
 */
struct UART_Binding
{
  USART_TypeDef *Instance;
  Struct_UART_Manage_Object *Manage_Object;
};

// 实例到管理对象映射表
const UART_Binding UART_Bindings[] =
    {
        {USART1, &UART1_Manage_Object},
        {USART2, &UART2_Manage_Object},
        {USART3, &UART3_Manage_Object},
        {UART4, &UART4_Manage_Object},
        {UART5, &UART5_Manage_Object},
        {USART6, &UART6_Manage_Object},
        // {UART7, &UART7_Manage_Object},
        // {USART10, &UART10_Manage_Object},
};

/**
 * @brief 按外设实例查找管理对象
 *
 * @param Instance 外设实例
 * @return 找到返回管理对象指针, 未登记返回nullptr
 */
Struct_UART_Manage_Object *UART_Find_Manage_Object(USART_TypeDef *Instance)
{
  for (const UART_Binding &Binding : UART_Bindings)
  {
    if (Binding.Instance == Instance)
    { 
      return Binding.Manage_Object;
    }
  }
  return nullptr;
}
} // namespace

/* Private function declarations ---------------------------------------------*/

static void UART_Clear_Buffers(Struct_UART_Manage_Object *uart_object)
{
  memset(uart_object->Tx_Buffer, 0, sizeof(uart_object->Tx_Buffer));
  memset(uart_object->Rx_Buffer, 0, sizeof(uart_object->Rx_Buffer));
}

static void UART_Clear_Rx_Buffer(Struct_UART_Manage_Object *uart_object)
{
  memset(uart_object->Rx_Buffer, 0, sizeof(uart_object->Rx_Buffer));
}

static HAL_StatusTypeDef UART_Start_Receive_To_Idle(
    UART_HandleTypeDef *huart,
    Struct_UART_Manage_Object *uart_object)
{
  if (huart == nullptr || uart_object == nullptr || huart->hdmarx == nullptr)
  {
    return HAL_ERROR;
  }

  HAL_StatusTypeDef status = HAL_UARTEx_ReceiveToIdle_DMA(
      huart,
      uart_object->Rx_Buffer,
      uart_object->Rx_Buffer_Length);
  if (status == HAL_OK)
  {
    // ReceiveToIdle enables HT internally; this driver only handles idle
    // and transfer-complete events.
    __HAL_DMA_DISABLE_IT(huart->hdmarx, DMA_IT_HT);
  }
  return status;
}

/* function prototypes -------------------------------------------------------*/

/**
 * @brief 按UART句柄查询管理对象, 可在UART_Init之前调用
 *
 * @param huart UART句柄
 * @return 找到返回管理对象指针, 空句柄或未登记实例返回nullptr
 */
Struct_UART_Manage_Object *UART_Get_Manage_Object(UART_HandleTypeDef *huart)
{
  if (huart == nullptr)
  {
    return nullptr;
  }
  return UART_Find_Manage_Object(huart->Instance);
}

/**
 * @brief 初始化UART
 *
 * @param huart UART编号
 * @param Callback_Function 处理回调函数
 * @param Rx_Buffer_Length 接收缓冲区长度
 */
void UART_Init(UART_HandleTypeDef *huart,
               UART_Call_Back Callback_Function,
               uint16_t Rx_Buffer_Length)
{
  Struct_UART_Manage_Object *uart_object = UART_Find_Manage_Object(huart->Instance);

  UART_Clear_Buffers(uart_object);
  uart_object->UART_Handler = huart;
  uart_object->Callback_Function = Callback_Function;
  uart_object->Rx_Buffer_Length = Rx_Buffer_Length;
  UART_Start_Receive_To_Idle(huart, uart_object);
}

/**
 * @brief 掉线重新初始化UART
 *
 * @param huart UART编号
 */
void UART_Reinit(UART_HandleTypeDef *huart)
{
  Struct_UART_Manage_Object *uart_object = UART_Find_Manage_Object(huart->Instance);

  UART_Clear_Rx_Buffer(uart_object);
  UART_Start_Receive_To_Idle(huart, uart_object);
}

/**
 * @brief 发送JustFloat协议数据帧
 *
 * @param uart_obj UART管理对象指针
 * @param float_data 浮点数据数组指针
 * @param channel_count 通道数量
 * @return uint8_t HAL状态
 */
uint8_t UART_Send_JustFloat(struct Struct_UART_Manage_Object *uart_obj,
                            float *float_data,
                            uint8_t channel_count)
{
  // 检查参数有效性
  if (uart_obj == NULL || float_data == NULL || channel_count == 0)
  {
    return HAL_ERROR;
  }

  // 计算数据长度（字节数）
  uint16_t data_length = channel_count * sizeof(float);

  // 检查缓冲区是否足够（数据 + 4字节帧尾）
  if ((data_length + 4) > UART_BUFFER_SIZE)
  {
    return HAL_ERROR; // 缓冲区不足
  }

  // 1. 将浮点数据复制到发送缓冲区
  // STM32是小端格式，直接复制即可
  memcpy(uart_obj->Tx_Buffer, float_data, data_length);

  // 2. 添加帧尾：0x00, 0x00, 0x80, 0x7f
  uart_obj->Tx_Buffer[data_length] = 0x00;
  uart_obj->Tx_Buffer[data_length + 1] = 0x00;
  uart_obj->Tx_Buffer[data_length + 2] = 0x80;
  uart_obj->Tx_Buffer[data_length + 3] = 0x7f;

  // 3. 调用底层发送函数
  return HAL_UART_Transmit_DMA(uart_obj->UART_Handler, uart_obj->Tx_Buffer, data_length + 4);
}

/**
 * @brief 原始UART发送函数（保留）
 *
 * @param huart UART句柄
 * @param Data 数据指针
 * @param Length 长度
 * @return uint8_t HAL状态
 */
uint8_t UART_Send_Data(UART_HandleTypeDef *huart,
                       uint8_t *Data,
                       uint16_t Length)
{
  return HAL_UART_Transmit_DMA(huart, Data, Length);
}

/**
 * @brief UART的TIM定时器中断发送回调函数
 *
 */
void TIM_1ms_UART_PeriodElapsedCallback()
{
}

/**
 * @brief HAL库UART接收DMA空闲中断
 *
 * @param huart UART编号
 * @param Size 长度
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{

  Struct_UART_Manage_Object *uart_object = UART_Find_Manage_Object(huart->Instance);

  // 选择回调函数
  if (uart_object->Callback_Function != nullptr)
  {
    uart_object->Callback_Function(uart_object->Rx_Buffer, Size);
  }
  UART_Start_Receive_To_Idle(huart, uart_object);
}

/**
 * @brief HAL库UART错误中断
 *
 * @param huart UART编号
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  Struct_UART_Manage_Object *uart_object = UART_Find_Manage_Object(huart->Instance);
  UART_Start_Receive_To_Idle(huart, uart_object);
}

/************************ COPYRIGHT(C) SUST-Robozb *************************/
