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


#ifndef DRV_UART_H
#define DRV_UART_H

/* Includes ------------------------------------------------------------------*/

#include "stm32f4xx_hal.h"
#include "usart.h"
#include <string.h>

/* Exported macros -----------------------------------------------------------*/

// 缓冲区字节长度
#define UART_BUFFER_SIZE 512

    /* Exported types ------------------------------------------------------------*/

    /**
     * @brief UART通信接收回调函数数据类型
     *
     */
    typedef void (*UART_Call_Back)(uint8_t *Buffer, uint16_t Length);

/**
 * @brief UART通信处理结构体
 */
struct Struct_UART_Manage_Object
{
    UART_HandleTypeDef *UART_Handler;
    uint8_t Tx_Buffer[UART_BUFFER_SIZE];
    uint8_t Rx_Buffer[UART_BUFFER_SIZE];
    uint16_t Rx_Buffer_Length;
    UART_Call_Back Callback_Function;
};

/* Exported variables --------------------------------------------------------*/

// extern bool init_finished;

extern Struct_UART_Manage_Object UART1_Manage_Object;
extern Struct_UART_Manage_Object UART2_Manage_Object;
extern Struct_UART_Manage_Object UART3_Manage_Object;
extern Struct_UART_Manage_Object UART4_Manage_Object;
extern Struct_UART_Manage_Object UART5_Manage_Object;
extern Struct_UART_Manage_Object UART6_Manage_Object;
extern Struct_UART_Manage_Object UART7_Manage_Object;
extern Struct_UART_Manage_Object UART10_Manage_Object;

/* Exported function declarations --------------------------------------------*/

Struct_UART_Manage_Object *UART_Get_Manage_Object(UART_HandleTypeDef *huart);

void UART_Init(UART_HandleTypeDef *huart, UART_Call_Back Callback_Function, uint16_t Rx_Buffer_Length);

void UART_Reinit(UART_HandleTypeDef *huart);

uint8_t UART_Send_JustFloat(struct Struct_UART_Manage_Object *uart_obj, float *float_data, uint8_t channel_count);

uint8_t UART_Send_Data(UART_HandleTypeDef *huart, uint8_t *Data, uint16_t Length);

void TIM_1ms_UART_PeriodElapsedCallback();

#endif


/************************ COPYRIGHT(C) SUST-Robozb **************************/
