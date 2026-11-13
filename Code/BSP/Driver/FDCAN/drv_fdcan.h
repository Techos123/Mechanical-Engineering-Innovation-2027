/**
 * @file drv_fdcan.h
 * @author yssickjgd (1345578933@qq.com)
 * @brief 仿照USTC-RoboWalker改写的CAN通信初始化与配置流程
 * @version 1.0
 * @date 2026-11-04 1.0 更加精简的代码和更好的移植性（编译期常量映射表 + 单一查找函数）
 *
 * @copyright SUST-Robozb
 *
 */

#ifndef DRV_FDCAN_H
#define DRV_FDCAN_H

/* Includes ------------------------------------------------------------------*/

#include "sys_timestamp.h"
#include "fdcan.h"
#include "stm32h7xx_hal.h"
#include <string.h>

/* Exported macros -----------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/

/**
 * @brief CAN通信接收回调函数数据类型
 *
 */
typedef void (*CAN_Callback)(FDCAN_RxHeaderTypeDef &Header, uint8_t *Buffer);

enum class CAN_Frame_Type : uint32_t
{
    Standard = FDCAN_STANDARD_ID,
    Extended = FDCAN_EXTENDED_ID
};

/**
 * @brief CAN FD 数据段可变波特率(BRS)选项
 *
 */
enum class CAN_Bit_Rate_Switch : uint32_t
{
    Off = FDCAN_BRS_OFF,
    On = FDCAN_BRS_ON
};

/**
 * @brief CAN通信处理结构体
 *
 */
struct Struct_CAN_Manage_Object
{
    FDCAN_HandleTypeDef *CAN_Handler;
    CAN_Frame_Type Frame_Type;
    CAN_Callback Callback_Function;
    // 可选的扩展数据帧接收回调

    // 与接收相关的数据
    FDCAN_RxHeaderTypeDef Rx_Header;
    uint8_t Rx_Buffer[64];

    // 接收时间戳
    uint64_t Rx_Timestamp;
};

/* Exported variables ---------------------------------------------------------*/


extern struct Struct_CAN_Manage_Object CAN1_Manage_Object;
extern struct Struct_CAN_Manage_Object CAN2_Manage_Object;
extern struct Struct_CAN_Manage_Object CAN3_Manage_Object;

extern uint8_t CAN1_0x1fe_Tx_Data[];
extern uint8_t CAN1_0x1ff_Tx_Data[];
extern uint8_t CAN1_0x200_Tx_Data[];
extern uint8_t CAN1_0x2fe_Tx_Data[];
extern uint8_t CAN1_0x2ff_Tx_Data[];
extern uint8_t CAN1_0x3fe_Tx_Data[];
extern uint8_t CAN1_0x4fe_Tx_Data[];

extern uint8_t CAN2_0x1fe_Tx_Data[];
extern uint8_t CAN2_0x1ff_Tx_Data[];
extern uint8_t CAN2_0x200_Tx_Data[];
extern uint8_t CAN2_0x2fe_Tx_Data[];
extern uint8_t CAN2_0x2ff_Tx_Data[];
extern uint8_t CAN2_0x3fe_Tx_Data[];
extern uint8_t CAN2_0x4fe_Tx_Data[];

extern uint8_t CAN3_0x1fe_Tx_Data[];
extern uint8_t CAN3_0x1ff_Tx_Data[];
extern uint8_t CAN3_0x200_Tx_Data[];
extern uint8_t CAN3_0x2fe_Tx_Data[];
extern uint8_t CAN3_0x2ff_Tx_Data[];
extern uint8_t CAN3_0x3fe_Tx_Data[];
extern uint8_t CAN3_0x4fe_Tx_Data[];


/* Exported function declarations ---------------------------------------------*/

/**
 * @brief Initialize CAN with a configurable mask filter.
 * @param FilterID1 Filter identifier to match.
 * @param FilterID2 Identifier mask; zero matches all IDs of the selected type.
 */
void CAN_Init(FDCAN_HandleTypeDef *hfdcan, CAN_Frame_Type Frame_Type,
              CAN_Callback Callback_Function, uint32_t FilterID1 = 0x00000000U,
              uint32_t FilterID2 = 0x00000000U);

/**
 * @brief 发送一帧经典 CAN 数据帧
 *
 * @param hfdcan FDCAN 句柄
 * @param ID 帧 ID, 标准帧/扩展帧沿用 CAN_Init 时的设置
 * @param Data 数据首地址, 需至少 DLC 字节
 * @param DLC 数据长度码, 仅支持 0~8; 9~15 为 FD 专用, 返回 HAL_ERROR
 * @return uint8_t HAL_OK 成功, HAL_ERROR 参数不满足
 */
uint8_t CAN_Transmit_Data(FDCAN_HandleTypeDef *hfdcan, uint32_t ID, const uint8_t *Data, uint8_t DLC);

/**
 * @brief 发送一帧 CAN FD 数据帧, 可选数据段可变波特率
 *
 * @param hfdcan FDCAN 句柄
 * @param ID 帧 ID, 标准帧/扩展帧沿用 CAN_Init 时的设置
 * @param Data 数据首地址, 需至少 DLC 对应字节数
 * @param DLC 数据长度码 0~15, 按 FD 规范对应 0~8/12/16/20/24/32/48/64 字节
 * @param Bit_Rate_Switch 数据段是否切换到数据波特率
 * @return uint8_t HAL_OK 成功, HAL_ERROR 参数或外设配置不满足
 * @note 需先在 CubeMX 中把外设配置为 FD with BRS, 且 Tx/Rx 元素尺寸为 64 字节,
 *       否则本函数返回 HAL_ERROR; 详细配置项见 drv_fdcan.cpp 中本函数的实现注释
 */
uint8_t FDCAN_Transmit_Data(FDCAN_HandleTypeDef *hfdcan, uint32_t ID, const uint8_t *Data,
                            uint8_t DLC, CAN_Bit_Rate_Switch Bit_Rate_Switch);

void TIM_100us_CAN_PeriodElapsedCallback();

void TIM_1ms_CAN_PeriodElapsedCallback();

#endif

