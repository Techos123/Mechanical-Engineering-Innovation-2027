/**
 * @file drv_can.h
 * @author yssickjgd (1345578933@qq.com)
 * @brief 仿照SCUT-Robotlab改写的CAN通信初始化与配置流程, 经典CAN(bxCAN)版本
 * @version 3.4
 * @date 2023-08-02 0.1 23赛季定稿
 * @date 2023-11-10 1.1 修改成cpp
 * @date 2024-01-01 1.2 官方6020驱动更新, 适配电压控制与电流控制
 * @date 2024-03-09 1.3 适配新赛季超级电容, 24赛季定稿
 * @date 2024-08-19 2.1 适配达妙电机
 * @date 2024-08-22 2.2 新增回调函数空指针判定
 * @date 2025-08-13 3.1 适配达妙MC02板
 * @date 2026-11-04 3.2 更加精简的代码和更好的移植性（编译期常量映射表 + 单一查找函数）
 * @date 2026-11-04 3.3 由FDCAN版本(drv_fdcan)移植为经典CAN(bxCAN)版本
 * @date 2026-11-07 3.4 与drv_fdcan保持一致: 单一帧类型 + 可配置掩码过滤器, 移除冗余判空与防御逻辑
 *
 * @note 本文件面向带 bxCAN 外设的芯片(F0/F1/F3/F4/F7/L4 等), 全部使用 HAL_CAN_* 接口;
 *       仅有 FDCAN 外设的芯片(如 H7 系列)请使用 FDCAN 版本(drv_fdcan.h/.cpp)。
 *
 * @copyright USTC-RoboWalker (c) 2023-2025
 *
 */

#ifndef DRV_CAN_H
#define DRV_CAN_H

/* Includes ------------------------------------------------------------------*/

#include "sys_timestamp.h"
#include "can.h"
#include <string.h>

/* Exported macros -----------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/

/**
 * @brief CAN通信接收回调函数数据类型
 *
 */
typedef void (*CAN_Callback)(CAN_RxHeaderTypeDef &Header, uint8_t *Buffer);

enum class CAN_Frame_Type : uint32_t
{
    Standard = CAN_ID_STD,
    Extended = CAN_ID_EXT
};

/**
 * @brief CAN通信处理结构体
 *
 */
struct Struct_CAN_Manage_Object
{
    CAN_HandleTypeDef *CAN_Handler;
    CAN_Frame_Type Frame_Type;
    CAN_Callback Callback_Function;

    // 与接收相关的数据
    CAN_RxHeaderTypeDef Rx_Header;
    uint8_t Rx_Buffer[8];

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
 * @return HAL_OK only when filter, notifications and CAN start all succeed.
 */
HAL_StatusTypeDef CAN_Init(CAN_HandleTypeDef *hcan, CAN_Frame_Type Frame_Type,
              CAN_Callback Callback_Function, uint32_t FilterID1 = 0x00000000U,
              uint32_t FilterID2 = 0x00000000U);

/**
 * @brief 发送一帧经典 CAN 数据帧
 *
 * @param hcan CAN 句柄
 * @param ID 帧 ID, 标准帧/扩展帧沿用 CAN_Init 时的设置
 * @param Data 数据首地址, 需至少 DLC 字节
 * @param DLC 数据长度码, 由调用方保证 0~8
 * @return uint8_t HAL_OK 成功, 其余为 HAL 错误
 */
uint8_t CAN_Transmit_Data(CAN_HandleTypeDef *hcan, uint32_t ID, const uint8_t *Data, uint8_t DLC);

void TIM_100us_CAN_PeriodElapsedCallback();

void TIM_1ms_CAN_PeriodElapsedCallback();

#endif

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
