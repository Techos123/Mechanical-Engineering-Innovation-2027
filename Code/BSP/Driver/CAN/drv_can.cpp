/**
 * @file drv_can.cpp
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
 * @copyright USTC-RoboWalker (c) 2023-2025
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "drv_can.h"

/* Private variables ---------------------------------------------------------*/

Struct_CAN_Manage_Object CAN1_Manage_Object = {nullptr, CAN_Frame_Type::Standard, nullptr};
Struct_CAN_Manage_Object CAN2_Manage_Object = {nullptr, CAN_Frame_Type::Standard, nullptr};
Struct_CAN_Manage_Object CAN3_Manage_Object = {nullptr, CAN_Frame_Type::Standard, nullptr};

// CAN transmit buffers

// CAN1
uint8_t CAN1_0x1fe_Tx_Data[8];
uint8_t CAN1_0x1ff_Tx_Data[8];
uint8_t CAN1_0x200_Tx_Data[8];
uint8_t CAN1_0x2fe_Tx_Data[8];
uint8_t CAN1_0x2ff_Tx_Data[8];
uint8_t CAN1_0x3fe_Tx_Data[8];
uint8_t CAN1_0x4fe_Tx_Data[8];

// CAN2
uint8_t CAN2_0x1fe_Tx_Data[8];
uint8_t CAN2_0x1ff_Tx_Data[8];
uint8_t CAN2_0x200_Tx_Data[8];
uint8_t CAN2_0x2fe_Tx_Data[8];
uint8_t CAN2_0x2ff_Tx_Data[8];
uint8_t CAN2_0x3fe_Tx_Data[8];
uint8_t CAN2_0x4fe_Tx_Data[8];

// CAN3
uint8_t CAN3_0x1fe_Tx_Data[8];
uint8_t CAN3_0x1ff_Tx_Data[8];
uint8_t CAN3_0x200_Tx_Data[8];
uint8_t CAN3_0x2fe_Tx_Data[8];
uint8_t CAN3_0x2ff_Tx_Data[8];
uint8_t CAN3_0x3fe_Tx_Data[8];
uint8_t CAN3_0x4fe_Tx_Data[8];

/* Private types -------------------------------------------------------------*/

namespace
{
struct CAN_Binding
{
    CAN_TypeDef *Instance;
    Struct_CAN_Manage_Object *Manage_Object;
};

const CAN_Binding CAN_Bindings[] =
{
    {CAN1, &CAN1_Manage_Object},
#if defined(CAN2)
    {CAN2, &CAN2_Manage_Object},
#endif
#if defined(CAN3)
    {CAN3, &CAN3_Manage_Object},
#endif
};

Struct_CAN_Manage_Object *CAN_Find_Manage_Object(CAN_TypeDef *Instance)
{
    for (const CAN_Binding &Binding : CAN_Bindings)
    {
        if (Binding.Instance == Instance)
        {
            return Binding.Manage_Object;
        }
    }
    return nullptr;
}

/**
 * @brief 当前CAN实例的过滤器组起始编号
 *
 * @param hcan CAN句柄
 * @return uint32_t 过滤器组起始编号
 * @note F1/F4等双CAN芯片上, CAN1与CAN2共用28组过滤器, CAN2从第14组开始;
 *       单CAN芯片与CAN3均从第0组开始。CAN1/CAN2的过滤器组由HAL通过CAN1统一访问,
 *       因此这里给出的是物理组号, 移植到其他芯片时按需修改。
 */
uint32_t CAN_Get_Filter_Bank_Base(const CAN_HandleTypeDef *hcan)
{
#if defined(CAN2)
    return ((hcan->Instance == CAN2) ? 14U : 0U);
#else
    (void)hcan;
    return 0U;
#endif
}
} // namespace

/* Private functions ---------------------------------------------------------*/

/**
 * @brief Configure a filter that accepts only the selected data-frame ID type.
 * @param FilterID1 Filter identifier to match.
 * @param FilterID2 Identifier mask; set bits participate in matching.
 */
static HAL_StatusTypeDef can_filter_mask_config(CAN_HandleTypeDef *hcan, CAN_Frame_Type Frame_Type,
                                   uint32_t FilterID1, uint32_t FilterID2)
{
    CAN_FilterTypeDef can_filter_init_structure = {};

    can_filter_init_structure.FilterBank = CAN_Get_Filter_Bank_Base(hcan);
    can_filter_init_structure.FilterMode = CAN_FILTERMODE_IDMASK;
    can_filter_init_structure.FilterScale = CAN_FILTERSCALE_32BIT;
    can_filter_init_structure.FilterFIFOAssignment = CAN_FILTER_FIFO0;

    // 32位掩码模式下FR1/FR2的布局为 STID[10:0] | EXID[17:0] | IDE | RTR,
    // 掩码中置1的位参与比较; IDE/RTR 两位固定置1, 由硬件拒绝另一种ID类型与全部遥控帧
    if (Frame_Type == CAN_Frame_Type::Standard)
    {
        can_filter_init_structure.FilterIdHigh = (FilterID1 & 0x7FFU) << 5U;
        can_filter_init_structure.FilterIdLow = 0x00000000U;
        can_filter_init_structure.FilterMaskIdHigh = (FilterID2 & 0x7FFU) << 5U;
        can_filter_init_structure.FilterMaskIdLow = 0x00000006U;
    }
    else
    {
        can_filter_init_structure.FilterIdHigh = (FilterID1 >> 13U) & 0x0000FFFFU;
        can_filter_init_structure.FilterIdLow = ((FilterID1 << 3U) & 0x0000FFFFU) | CAN_ID_EXT;
        can_filter_init_structure.FilterMaskIdHigh = (FilterID2 >> 13U) & 0x0000FFFFU;
        can_filter_init_structure.FilterMaskIdLow = ((FilterID2 << 3U) & 0x0000FFFFU) | 0x00000006U;
    }

    can_filter_init_structure.FilterActivation = CAN_FILTER_ENABLE;
    // CAN2的过滤器组起始编号固定为14, 与CAN_Get_Filter_Bank_Base中的偏移保持一致
    can_filter_init_structure.SlaveStartFilterBank = 14U;
    return HAL_CAN_ConfigFilter(hcan, &can_filter_init_structure);
}

/**
 * @brief Initialize one CAN peripheral with one selected ID type.
 * @param FilterID1 Filter identifier to match.
 * @param FilterID2 Identifier mask; set bits participate in matching.
 */
HAL_StatusTypeDef CAN_Init(CAN_HandleTypeDef *hcan, CAN_Frame_Type Frame_Type,
              CAN_Callback Callback_Function, uint32_t FilterID1, uint32_t FilterID2)
{
    if (hcan == nullptr ||
        (Frame_Type != CAN_Frame_Type::Standard && Frame_Type != CAN_Frame_Type::Extended))
    {
        return HAL_ERROR;
    }

    Struct_CAN_Manage_Object *can_object = CAN_Find_Manage_Object(hcan->Instance);
    if (can_object == nullptr)
    {
        return HAL_ERROR;
    }

    can_object->CAN_Handler = hcan;
    can_object->Frame_Type = Frame_Type;
    can_object->Callback_Function = Callback_Function;

    HAL_StatusTypeDef status = can_filter_mask_config(hcan, Frame_Type, FilterID1, FilterID2);
    if (status != HAL_OK)
    {
        return status;
    }

    status = HAL_CAN_ActivateNotification(hcan,
                                          CAN_IT_RX_FIFO0_MSG_PENDING |
                                              CAN_IT_BUSOFF |
                                              CAN_IT_ERROR_PASSIVE |
                                              CAN_IT_ERROR);
    if (status != HAL_OK)
    {
        return status;
    }

    return HAL_CAN_Start(hcan);
}

/**
 * @brief 发送一帧经典 CAN 数据帧
 *
 * @param hcan CAN 句柄
 * @param ID 帧 ID, 标准帧/扩展帧沿用 CAN_Init 时的设置
 * @param Data 数据首地址, 需至少 DLC 字节
 * @param DLC 数据长度码, 由调用方保证 0~8
 * @return uint8_t HAL_OK 成功, 其余为 HAL 错误
 */
uint8_t CAN_Transmit_Data(CAN_HandleTypeDef *hcan, uint32_t ID, const uint8_t *Data, uint8_t DLC)
{

    Struct_CAN_Manage_Object *can_object = CAN_Find_Manage_Object(hcan->Instance);

    // HAL 固定按 8 字节写满发送邮箱, DLC<8 时会多读 Data, 用零填充暂存区规避越界读
    uint8_t tx_data[8] = {};
    memcpy(tx_data, Data, DLC);

    CAN_TxHeaderTypeDef tx_header = {};
    uint32_t tx_mailbox = 0U;

    tx_header.StdId = (can_object->Frame_Type == CAN_Frame_Type::Standard) ? ID : 0x00000000U;
    tx_header.ExtId = (can_object->Frame_Type == CAN_Frame_Type::Extended) ? ID : 0x00000000U;
    tx_header.IDE = static_cast<uint32_t>(can_object->Frame_Type);
    tx_header.RTR = CAN_RTR_DATA;
    tx_header.DLC = DLC;
    tx_header.TransmitGlobalTime = DISABLE;

    return HAL_CAN_AddTxMessage(hcan, &tx_header, tx_data, &tx_mailbox);
}

/**
 * @brief CAN timer callback.
 */
void TIM_100us_CAN_PeriodElapsedCallback()
{
}

/**
 * @brief CAN timer callback.
 */
void TIM_1ms_CAN_PeriodElapsedCallback()
{
    // 工程胶水: 句柄与报文按项目实际配置修改, 并确认 can.h 中已声明该句柄
    // CAN_Transmit_Data(&hcan3, 0x200, CAN3_0x200_Tx_Data, 8);
}

/**
 * @brief Receive only data frames matching the selected ID type.
 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    Struct_CAN_Manage_Object *can_object = CAN_Find_Manage_Object(hcan->Instance);
    if (can_object == nullptr)
    {
        return;
    }

    while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) != 0U)
    {
        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0,
                                 &can_object->Rx_Header,
                                 can_object->Rx_Buffer) != HAL_OK)
        {
            break;
        }

        if (can_object->Rx_Header.IDE != static_cast<uint32_t>(can_object->Frame_Type) ||
            can_object->Rx_Header.RTR != CAN_RTR_DATA)
        {
            continue;
        }

        can_object->Rx_Timestamp = SYS_Timestamp.Get_Current_Timestamp();

        if (can_object->Callback_Function != nullptr)
        {
            can_object->Callback_Function(can_object->Rx_Header, can_object->Rx_Buffer);
        }
    }
}

/**
 * @brief CAN error callback.
 */
void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan)
{
    if ((hcan->ErrorCode & HAL_CAN_ERROR_BOF) != 0U)
    {
        HAL_CAN_Stop(hcan);
        HAL_CAN_Start(hcan);
    }
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
