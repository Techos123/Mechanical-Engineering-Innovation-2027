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
#include "drv_fdcan.h"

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
  FDCAN_GlobalTypeDef *Instance;
  Struct_CAN_Manage_Object *Manage_Object;
};

const CAN_Binding CAN_Bindings[] =
    {
        {FDCAN1, &CAN1_Manage_Object},
#if defined(FDCAN2)
        {FDCAN2, &CAN2_Manage_Object},
#endif
#if defined(FDCAN3)
        {FDCAN3, &CAN3_Manage_Object},
#endif
};

Struct_CAN_Manage_Object *CAN_Find_Manage_Object(FDCAN_GlobalTypeDef *Instance)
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

// CAN FD 各 DLC 码对应的载荷字节数
const uint8_t CAN_DLC_To_Bytes[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};
} // namespace

/* Private functions ---------------------------------------------------------*/

/**
 * @brief Configure a filter that accepts only the selected data-frame ID type.
 * @param FilterID1 Filter identifier to match.
 * @param FilterID2 Identifier mask; set bits participate in matching.
 */
static void can_filter_mask_config(FDCAN_HandleTypeDef *hfdcan, CAN_Frame_Type Frame_Type, uint32_t FilterID1, uint32_t FilterID2)
{
  FDCAN_FilterTypeDef can_filter_init_structure = {};

  can_filter_init_structure.IdType = static_cast<uint32_t>(Frame_Type);
  can_filter_init_structure.FilterIndex = 0;
  can_filter_init_structure.FilterType = FDCAN_FILTER_MASK;
  can_filter_init_structure.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  can_filter_init_structure.FilterID1 = FilterID1;
  can_filter_init_structure.FilterID2 = FilterID2;
  HAL_FDCAN_ConfigFilter(hfdcan, &can_filter_init_structure);

  // Reject standard and extended frames that do not match a configured filter.
  HAL_FDCAN_ConfigGlobalFilter(hfdcan,
                               FDCAN_REJECT,
                               FDCAN_REJECT,
                               FDCAN_REJECT_REMOTE,
                               FDCAN_REJECT_REMOTE);

  HAL_FDCAN_ActivateNotification(hfdcan,
                                 FDCAN_IT_RX_FIFO0_NEW_MESSAGE |
                                     FDCAN_IT_BUS_OFF |
                                     FDCAN_IT_ERROR_PASSIVE |
                                     FDCAN_IT_ARB_PROTOCOL_ERROR |
                                     FDCAN_IT_DATA_PROTOCOL_ERROR,
                                 0);
}

/**
 * @brief Initialize one FDCAN peripheral with one selected ID type.
 * @param FilterID1 Filter identifier to match.
 * @param FilterID2 Identifier mask; set bits participate in matching.
 */
void CAN_Init(FDCAN_HandleTypeDef *hfdcan, CAN_Frame_Type Frame_Type,
              CAN_Callback Callback_Function, uint32_t FilterID1, uint32_t FilterID2)
{
  if (hfdcan == nullptr ||
      (Frame_Type != CAN_Frame_Type::Standard && Frame_Type != CAN_Frame_Type::Extended))
  {
    return;
  }

  Struct_CAN_Manage_Object *can_object = CAN_Find_Manage_Object(hfdcan->Instance);
  if (can_object == nullptr)
  {
    return;
  }

  can_object->CAN_Handler = hfdcan;
  can_object->Frame_Type = Frame_Type;
  can_object->Callback_Function = Callback_Function;

  can_filter_mask_config(hfdcan, Frame_Type, FilterID1, FilterID2);

  HAL_FDCAN_Start(hfdcan);
}

/**
 * @brief 发送一帧经典 CAN 数据帧
 *
 * @param hfdcan FDCAN 句柄
 * @param ID 帧 ID, 标准帧/扩展帧沿用 CAN_Init 时的设置
 * @param Data 数据首地址, 需至少 DLC 字节
 * @param DLC 数据长度码, 仅支持 0~8
 * @return uint8_t HAL_OK 成功, HAL_ERROR 参数不满足
 */
uint8_t CAN_Transmit_Data(FDCAN_HandleTypeDef *hfdcan, uint32_t ID, const uint8_t *Data, uint8_t DLC)
{

  Struct_CAN_Manage_Object *can_object = CAN_Find_Manage_Object(hfdcan->Instance);

  // HAL 按 4 字节整字读取载荷, 1~7 字节时会多读, 用零填充暂存区规避越界
  uint8_t tx_data[8] = {};
  memcpy(tx_data, Data, CAN_DLC_To_Bytes[DLC]);

  FDCAN_TxHeaderTypeDef tx_header = {};

  tx_header.Identifier = ID;
  tx_header.IdType = static_cast<uint32_t>(can_object->Frame_Type);
  tx_header.TxFrameType = FDCAN_DATA_FRAME;
  tx_header.DataLength = DLC;
  tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  tx_header.BitRateSwitch = FDCAN_BRS_OFF;
  tx_header.FDFormat = FDCAN_CLASSIC_CAN;
  tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  tx_header.MessageMarker = 0;

  return HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &tx_header, tx_data);
}

/**
 * @brief 发送一帧 CAN FD 数据帧, 可选数据段可变波特率
 *
 * @param hfdcan FDCAN 句柄
 * @param ID 帧 ID, 标准帧/扩展帧沿用 CAN_Init 时的设置
 * @param Data 数据首地址, 需至少 DLC 对应字节数
 * @param DLC 数据长度码 0~15, 按 FD 规范对应 0~8/12/16/20/24/32/48/64 字节
 * @param Bit_Rate_Switch 数据段是否切换到数据波特率
 * @return uint8_t HAL_OK 成功, HAL_ERROR 参数或外设配置不满足
 *
 * @note 使用前需先在 CubeMX 中完成以下配置(或手工修改 Core/Src/fdcan.c 中对应字段),
 *       否则本函数无法发出 FD 帧:
 *       1. Frame Format = FD with Bit Rate Switching
 *          -> hfdcan3.Init.FrameFormat = FDCAN_FRAME_FD_BRS;
 *          当前为 FDCAN_FRAME_CLASSIC 时, 本函数直接返回 HAL_ERROR;
 *       2. Tx FIFO/Queue element size = 64 bytes
 *          -> hfdcan3.Init.TxElmtSize = FDCAN_DATA_BYTES_64;
 *          仍为 8 字节时, DLC>8 的帧会被 HAL 越界写入消息 RAM, 且无任何报错;
 *       3. 需要接收 FD 帧时, Rx FIFO0 element size = 64 bytes
 *          -> hfdcan3.Init.RxFifo0ElmtSize = FDCAN_DATA_BYTES_64;
 *       4. 需要 BRS 真正提速时, 数据段时序需高于仲裁段
 *          -> DataPrescaler / DataTimeSeg1 / DataTimeSeg2;
 *          当前仲裁段与数据段均为 1 Mbit/s, BRS 位会置位但速率不变;
 *       5. 以上配置需同步到 .ioc, 否则 CubeMX 重新生成会还原.
 *       当前工程 MX_FDCAN3_Init() 仍是经典模式 + 8 字节元素,
 *       因此在完成上述配置前, 本函数只会返回 HAL_ERROR.
 */
uint8_t FDCAN_Transmit_Data(FDCAN_HandleTypeDef *hfdcan, uint32_t ID, const uint8_t *Data,
                            uint8_t DLC, CAN_Bit_Rate_Switch Bit_Rate_Switch)
{

  Struct_CAN_Manage_Object *can_object = CAN_Find_Manage_Object(hfdcan->Instance);

  // 需配置: hfdcan3.Init.TxElmtSize = FDCAN_DATA_BYTES_64 (CubeMX: Tx element size = 64 bytes),
  // 否则 DLC>8 时 HAL 会写穿 8 字节的发送元素并破坏消息 RAM
  // HAL 按 4 字节整字读取载荷, 用零填充暂存区规避非整字长度的越界读
  uint8_t tx_data[64] = {};
  memcpy(tx_data, Data, CAN_DLC_To_Bytes[DLC]);

  FDCAN_TxHeaderTypeDef tx_header = {};

  tx_header.Identifier = ID;
  tx_header.IdType = static_cast<uint32_t>(can_object->Frame_Type);
  tx_header.TxFrameType = FDCAN_DATA_FRAME;
  tx_header.DataLength = DLC;
  tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  tx_header.BitRateSwitch = static_cast<uint32_t>(Bit_Rate_Switch);
  tx_header.FDFormat = FDCAN_FD_CAN;
  tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  tx_header.MessageMarker = 0;

  return HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &tx_header, tx_data);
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
// void TIM_1ms_CAN_PeriodElapsedCallback()
// {
//   CAN_Transmit_Data(&hfdcan3, 0x200, CAN3_0x200_Tx_Data, 8);
// }

/**
 * @brief Receive only data frames matching the selected ID type.
 */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
  (void)RxFifo0ITs;

  Struct_CAN_Manage_Object *can_object = CAN_Find_Manage_Object(hfdcan->Instance);
  if (can_object == nullptr)
  {
    return;
  }

  while (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0,
                                &can_object->Rx_Header,
                                can_object->Rx_Buffer) == HAL_OK)
  {
    if (can_object->Rx_Header.IdType != static_cast<uint32_t>(can_object->Frame_Type) ||
        can_object->Rx_Header.RxFrameType != FDCAN_DATA_FRAME)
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
 * @brief FDCAN error status callback.
 */
void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t ErrorStatusITs)
{
  if ((ErrorStatusITs & FDCAN_IT_BUS_OFF) != RESET)
  {
    HAL_FDCAN_Stop(hfdcan);
    HAL_FDCAN_Start(hfdcan);
  }
}
