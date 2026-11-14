/**
 * @file dvc_motor_pd42s1.cpp
 * @brief PD42S1 闭环步进电机配置与操作
 */

/* Includes ------------------------------------------------------------------*/

#include "dvc_motor_pd42s1.h"
#include "alg_basic.h"
#include <cmath>
#include <cstring>

/* Function prototypes -------------------------------------------------------*/

/**
 * @brief 初始化本地电机对象，不发送任何 CAN 帧
 * @param hcan CAN 句柄，支持 CAN1、CAN2、CAN3
 * @param __Slave_Address 协议从机地址，0 广播，1~255 从机/分组；不校验
 * @param __Gearbox_Rate 电机轴转速 / 输出轴转速，有限正数，默认 1
 * @note 在启用本对象的接收和周期调度前调用，不与这些回调并发执行。
 *       调用方保证 hcan 非空且对应受支持的 CAN 实例，减速比为有限正数；本函数不校验入参。
 *       CAN 外设初始化及 CAN_Init 由应用层完成，且必须使用扩展帧：
 *       CAN_Init(&hcanX, CAN_Frame_Type::Extended, 回调)
 *       发送 ID 固定 0x1001，接收不按 CAN ID 过滤，只按从机地址识别。
 */
void Class_Motor_PD42S1::Init(CAN_HandleTypeDef *hcan,
                              uint8_t __Slave_Address,
                              float __Gearbox_Rate)
{
  if (hcan->Instance == CAN1)
  {
    CAN_Manage_Object = &CAN1_Manage_Object;
  }
#if defined(CAN2)
  else if (hcan->Instance == CAN2)
  {
    CAN_Manage_Object = &CAN2_Manage_Object;
  }
#endif
#if defined(CAN3)
  else if (hcan->Instance == CAN3)
  {
    CAN_Manage_Object = &CAN3_Manage_Object;
  }
#endif

  CAN_Handler = hcan;
  Slave_Address = __Slave_Address;
  Gearbox_Rate = __Gearbox_Rate;
}

/**
 * @brief 设置输出轴目标角速度，并直接发送 0xF1 速度指令
 * @param __Target_Omega 目标角速度，rad/s，正负表示正反转，零值正常发送
 * @note 调用处保证完整指令之间至少间隔 2 ms，发送邮箱至少有两个空位，
 *       并避免其他发送操作并发插入这两段数据。不等待电机应答。
 *       调用方保证目标速度及换算结果为有限值；本函数不校验参数合法性。
 *       两帧提交成功后才更新 Target_Omega, 不代表已在总线上发送成功。
 * @return HAL_OK 两帧已入邮箱; HAL_BUSY 邮箱不足; 其余值为CAN状态/提交错误。
 */
HAL_StatusTypeDef Class_Motor_PD42S1::Set_Target_Omega(const float &__Target_Omega)
{
  if (HAL_CAN_GetState(CAN_Handler) != HAL_CAN_STATE_LISTENING)
  {
    return HAL_ERROR;
  }

  float speed_rpm = std::fabs(__Target_Omega) * Gearbox_Rate / BASIC_MATH_RPM_TO_RADPS;
  if (speed_rpm > 6000.0f)
  {
    speed_rpm = 6000.0f;
  }
  if (speed_rpm > 0.0f && speed_rpm < 0.1f)
  {
    speed_rpm = 0.1f;
  }

  // 协议有效长度 11 字节，按 8 + 3 字节发送
  uint8_t tx_data[11] = {0};
  tx_data[0] = 0xC5;
  tx_data[1] = Slave_Address;
  tx_data[2] = 0xF1;
  tx_data[3] = (__Target_Omega < 0.0f) ? 1U : 0U;
  tx_data[4] = Speed_Acceleration;
  Basic_Math_Endian_Reverse_32(&speed_rpm, &tx_data[5]);
  tx_data[9] = Basic_Math_Sum_8(tx_data, 9);
  tx_data[10] = 0x5C;

  Tx_Transaction_Busy = true;
  if (HAL_CAN_GetTxMailboxesFreeLevel(CAN_Handler) < 2U)
  {
    Tx_Transaction_Busy = false;
    return HAL_BUSY;
  }

  HAL_StatusTypeDef status = static_cast<HAL_StatusTypeDef>(
      CAN_Transmit_Data(CAN_Handler, CAN_Tx_ID, tx_data, 8));
  if (status == HAL_OK)
  {
    status = static_cast<HAL_StatusTypeDef>(
        CAN_Transmit_Data(CAN_Handler, CAN_Tx_ID, &tx_data[8], 3));
  }
  if (status == HAL_OK)
  {
    Target_Omega = __Target_Omega;
  }
  Tx_Transaction_Busy = false;
  return status;
}

/**
 * @brief 直接发送 0xF2 绝对位置指令
 * @param __Angle 输出轴绝对目标角度，单位度，正负表示正向和反向位置
 * @note 位置以驱动器当前零点为参考，不做单圈归一化。
 *       最大角速度使用 Absolute_Position_Omega，加减速使用 Absolute_Position_Acceleration。
 *       电机轴转速四舍五入为整数 RPM，位置按电机轴每圈 51200 计数换算并四舍五入。
 *       调用方保证已完成初始化，角度及换算结果为有限值，
 *       转速取整后在 0~6000 RPM 内，位置幅值取整后不超过 UINT32_MAX。
 *       调用处保证完整指令之间至少间隔 2 ms，发送邮箱至少有两个空位，
 *       同一 CAN 外设的发送操作串行执行，避免其他发送操作插入这两段数据。
 *       不等待电机应答。
 */
void Class_Motor_PD42S1::Set_Target_Absolute_Angle(const float &__Angle)
{
  const uint16_t speed_rpm = static_cast<uint16_t>(
      std::round(static_cast<double>(Absolute_Position_Omega) *
                 Gearbox_Rate / BASIC_MATH_RPM_TO_RADPS));
  const uint32_t position = static_cast<uint32_t>(
      std::round(std::fabs(static_cast<double>(__Angle)) *
                 Gearbox_Rate * 51200.0 / 360.0));

  // 协议有效长度 13 字节，按 8 + 5 字节发送
  uint8_t tx_data[13] = {0};
  tx_data[0] = 0xC5;
  tx_data[1] = Slave_Address;
  tx_data[2] = 0xF2;
  tx_data[3] = (__Angle < 0.0f) ? 1U : 0U;
  tx_data[4] = Absolute_Position_Acceleration;
  tx_data[5] = static_cast<uint8_t>(speed_rpm >> 8);
  tx_data[6] = static_cast<uint8_t>(speed_rpm);
  tx_data[7] = static_cast<uint8_t>(position >> 24);
  tx_data[8] = static_cast<uint8_t>(position >> 16);
  tx_data[9] = static_cast<uint8_t>(position >> 8);
  tx_data[10] = static_cast<uint8_t>(position);
  tx_data[11] = Basic_Math_Sum_8(tx_data, 11);
  tx_data[12] = 0x5C;

  Tx_Transaction_Busy = true;
  (void)CAN_Transmit_Data(CAN_Handler, CAN_Tx_ID, tx_data, 8);
  (void)CAN_Transmit_Data(CAN_Handler, CAN_Tx_ID, &tx_data[8], 5);
  Tx_Transaction_Busy = false;
}

/**
 * @brief 直接发送 0xF3 相对位置指令，每次调用执行一次相对位移
 * @param __Angle 输出轴相对角度，单位度，正负表示正反转
 * @note 最大角速度使用头文件中的 Relative_Position_Omega，默认 300 RPM；
 *       加减速使用 Relative_Position_Acceleration；速度换算后四舍五入为整数 RPM，
 *       角度按电机轴每圈 51200 计数换算并四舍五入。
 *       协议有效长度 13 字节，按 8 + 5 字节发送。
 *       调用处保证完整指令之间至少间隔 2 ms，发送邮箱至少有两个空位，
 *       并避免其他发送操作并发插入这两段数据。不等待电机应答。
 *       调用方保证角度及换算结果为有限值；本函数不校验参数合法性。
 */
void Class_Motor_PD42S1::Set_Target_Relative_Angle(const float &__Angle)
{
  double speed_rpm = std::round(static_cast<double>(Relative_Position_Omega) *
                                Gearbox_Rate / BASIC_MATH_RPM_TO_RADPS);
  if (speed_rpm < 0.0)
  {
    speed_rpm = 0.0;
  }
  else if (speed_rpm > 6000.0)
  {
    speed_rpm = 6000.0;
  }

  double position = std::round(std::fabs(static_cast<double>(__Angle)) *
                               Gearbox_Rate * 51200.0 / 360.0);
  if (position < 0.0)
  {
    position = 0.0;
  }
  else if (position > 4294967295.0)
  {
    position = 4294967295.0;
  }

  const uint16_t speed_rpm_uint16 = static_cast<uint16_t>(speed_rpm);
  const uint32_t position_uint32 = static_cast<uint32_t>(position);

  // 协议有效长度 13 字节，按 8 + 5 字节发送
  uint8_t tx_data[13] = {0};
  tx_data[0] = 0xC5;
  tx_data[1] = Slave_Address;
  tx_data[2] = 0xF3;
  tx_data[3] = (__Angle < 0.0f) ? 1U : 0U;
  tx_data[4] = Relative_Position_Acceleration;
  tx_data[5] = static_cast<uint8_t>(speed_rpm_uint16 >> 8);
  tx_data[6] = static_cast<uint8_t>(speed_rpm_uint16);
  tx_data[7] = static_cast<uint8_t>(position_uint32 >> 24);
  tx_data[8] = static_cast<uint8_t>(position_uint32 >> 16);
  tx_data[9] = static_cast<uint8_t>(position_uint32 >> 8);
  tx_data[10] = static_cast<uint8_t>(position_uint32);
  tx_data[11] = Basic_Math_Sum_8(tx_data, 11);
  tx_data[12] = 0x5C;

  Tx_Transaction_Busy = true;
  if (HAL_CAN_GetTxMailboxesFreeLevel(CAN_Handler) < 2U)
  {
    Tx_Transaction_Busy = false;
    return;
  }

  if (CAN_Transmit_Data(CAN_Handler, CAN_Tx_ID, tx_data, 8) == HAL_OK)
  {
    (void)CAN_Transmit_Data(CAN_Handler, CAN_Tx_ID, &tx_data[8], 5);
  }
  Tx_Transaction_Busy = false;
}

/**
 * @brief 直接发送 0xFA 失能指令，不等待电机应答
 * @note 调用处保证完整指令之间至少间隔 2 ms，发送邮箱有空位。
 */
void Class_Motor_PD42S1::Set_Status_DISABLE()
{
  // 协议有效长度 6 字节
  uint8_t tx_data[6] = {0};
  tx_data[0] = 0xC5;
  tx_data[1] = Slave_Address;
  tx_data[2] = 0xFA;
  tx_data[3] = 0x01;
  tx_data[4] = Basic_Math_Sum_8(tx_data, 4);
  tx_data[5] = 0x5C;

  Tx_Transaction_Busy = true;
  (void)CAN_Transmit_Data(CAN_Handler, CAN_Tx_ID, tx_data, 6);
  Tx_Transaction_Busy = false;
}

/**
 * @brief 直接发送 0xFB 指令，清除堵转、刹车和失能状态，不等待电机应答
 * @note 调用处保证完整指令之间至少间隔 2 ms，发送邮箱有空位。
 */
void Class_Motor_PD42S1::Clear_State()
{
  // 协议有效长度 5 字节
  uint8_t tx_data[5] = {0};
  tx_data[0] = 0xC5;
  tx_data[1] = Slave_Address;
  tx_data[2] = 0xFB;
  tx_data[3] = Basic_Math_Sum_8(tx_data, 3);
  tx_data[4] = 0x5C;

  Tx_Transaction_Busy = true;
  (void)CAN_Transmit_Data(CAN_Handler, CAN_Tx_ID, tx_data, 5);
  Tx_Transaction_Busy = false;
}

/**
 * @brief 直接发送 0xFC 刹车指令，不等待电机应答
 * @note 本函数不自动清状态，由业务代码按需调用 Clear_State()。
 *       调用处保证完整指令之间至少间隔 2 ms，发送邮箱有空位。
 */
void Class_Motor_PD42S1::Brake()
{
  // 协议有效长度 5 字节
  uint8_t tx_data[5] = {0};
  tx_data[0] = 0xC5;
  tx_data[1] = Slave_Address;
  tx_data[2] = 0xFC;
  tx_data[3] = Basic_Math_Sum_8(tx_data, 3);
  tx_data[4] = 0x5C;

  Tx_Transaction_Busy = true;
  (void)CAN_Transmit_Data(CAN_Handler, CAN_Tx_ID, tx_data, 5);
  Tx_Transaction_Busy = false;
}

/**
 * @brief 轮询电流、位置、速度和到位标志，每次最多提交一条查询指令
 * @note 每 1 ms 调用，使用 HAL_GetTick() 的毫秒节拍计时。
 *       上一条查询帧离开发送缓冲区后至少间隔 2 ms，再提交下一条。
 *       查询帧提交后 10 ms 仍未发出则中止并计数。
 *       发送失败时保留当前查询项，下周期重试；不阻塞、不等待电机应答。
 *       控制指令与查询指令的交错由调用处安排，保证完整指令间隔至少 2 ms；
 *       同一 CAN 外设的发送操作须串行调用，避免发送缓冲区索引被并发覆盖。
 *       反馈数据由 CAN_RxCpltCallback 解析并更新缓存，本函数仅发送查询帧。
 */
void Class_Motor_PD42S1::TIM_1ms_Process_PeriodElapsedCallback()
{
  const uint32_t now = HAL_GetTick();

  if (Feedback_Valid && (now - Last_Feedback_Tick) >= 100U)
  {
    Feedback_Valid = false;
  }

  if (Rx_Position_Pending && (now - Rx_Position_Pending_Tick) >= 10U)
  {
    Rx_Position_Pending = false;
    Rx_Error_Count++;
    Last_Rx_Error_Code = 0xE1;
  }

  if (Query_Tx_Buffer != 0U)
  {
    if (HAL_CAN_IsTxMessagePending(CAN_Handler, Query_Tx_Buffer) == 0U)
    {
      Query_Tx_Buffer = 0U;
      Query_Tx_Finished_Tick = now;
      return;
    }

    if ((now - Query_Tx_Submit_Tick) >= 10U)
    {
      (void)HAL_CAN_AbortTxRequest(CAN_Handler, Query_Tx_Buffer);
      Query_Tx_Buffer = 0U;
      Query_Tx_Finished_Tick = now;
      Query_Index = static_cast<uint8_t>((Query_Index + 1U) % 4U);
      Query_Timeout_Count++;
    }

    return;
  }

  if (!Query_Timer_Initialized)
  {
    Query_Tx_Finished_Tick = now;
    Query_Timer_Initialized = true;
    return;
  }

  if ((now - Query_Tx_Finished_Tick) < 2U)
  {
    return;
  }

  if (Tx_Transaction_Busy)
  {
    return;
  }

  static const uint8_t query_commands[4] = {0x23, 0x2A, 0x29, 0x30};
  // 协议有效长度5字节, HAL_CAN_AddTxMessage会读取完整8字节。
  uint8_t tx_data[8] = {0};
  tx_data[0] = 0xC5;
  tx_data[1] = Slave_Address;
  tx_data[2] = query_commands[Query_Index];
  tx_data[3] = Basic_Math_Sum_8(tx_data, 3);
  tx_data[4] = 0x5C;

  const uint32_t primask = __get_PRIMASK();
  __disable_irq();

  CAN_TxHeaderTypeDef tx_header = {};
  tx_header.ExtId = CAN_Tx_ID;
  tx_header.IDE = CAN_ID_EXT;
  tx_header.RTR = CAN_RTR_DATA;
  tx_header.DLC = 5U;

  if (HAL_CAN_AddTxMessage(CAN_Handler, &tx_header, tx_data, &Query_Tx_Buffer) == HAL_OK)
  {
    Query_Tx_Submit_Tick = now;

    if (Query_Tx_Buffer != 0U)
    {
      Query_Index = static_cast<uint8_t>((Query_Index + 1U) % 4U);
    }
    else
    {
      Query_Tx_Finished_Tick = now;
    }
  }
  else
  {
    Query_Tx_Finished_Tick = now;
  }

  if (primask == 0U)
  {
    __enable_irq();
  }
}

/**
 * @brief 解析电流、位置、速度和到位标志反馈，更新本地缓存
 * @note 由 CAN 接收分发回调调用，从绑定的 CAN 管理对象读取当前帧。
 *       不按 CAN ID 过滤，只按从机地址识别数据来源。
 *       电流/速度为 8 字节，到位标志为 7 字节，位置按 8 + 2 字节拼接。
 *       校验成功且操作结果为 1 才更新；新起始帧替换未完成的位置反馈，
 *       控制指令应答不作处理。位置和速度均除以减速比，换算为输出轴的度和 rad/s；
 *       电流单位为 A。
 */
void Class_Motor_PD42S1::CAN_RxCpltCallback()
{
  if (CAN_Manage_Object == nullptr)
  {
    return;
  }

  const CAN_RxHeaderTypeDef &rx_header = CAN_Manage_Object->Rx_Header;
  const uint8_t *rx_data = CAN_Manage_Object->Rx_Buffer;

  if (rx_header.IDE != CAN_ID_EXT || rx_header.RTR != CAN_RTR_DATA)
  {
    return;
  }

  uint8_t command_length = 0U;
  if (Rx_Position_Pending && rx_header.DLC == 2U)
  {
    // 尾帧只有校验和与帧尾；即使校验和等于 0xC5，也不将它当成新帧头。
    if (rx_data[1] != 0x5C)
    {
      Rx_Position_Pending = false;
      Rx_Error_Count++;
      Last_Rx_Error_Code = 0xE3;
      return;
    }

    std::memcpy(&Rx_Command_Buffer[8], rx_data, 2);
    command_length = 10U;
    Rx_Position_Pending = false;
  }
  else
  {
    Rx_Position_Pending = false;
    if ((rx_header.DLC != 8U && rx_header.DLC != 7U) ||
        rx_data[0] != 0xC5 || rx_data[1] != Slave_Address)
    {
      return;
    }

    if (rx_data[3] != 0x01U)
    {
      Rx_Error_Count++;
      Last_Rx_Error_Code = rx_data[3];
      return;
    }

    switch (rx_data[2])
    {
      case 0x23:
      case 0x29:
        command_length = 8U;
        break;
      case 0x2A:
        command_length = 10U;
        break;
      case 0x30:
        command_length = 7U;
        break;
      default:
        return;
    }

    if (rx_header.DLC != ((command_length == 10U) ? 8U : command_length))
    {
      Rx_Error_Count++;
      Last_Rx_Error_Code = 0xE1;
      return;
    }

    std::memcpy(Rx_Command_Buffer, rx_data, rx_header.DLC);
    if (command_length == 10U)
    {
      Rx_Position_Pending_Tick = HAL_GetTick();
      Rx_Position_Pending = true;
      return;
    }
  }

  if (Rx_Command_Buffer[command_length - 1U] != 0x5C)
  {
    Rx_Error_Count++;
    Last_Rx_Error_Code = 0xE3;
    return;
  }

  if (Basic_Math_Sum_8(Rx_Command_Buffer, command_length - 2U) !=
      Rx_Command_Buffer[command_length - 2U])
  {
    Rx_Error_Count++;
    Last_Rx_Error_Code = 0xE4;
    return;
  }

  switch (Rx_Command_Buffer[2])
  {
    case 0x23:
    {
      int16_t current_ma = 0;
      Basic_Math_Endian_Reverse_16(&Rx_Command_Buffer[4], &current_ma);
      Now_Current = static_cast<float>(current_ma) / 1000.0f;
      break;
    }
    case 0x2A:
    {
      int32_t position = 0;
      Basic_Math_Endian_Reverse_32(&Rx_Command_Buffer[4], &position);
      Now_Angle = static_cast<float>(position) * (360.0f / 51200.0f) / Gearbox_Rate;
      break;
    }
    case 0x29:
    {
      int16_t speed_rpm = 0;
      Basic_Math_Endian_Reverse_16(&Rx_Command_Buffer[4], &speed_rpm);
      Now_Omega = static_cast<float>(speed_rpm) * BASIC_MATH_RPM_TO_RADPS / Gearbox_Rate;
      break;
    }
    case 0x30:
    {
      Position_Reached = (Rx_Command_Buffer[4] == 1U);
      break;
    }
    default:
    {
      return;
    }
  }

  Last_Feedback_Tick = HAL_GetTick();
  Feedback_Valid = true;
}
