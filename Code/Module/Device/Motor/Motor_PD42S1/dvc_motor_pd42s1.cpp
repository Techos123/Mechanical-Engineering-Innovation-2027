/**
 * @file dvc_motor_pd42s1.cpp
 * @brief PD42S1 闭环步进电机驱动实现。
 */

#include "dvc_motor_pd42s1.h"

#include "alg_basic.h"

#include <cmath>
#include <cstdint>

namespace
{
// 驱动器支持的最高转速，以及位置到位状态查询命令码。
constexpr float MOTOR_MAX_SPEED_RPM = 6000.0f;
constexpr uint8_t QUERY_POSITION_REACHED = 0x30U;
} // namespace

void Class_Motor_PD42S1::Init_Speed_Mode(
    CAN_HandleTypeDef *hcan, uint8_t slave_address, float gearbox_rate,
    uint8_t acceleration_rpm_per_second)
{
  CAN_Handler = hcan;
  Slave_Address = slave_address;
  Gearbox_Rate = gearbox_rate;
  Acceleration_RPM_Per_Second = acceleration_rpm_per_second;
  Position_Reached = false;
}

void Class_Motor_PD42S1::Init_Absolute_Position_Mode(
    CAN_HandleTypeDef *hcan, uint8_t slave_address,
    uint8_t acceleration_rpm_per_second, uint16_t speed_rpm,
    int max_encoder, int min_encoder)
{
  CAN_Handler = hcan;
  Slave_Address = slave_address;
  Acceleration_RPM_Per_Second = acceleration_rpm_per_second;
  Absolute_Position_Speed_RPM = speed_rpm;
  Max_Encoder = max_encoder;
  Min_Encoder = min_encoder;
  Position_Reached = false;
}

void Class_Motor_PD42S1::Set_Target_Omega(float target_omega_rad_s)
{
  float speed_rpm = std::fabs(target_omega_rad_s) * Gearbox_Rate /
                    BASIC_MATH_RPM_TO_RADPS;
  // 协议速度精度为 0.1 RPM；非零目标至少发送 0.1 RPM。
  speed_rpm = std::round(speed_rpm * 10.0f) / 10.0f;
  if (speed_rpm > MOTOR_MAX_SPEED_RPM)
  {
    speed_rpm = MOTOR_MAX_SPEED_RPM;
  }
  if (target_omega_rad_s != 0.0f && speed_rpm < 0.1f)
  {
    speed_rpm = 0.1f;
  }

  uint8_t tx_data[11] = {0};
  tx_data[0] = 0xC5U;
  tx_data[1] = Slave_Address;
  tx_data[2] = 0xF1U;
  tx_data[3] = (target_omega_rad_s < 0.0f) ? 1U : 0U;
  tx_data[4] = Acceleration_RPM_Per_Second;
  Basic_Math_Endian_Reverse_32(&speed_rpm, &tx_data[5]);
  tx_data[9] = Basic_Math_Sum_8(tx_data, 9U);
  tx_data[10] = 0x5CU;

  // 该协议帧长为 11 字节，拆成两次 CAN 发送提交。发送为尽力而为：
  // 邮箱不足或发送失败时丢弃本帧，下一次调用会下发新的目标速度。
  if (HAL_CAN_GetTxMailboxesFreeLevel(CAN_Handler) < 2U)
  {
    return;
  }
  (void)CAN_Transmit_Data(CAN_Handler, CAN_Tx_ID, tx_data, 8U);
  (void)CAN_Transmit_Data(CAN_Handler, CAN_Tx_ID, &tx_data[8], 3U);
}

void Class_Motor_PD42S1::Set_Target_Position(int target_encoder)
{
  if (target_encoder < Min_Encoder)
  {
    target_encoder = Min_Encoder;
  }
  else if (target_encoder > Max_Encoder)
  {
    target_encoder = Max_Encoder;
  }

  // 协议将方向和位置绝对值分开编码，先扩展位宽再取绝对值以避免溢出。
  const int64_t signed_position = static_cast<int64_t>(target_encoder);
  const uint32_t position = static_cast<uint32_t>(
      (signed_position < 0) ? -signed_position : signed_position);
  uint16_t speed_rpm = Absolute_Position_Speed_RPM;
  if (speed_rpm > static_cast<uint16_t>(MOTOR_MAX_SPEED_RPM))
  {
    speed_rpm = static_cast<uint16_t>(MOTOR_MAX_SPEED_RPM);
  }

  uint8_t tx_data[13] = {0};
  tx_data[0] = 0xC5U;
  tx_data[1] = Slave_Address;
  tx_data[2] = 0xF2U;
  tx_data[3] = (signed_position < 0) ? 1U : 0U;
  tx_data[4] = Acceleration_RPM_Per_Second;
  tx_data[5] = static_cast<uint8_t>(speed_rpm >> 8);
  tx_data[6] = static_cast<uint8_t>(speed_rpm);
  tx_data[7] = static_cast<uint8_t>(position >> 24);
  tx_data[8] = static_cast<uint8_t>(position >> 16);
  tx_data[9] = static_cast<uint8_t>(position >> 8);
  tx_data[10] = static_cast<uint8_t>(position);
  tx_data[11] = Basic_Math_Sum_8(tx_data, 11U);
  tx_data[12] = 0x5CU;

  // 新位置指令发出后，先清除旧的到位状态。
  Position_Reached = false;
  // 位置帧长为 13 字节，拆成两次 CAN 发送提交。
  (void)CAN_Transmit_Data(CAN_Handler, CAN_Tx_ID, tx_data, 8U);
  (void)CAN_Transmit_Data(CAN_Handler, CAN_Tx_ID, &tx_data[8], 5U);
}

void Class_Motor_PD42S1::Send_Simple_Command(
    uint8_t command, bool has_state, uint8_t state)
{
  uint8_t tx_data[6] = {0};
  const uint8_t checksum_index = has_state ? 4U : 3U;
  tx_data[0] = 0xC5U;
  tx_data[1] = Slave_Address;
  tx_data[2] = command;
  if (has_state)
  {
    tx_data[3] = state;
  }
  tx_data[checksum_index] = Basic_Math_Sum_8(tx_data, checksum_index);
  tx_data[checksum_index + 1U] = 0x5CU;

  (void)CAN_Transmit_Data(CAN_Handler, CAN_Tx_ID, tx_data,
                          checksum_index + 2U);
}

void Class_Motor_PD42S1::Set_Status_ENABLE()
{
  Send_Simple_Command(0xFAU, true, 0x00U);
}

void Class_Motor_PD42S1::Set_Status_DISABLE()
{
  Send_Simple_Command(0xFAU, true, 0x01U);
}

void Class_Motor_PD42S1::Clear_State()
{
  Send_Simple_Command(0xFBU, false, 0U);
}

void Class_Motor_PD42S1::Brake()
{
  Send_Simple_Command(0xFCU, false, 0U);
}

void Class_Motor_PD42S1::Process_Position_Query()
{
  uint8_t tx_data[5] = {0};
  tx_data[0] = 0xC5U;
  tx_data[1] = Slave_Address;
  tx_data[2] = QUERY_POSITION_REACHED;
  tx_data[3] = Basic_Math_Sum_8(tx_data, 3U);
  tx_data[4] = 0x5CU;

  // 只负责发出查询帧，调用时机与频率由应用层保证。
  (void)CAN_Transmit_Data(CAN_Handler, CAN_Tx_ID, tx_data, 5U);
}

void Class_Motor_PD42S1::CAN_RxCpltCallback(
    const CAN_RxHeaderTypeDef &rx_header, const uint8_t *rx_data)
{
  if (rx_header.IDE != CAN_ID_EXT || rx_header.RTR != CAN_RTR_DATA ||
      rx_header.DLC != 7U)
  {
    return;
  }

  if (rx_data[0] != 0xC5U || rx_data[1] != Slave_Address ||
      rx_data[2] != QUERY_POSITION_REACHED || rx_data[3] != 0x01U ||
      rx_data[6] != 0x5CU)
  {
    return;
  }

  if (Basic_Math_Sum_8(rx_data, 5U) != rx_data[5])
  {
    return;
  }

  // 仅在帧头、地址、命令和校验均正确时更新到位反馈。
  Position_Reached = (rx_data[4] == 0x01U);
}
