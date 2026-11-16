/**
 * @file dvc_motor_pd42s1.h
 * @brief PD42S1 闭环步进电机驱动声明。
 */

#ifndef DVC_MOTOR_PD42S1_H
#define DVC_MOTOR_PD42S1_H

#include "drv_can.h"

class Class_Motor_PD42S1
{
public:
  // 速度模式初始化；加速度为协议中的整数 RPM/s 档位（0～200）。
  void Init_Speed_Mode(CAN_HandleTypeDef *hcan, uint8_t slave_address,
                       float gearbox_rate,
                       uint8_t acceleration_rpm_per_second = 0U);

  // 绝对位置模式初始化；速度单位为电机 RPM，位置限制和目标为有符号编码器计数。
  void Init_Absolute_Position_Mode(
      CAN_HandleTypeDef *hcan, uint8_t slave_address,
      uint8_t acceleration_rpm_per_second, uint16_t speed_rpm,
      int max_encoder, int min_encoder);

  // 设置输出轴目标角速度，单位 rad/s；发送给电机的转速精度为 0.1 RPM。
  // 发送为尽力而为：邮箱不足或发送失败时丢弃本帧，下一次调用会下发新值。
  void Set_Target_Omega(float target_omega_rad_s);

  // 设置绝对位置目标；电机每转为 51200 个编码器计数，超出配置范围时会被截断。
  void Set_Target_Position(int target_encoder);

  void Set_Status_ENABLE();

  void Set_Status_DISABLE();

  void Clear_State();

  void Brake();

  // 发送一次到位状态查询帧；调用时机与频率由应用层保证。
  void Process_Position_Query();

  void CAN_RxCpltCallback(const CAN_RxHeaderTypeDef &rx_header,
                          const uint8_t *rx_data);

  // 获取最近一次查询得到的到位状态。
  inline bool Get_Position_Reached() const;

protected:
  // 发送不含数据或仅含一个状态字节的通用控制命令。
  void Send_Simple_Command(uint8_t command, bool has_state, uint8_t state);

  // CAN 句柄、从机地址及本驱动固定使用的扩展发送 ID。
  CAN_HandleTypeDef *CAN_Handler = nullptr;
  uint8_t Slave_Address = 0U;
  uint32_t CAN_Tx_ID = 0x1001U;

  // 减速比、加速度档位、位置模式速度和位置边界参数。
  float Gearbox_Rate = 1.0f;
  uint8_t Acceleration_RPM_Per_Second = 0U;
  uint16_t Absolute_Position_Speed_RPM = 0U;
  int Max_Encoder = 0;
  int Min_Encoder = 0;

  // 查询反馈更新的到位标志；发送新位置指令时会清零。
  volatile bool Position_Reached = false;
};

inline bool Class_Motor_PD42S1::Get_Position_Reached() const
{
  return Position_Reached;
}

#endif
