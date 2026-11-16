/**
 * @file crt_decare.cpp
 * @brief 三关节机械臂与夹爪控制
 */

#include "crt_decare.h"

#include "cmsis_os2.h"
#include "tim.h"

#include <limits>

namespace
{
// 夹爪标定：逻辑状态对应的舵机目标角度，单位度。
constexpr float Gripper_Angle_Of(Enum_Gripper_State State)
{
  switch (State)
  {
    case Open:
      return 135.0f;
    case Closed:
      return 110.0f;
  }
  return 135.0f;
}
} // namespace

void Class_Arm_Decare::Init(float Gripper_Max_Angle)
{
  constexpr uint8_t acceleration_rpm_per_second = 25U;
  constexpr uint16_t speed_rpm = 300U;
  // Keep the existing unrestricted joint encoder command range until joint limits are defined.
  const int max_encoder = std::numeric_limits<int>::max();
  const int min_encoder = std::numeric_limits<int>::lowest();

  Motor_Joint[0].Init_Absolute_Position_Mode(
      &hcan2, 0x05U, acceleration_rpm_per_second, speed_rpm,
      max_encoder, min_encoder);
  Motor_Joint[1].Init_Absolute_Position_Mode(
      &hcan2, 0x06U, acceleration_rpm_per_second, speed_rpm,
      max_encoder, min_encoder);
  Motor_Joint[2].Init_Absolute_Position_Mode(
      &hcan2, 0x07U, acceleration_rpm_per_second, speed_rpm,
      max_encoder, min_encoder);
  Query_Motor_Index = 0U;

  Motor_Gripper.Init(
      &htim1,
      TIM_CHANNEL_1,
      Gripper_Angle_Of(Arm_Init_Pose.Gripper_State),
      Gripper_Max_Angle,
      1000000U);

  Set_Pose(Arm_Init_Pose);
}

void Class_Arm_Decare::Set_Gripper_State(Enum_Gripper_State State)
{
  Motor_Gripper.Set_Target_Angle(Gripper_Angle_Of(State));
}

void Class_Arm_Decare::Set_Joint_Position(
    uint8_t Joint_Index, int Target_Encoder)
{
  Motor_Joint[Joint_Index].Set_Target_Position(Target_Encoder);

  // 本工程 RTOS 节拍为 1 ms。延时 3 tick，扣除当前 tick 的相位差，
  // 仍保证与下一条电机命令间隔至少 2 ms。
  osDelay(3U);
}

void Class_Arm_Decare::Set_Joint_Positions(
    int Joint1, int Joint2, int Joint3)
{
  Set_Joint_Position(0U, Joint1);
  Set_Joint_Position(1U, Joint2);
  Set_Joint_Position(2U, Joint3);
}

void Class_Arm_Decare::Set_Pose(
    int Joint1, int Joint2, int Joint3, Enum_Gripper_State Gripper_State)
{
  Set_Joint_Positions(Joint1, Joint2, Joint3);
  Set_Gripper_State(Gripper_State);
}

void Class_Arm_Decare::Set_Pose(const Struct_Arm_Pose &Pose)
{
  Set_Pose(
      Pose.Joint_Encoder[0], Pose.Joint_Encoder[1], Pose.Joint_Encoder[2],
      Pose.Gripper_State);
}

void Class_Arm_Decare::Process_Position_Query()
{
  Motor_Joint[Query_Motor_Index].Process_Position_Query();
  Query_Motor_Index = static_cast<uint8_t>((Query_Motor_Index + 1U) % 3U);
}

void Class_Arm_Decare::CAN_RxCpltCallback(
    const CAN_RxHeaderTypeDef &Rx_Header, const uint8_t *Rx_Buffer)
{
  for (auto &motor : Motor_Joint)
  {
    motor.CAN_RxCpltCallback(Rx_Header, Rx_Buffer);
  }
}
