/**
 * @file crt_decare.cpp
 * @brief 三关节机械臂与夹爪控制
 */

#include "crt_decare.h"

#include "cmsis_os2.h"
#include "tim.h"

void Class_Arm_Decare::Init(float Gripper_Max_Angle)
{
  Motor_Joint[0].Init(&hcan2, 0x05U);
  Motor_Joint[1].Init(&hcan2, 0x06U);
  Motor_Joint[2].Init(&hcan2, 0x07U);

  Motor_Gripper.Init(
      &htim1,
      TIM_CHANNEL_1,
      Gripper_Angle[Arm_Init_Pose.Gripper_State],
      Gripper_Max_Angle,
      1000000U);

  Set_Pose(Arm_Init_Pose);
}

void Class_Arm_Decare::Set_Gripper_State(Enum_Gripper_State State)
{
  Motor_Gripper.Set_Target_Angle(Gripper_Angle[State]);
}

void Class_Arm_Decare::Set_Joint_Angle(uint8_t Joint_Index, float Angle)
{
  Motor_Joint[Joint_Index].Set_Target_Absolute_Angle(Angle);

  // 本工程 RTOS 节拍为 1 ms。延时 3 tick，扣除当前 tick 的相位差，
  // 仍保证与下一条电机命令间隔至少 2 ms。
  osDelay(3U);
}

void Class_Arm_Decare::Set_Joint_Angles(
    float Joint1, float Joint2, float Joint3)
{
  Set_Joint_Angle(0U, Joint1);
  Set_Joint_Angle(1U, Joint2);
  Set_Joint_Angle(2U, Joint3);
}

void Class_Arm_Decare::Set_Pose(const Struct_Arm_Pose &Pose)
{
  Set_Joint_Angles(
      Pose.Joint_Angle[0], Pose.Joint_Angle[1], Pose.Joint_Angle[2]);
  Set_Gripper_State(Pose.Gripper_State);
}
