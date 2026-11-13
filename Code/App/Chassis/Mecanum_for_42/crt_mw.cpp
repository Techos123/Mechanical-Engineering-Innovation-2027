#include "crt_mw.h"
#include "cmsis_os2.h"
/**
 * @brief 轮组编号
 * 3[0] 2[3]
 * 4[1] 1[2]
 * 前x左y上z
 */

/**
 * @brief 底盘初始化
 *
 * @param __Chassis_Control_Type 麦克纳姆轮底盘控制方法
 * @param __Speed 底盘速度限制最大值
 */
void Class_Chassis_MW::Init(Class_OPS *__OPS)
{
  // 绑定OPS并捕获初始航向
  OPS = __OPS;
  Target_Angle = __OPS->Get_Angle_Yaw();

  // PID初始化

  PID_Global_X.Init(0.0f, 0.0f, 0.0f, 0.0f, 2.0f, 8.0f, 0.002f);

  PID_Global_Y.Init(0.0f, 0.0f, 0.0f, 0.0f, 2.0f, 8.0f, 0.002f);

  // 底盘yaw角度PID, 输出角速度
  PID_YawAngle.Init(0.0f, 0.0f, 0.0f, 0.0f, 0.5f, 2.0f, 0.002f, 0.01f);

  // 电机初始化
  Motor_Wheel[0].Init(&hcan1, 0x01);

  // 电机初始化
  Motor_Wheel[1].Init(&hcan1, 0x02);

  // 电机初始化
  Motor_Wheel[2].Init(&hcan1, 0x03);

  // 电机初始化
  Motor_Wheel[3].Init(&hcan1, 0x04);
}

/**
 * @brief TIM定时器中断解算回调函数
 *
 */
void Class_Chassis_MW::TIM_2ms_Resolution_PeriodElapsedCallback()
{
  Resolve_PID();
  Dynamics_Inverse_Resolution();
}

/**
 * @brief TIM定时器中断控制回调函数
 *
 */
void Class_Chassis_MW::TIM_2ms_Control_PeriodElapsedCallback()
{
  Output_To_Motor();
}

float Class_Chassis_MW::Get_Shortest_Yaw_Error(float target_yaw, float current_yaw)
{
  float error = current_yaw - target_yaw;

  while (error > 180.0f)
  {
    error -= 360.0f;
  }
  while (error < -180.0f)
  {
    error += 360.0f;
  }

  return error;
}

/**
 * @brief 计算pid输出
 *
 */
void Class_Chassis_MW::Resolve_PID()
{
  switch (Chassis_Control_Type)
  {
    case (Chassis_Control_Type_DISABLE):
    {
      PID_YawAngle.Set_Integral_Error(0.0f);
      PID_Global_X.Set_Integral_Error(0.0f);
      PID_Global_Y.Set_Integral_Error(0.0f);
      break;
    }
    case (Chassis_Control_Type_NORMAL):
    {

      float yaw_error = Get_Shortest_Yaw_Error(Target_Angle, OPS->Get_Angle_Yaw());
      PID_YawAngle.Set_Target(yaw_error);
      PID_YawAngle.Set_Now(0.0f);
      PID_YawAngle.TIM_Calculate_PeriodElapsedCallback();

      PID_Global_X.Set_Target(Target_Global_X);
      PID_Global_X.Set_Now(OPS->Get_Global_X());
      PID_Global_X.TIM_Calculate_PeriodElapsedCallback();

      PID_Global_Y.Set_Target(Target_Global_Y);
      PID_Global_Y.Set_Now(OPS->Get_Global_Y());
      PID_Global_Y.TIM_Calculate_PeriodElapsedCallback();

      break;
    }
  }
}

/**
 * @brief 动力学逆解算
 *
 */
void Class_Chassis_MW::Dynamics_Inverse_Resolution()
{
  float Velocity_x, Velocity_y, Velocity_omega;

  Velocity_x = PID_Global_X.Get_Out();
  Velocity_y = PID_Global_Y.Get_Out();
  Velocity_omega = PID_YawAngle.Get_Out();

  float tmp_omega[4];

  tmp_omega[0] = (-Velocity_x + Velocity_y + Velocity_omega * (Wheel_Point_X + Wheel_Point_Y)) / Wheel_Radius;
  tmp_omega[1] = (-Velocity_x - Velocity_y + Velocity_omega * (Wheel_Point_X + Wheel_Point_Y)) / Wheel_Radius;
  tmp_omega[2] = (+Velocity_x - Velocity_y + Velocity_omega * (Wheel_Point_X + Wheel_Point_Y)) / Wheel_Radius;
  tmp_omega[3] = (+Velocity_x + Velocity_y + Velocity_omega * (Wheel_Point_X + Wheel_Point_Y)) / Wheel_Radius;
  for (int i = 0; i < 4; i++)
  {
    Target_Wheel_Omega[i] = tmp_omega[i];
  }
}

/**
 * @brief 输出到电机
 *
 */
void Class_Chassis_MW::Output_To_Motor()
{

  switch (Chassis_Control_Type)
  {
    case (Chassis_Control_Type_DISABLE):
    {
      // 底盘失能
      for (int i = 0; i < 4; i++)
      {
        Motor_Wheel[i].Set_Target_Omega(0.0f);
        osDelay(2);
      }
      break;
    }
    case (Chassis_Control_Type_NORMAL):
    {
      for (int i = 0; i < 4; i++)
      {
        Motor_Wheel[i].Set_Target_Omega(Target_Wheel_Omega[i]);
        osDelay(2);
      }
      break;
    }
  }
}
