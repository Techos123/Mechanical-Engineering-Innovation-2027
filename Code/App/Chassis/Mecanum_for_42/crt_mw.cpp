#include "crt_mw.h"
#include "alg_basic.h"
#include "cmsis_os2.h"

/**
 * @brief 轮组编号
 * 3[0] 2[3]
 * 4[1] 1[2]
 * 车体系：前 X、左 Y、上 Z。
 */

/**
 * @brief 底盘初始化
 * @param __OPS 已初始化且持续有效的 OPS 对象
 */
void Class_Chassis_MW::Init(Class_OPS *__OPS)
{
  OPS = __OPS;

  // 小车与 OPS 共用上电航向零点，顺时针为正。
  Angle_Yaw = OPS->Get_Angle_Yaw();
  Target_Angle = Angle_Yaw;

  // 保留源码中的 X、Y PID 初始化。
  // 位置输入为 mm，速度输出按 m/s 定义。
  PID_Global_X.Init(0.0f, 0.0f, 0.0f, 0.0f, 2.0f, 8.0f, 0.002f);
  PID_Global_Y.Init(0.0f, 0.0f, 0.0f, 0.0f, 2.0f, 8.0f, 0.002f);

  // 航向输入为 deg，角速度输出按 rad/s 定义。
  PID_YawAngle.Init(
      0.0f, 0.0f, 0.0f, 0.0f, 0.5f, 2.0f, 0.002f, 0.01f);

  Motor_Wheel[0].Init_Speed_Mode(&hcan1, 0x01U, 1.0f);
  Motor_Wheel[1].Init_Speed_Mode(&hcan1, 0x02U, 1.0f);
  Motor_Wheel[2].Init_Speed_Mode(&hcan1, 0x03U, 1.0f);
  Motor_Wheel[3].Init_Speed_Mode(&hcan1, 0x04U, 1.0f);
}

/**
 * @brief 底盘解算回调，按 2 ms 周期调度
 */
void Class_Chassis_MW::TIM_2ms_Resolution_PeriodElapsedCallback()
{
  Resolve_PID();
  Dynamics_Inverse_Resolution();

  // 手动失能时保持模式，不随 OPS 在线状态更新。
  if (!Manual_Disable)
  {
    Chassis_Control_Type =
        OPS->Get_Status() == OPS_Status_ENABLE
            ? Chassis_Control_Type_NORMAL
            : Chassis_Control_Type_DISABLE;
  }
}

/**
 * @brief 底盘电机输出回调
 * @note 内部包含 osDelay，必须在 RTOS 任务上下文调用。
 */
void Class_Chassis_MW::TIM_2ms_Control_PeriodElapsedCallback()
{
  Output_To_Motor();
}

/**
 * @brief 计算最短航向误差
 * @param target_yaw 目标航向，deg，顺时针为正
 * @param current_yaw 实际航向，deg，顺时针为正
 * @return 对应逆时针正方向角速度的航向误差
 */
float Class_Chassis_MW::Get_Shortest_Yaw_Error(
    float target_yaw, float current_yaw)
{
  // OPS 顺时针为正，逆解中的角速度逆时针为正。
  return Basic_Math_Modulus_Normalization(
      current_yaw - target_yaw, 360.0f);
}

/**
 * @brief 使用同一帧 OPS 位姿计算 PID
 */
void Class_Chassis_MW::Resolve_PID()
{
  const auto pose = OPS->Get_Telemetry_Data();

  Angle_Yaw = pose.Yaw;

  const float yaw_error =
      Get_Shortest_Yaw_Error(Target_Angle, Angle_Yaw);

  PID_YawAngle.Set_Target(yaw_error);
  PID_YawAngle.Set_Now(0.0f);
  PID_YawAngle.TIM_Calculate_PeriodElapsedCallback();

  // 位置目标与反馈均使用 OPS 世界坐标，单位 mm。
  PID_Global_X.Set_Target(Target_Global_X);
  PID_Global_X.Set_Now(pose.Global_X);
  PID_Global_X.TIM_Calculate_PeriodElapsedCallback();

  PID_Global_Y.Set_Target(Target_Global_Y);
  PID_Global_Y.Set_Now(pose.Global_Y);
  PID_Global_Y.TIM_Calculate_PeriodElapsedCallback();
}

/**
 * @brief 世界系速度转换为车体系速度，再计算四轮角速度
 */
void Class_Chassis_MW::Dynamics_Inverse_Resolution()
{
  // OPS 世界坐标系中的目标线速度，单位 m/s。
  const float vx_world = PID_Global_X.Get_Out();
  const float vy_world = PID_Global_Y.Get_Out();

  // 按安装关系映射到上电时的车体坐标系。
  // OPS +X 对应车体 +Y，OPS +Y 对应车体 -X。
  const float vx_zero = -vy_world;
  const float vy_zero = vx_world;

  // 实际航向直接使用 OPS yaw，上电为 0 deg，顺时针为正。
  const float yaw_rad = Angle_Yaw * BASIC_MATH_DEG_TO_RAD;
  const float c = arm_cos_f32(yaw_rad);
  const float s = arm_sin_f32(yaw_rad);

  // 上电车体系 -> 当前车体系，X 向前、Y 向左。
  const float vx_body = c * vx_zero - s * vy_zero;
  const float vy_body = s * vx_zero + c * vy_zero;

  // 绕 Z 轴的角速度，单位 rad/s，逆时针为正。
  const float omega = PID_YawAngle.Get_Out();
  const float rotation = omega * (Wheel_Point_X + Wheel_Point_Y);

  // 沿用原有轮序和轮速符号，结果单位 rad/s。
  Target_Wheel_Omega[0] =
      (-vx_body + vy_body + rotation) / Wheel_Radius;

  Target_Wheel_Omega[1] =
      (-vx_body - vy_body + rotation) / Wheel_Radius;

  Target_Wheel_Omega[2] =
      (vx_body - vy_body + rotation) / Wheel_Radius;

  Target_Wheel_Omega[3] =
      (vx_body + vy_body + rotation) / Wheel_Radius;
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
