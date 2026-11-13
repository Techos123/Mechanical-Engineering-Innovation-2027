#ifndef CRT_MW_H
#define CRT_MW_H

#include "alg_pid.h"
#include "dvc_motor_pd42s1.h"
#include "dvc_ops.h"
/**
 * @brief 底盘控制类型
 *
 */
enum Enum_Chassis_Control_Type
{
  Chassis_Control_Type_DISABLE = 0,
  Chassis_Control_Type_NORMAL,
};

class Class_Chassis_MW
{
public:
  // 底盘全局x坐标值PID
  Class_PID PID_Global_X;

  // 底盘全局y坐标值PID
  Class_PID PID_Global_Y;

  // 底盘yaw角度PID（外层角度环）
  Class_PID PID_YawAngle;

  // 底盘轮式里程计
  Class_OPS *OPS;

  // 底盘电机
  Class_Motor_PD42S1 Motor_Wheel[4];

  inline Enum_Chassis_Control_Type Get_Chassis_Control_Type();

  inline void Set_Target_Angle(float __Target_Angle);

  inline void Set_Chassis_Control_Type(Enum_Chassis_Control_Type __Chassis_Control_Type);

  void Init(Class_OPS *__OPS);

  void TIM_2ms_Resolution_PeriodElapsedCallback();
  void TIM_2ms_Control_PeriodElapsedCallback();

protected:
  // 初始化相关常量

  // 轮组半径
  const float Wheel_Radius = 0.077f;
  // 轮组投影点坐标x
  const float Wheel_Point_X = 0.36693f;
  // 轮组投影点坐标y
  const float Wheel_Point_Y = 0.41638f;

  // 目标航向角（平动时用于锁定航向）
  float Target_Angle = 0.0f;
  // 目标全局坐标X
  float Target_Global_X = 0.0f;
  // 目标全局坐标Y
  float Target_Global_Y = 0.0f;

  float Angle_Yaw = 0.0f;

  // 轮向电机角速度目标值
  float Target_Wheel_Omega[4];

  // 底盘控制方法
  Enum_Chassis_Control_Type Chassis_Control_Type = Chassis_Control_Type_DISABLE;


  void Output_To_Motor();

  void Resolve_PID();

  float Get_Shortest_Yaw_Error(float __Target_Angle, float __Now_Angle);
};

/**
 * @brief 获取底盘控制方法
 *
 * @return Enum_Chassis_Control_Type 底盘控制方法
 */
inline Enum_Chassis_Control_Type Class_Chassis_MW::Get_Chassis_Control_Type()
{
  return (Chassis_Control_Type);
}

/**
 * @brief 设定底盘控制方法
 *
 * @param __Chassis_Control_Type 底盘控制方法
 */
inline void Class_Chassis_MW::Set_Chassis_Control_Type(Enum_Chassis_Control_Type __Chassis_Control_Type)
{
  Chassis_Control_Type = __Chassis_Control_Type;
}

#endif
