#ifndef CRT_MW_H
#define CRT_MW_H

#include "alg_pid.h"
#include "dvc_motor_pd42s1.h"
#include "dvc_ops.h"

/**
 * @brief 底盘控制类型
 */
enum Enum_Chassis_Control_Type
{
  Chassis_Control_Type_DISABLE = 0,
  Chassis_Control_Type_NORMAL,
};

/**
 * @brief 麦克纳姆轮底盘
 * @note 初始化完成后再调用控制接口及周期回调。
 *       目标值和 PID 参数由调用方保证合法。
 */
class Class_Chassis_MW
{
public:
  // 全局位置 PID：输入 mm，输出 m/s。
  Class_PID PID_Global_X;
  Class_PID PID_Global_Y;

  // 航向 PID：输入 deg，输出 rad/s。
  Class_PID PID_YawAngle;

  // 由 Init 绑定，运行期间保持有效。
  Class_OPS *OPS = nullptr;

  Class_Motor_PD42S1 Motor_Wheel[4];

  inline Enum_Chassis_Control_Type Get_Chassis_Control_Type();

  inline void Set_Chassis_Control_Type(
      Enum_Chassis_Control_Type __Chassis_Control_Type);

  // 目标航向采用 OPS 约定，deg，顺时针为正。
  inline void Set_Target_Angle(float __Target_Angle);

  // OPS 世界坐标系中的目标位置，单位 mm。
  inline void Set_Target_Global_X(float __Target_Global_X);
  inline void Set_Target_Global_Y(float __Target_Global_Y);
  inline void Set_Target_Global_Position(
      float __Target_Global_X, float __Target_Global_Y);

  // 同时设置 X、Y 位置 PID 的参数。
  inline void Set_XY_K_P(float __K_P);
  inline void Set_XY_K_I(float __K_I);
  inline void Set_XY_K_D(float __K_D);
  inline void Set_XY_K_F(float __K_F);

  inline void Set_XY_I_Out_Max(float __I_Out_Max);
  inline void Set_XY_Out_Max(float __Out_Max);

  inline void Set_XY_I_Variable_Speed_A(float __I_Variable_Speed_A);
  inline void Set_XY_I_Variable_Speed_B(float __I_Variable_Speed_B);
  inline void Set_XY_I_Separate_Threshold(float __I_Separate_Threshold);

  void Init(Class_OPS *__OPS);

  void TIM_2ms_Resolution_PeriodElapsedCallback();

  // 内部包含 osDelay，必须由 RTOS 任务调用。
  void Control_PeriodElapsedCallback();

  void Start_Motor();

protected:
  // 几何尺寸，单位 m。
  const float Wheel_Radius = 0.0375f;
  const float Wheel_Point_X = 0.150f;
  const float Wheel_Point_Y = 0.150f;

  // OPS 约定下的目标航向，deg，顺时针为正。
  float Target_Angle = 0.0f;

  // OPS 世界坐标系中的目标位置，单位 mm。
  float Target_Global_X = 0.0f;
  float Target_Global_Y = 0.0f;

  // 与 OPS 共用上电零点，deg，顺时针为正。
  float Angle_Yaw = 0.0f;

  // 四轮目标角速度，单位 rad/s。
  float Target_Wheel_Omega[4] = {};

  // 手动失能锁定标志，解除后允许 OPS 自动更新模式。
  bool Manual_Disable = false;

  Enum_Chassis_Control_Type Chassis_Control_Type =
      Chassis_Control_Type_NORMAL;

  void Resolve_PID();

  void Dynamics_Inverse_Resolution();

  void Output_To_Motor();

  float Get_Shortest_Yaw_Error(
      float target_yaw, float current_yaw);
};

/**
 * @brief 获取实际底盘控制类型
 */
inline Enum_Chassis_Control_Type
Class_Chassis_MW::Get_Chassis_Control_Type()
{
  return Chassis_Control_Type;
}

/**
 * @brief 设置手动控制状态
 * @note DISABLE：锁定失能，不允许 OPS 自动使能。
 *       NORMAL：解除锁定，下次解算根据 OPS 状态更新实际模式。
 */
inline void Class_Chassis_MW::Set_Chassis_Control_Type(
    Enum_Chassis_Control_Type __Chassis_Control_Type)
{
  Manual_Disable =
      (__Chassis_Control_Type == Chassis_Control_Type_DISABLE);

  if (Manual_Disable)
  {
    Chassis_Control_Type = Chassis_Control_Type_DISABLE;
  }
}

/**
 * @brief 设置 OPS 约定下的目标航向
 */
inline void Class_Chassis_MW::Set_Target_Angle(float __Target_Angle)
{
  Target_Angle = __Target_Angle;
}

/**
 * @brief 设置 OPS 世界坐标系中的目标 X 坐标，单位 mm
 */
inline void Class_Chassis_MW::Set_Target_Global_X(float __Target_Global_X)
{
  Target_Global_X = __Target_Global_X;
}

/**
 * @brief 设置 OPS 世界坐标系中的目标 Y 坐标，单位 mm
 */
inline void Class_Chassis_MW::Set_Target_Global_Y(float __Target_Global_Y)
{
  Target_Global_Y = __Target_Global_Y;
}

/**
 * @brief 同时设置 OPS 世界坐标系中的目标 X、Y 坐标，单位 mm
 */
inline void Class_Chassis_MW::Set_Target_Global_Position(
    float __Target_Global_X, float __Target_Global_Y)
{
  Target_Global_X = __Target_Global_X;
  Target_Global_Y = __Target_Global_Y;
}

/**
 * @brief 同时设置 X、Y 位置 PID 的比例增益
 */
inline void Class_Chassis_MW::Set_XY_K_P(float __K_P)
{
  PID_Global_X.Set_K_P(__K_P);
  PID_Global_Y.Set_K_P(__K_P);
}

/**
 * @brief 同时设置 X、Y 位置 PID 的积分增益
 */
inline void Class_Chassis_MW::Set_XY_K_I(float __K_I)
{
  PID_Global_X.Set_K_I(__K_I);
  PID_Global_Y.Set_K_I(__K_I);
}

/**
 * @brief 同时设置 X、Y 位置 PID 的微分增益
 */
inline void Class_Chassis_MW::Set_XY_K_D(float __K_D)
{
  PID_Global_X.Set_K_D(__K_D);
  PID_Global_Y.Set_K_D(__K_D);
}

/**
 * @brief 同时设置 X、Y 位置 PID 的前馈增益
 */
inline void Class_Chassis_MW::Set_XY_K_F(float __K_F)
{
  PID_Global_X.Set_K_F(__K_F);
  PID_Global_Y.Set_K_F(__K_F);
}

/**
 * @brief 同时设置 X、Y 位置 PID 的积分输出限幅
 */
inline void Class_Chassis_MW::Set_XY_I_Out_Max(float __I_Out_Max)
{
  PID_Global_X.Set_I_Out_Max(__I_Out_Max);
  PID_Global_Y.Set_I_Out_Max(__I_Out_Max);
}

/**
 * @brief 同时设置 X、Y 位置 PID 的总输出限幅
 */
inline void Class_Chassis_MW::Set_XY_Out_Max(float __Out_Max)
{
  PID_Global_X.Set_Out_Max(__Out_Max);
  PID_Global_Y.Set_Out_Max(__Out_Max);
}

/**
 * @brief 同时设置 X、Y 位置 PID 的变速积分参数 A
 */
inline void Class_Chassis_MW::Set_XY_I_Variable_Speed_A(
    float __I_Variable_Speed_A)
{
  PID_Global_X.Set_I_Variable_Speed_A(__I_Variable_Speed_A);
  PID_Global_Y.Set_I_Variable_Speed_A(__I_Variable_Speed_A);
}

/**
 * @brief 同时设置 X、Y 位置 PID 的变速积分参数 B
 */
inline void Class_Chassis_MW::Set_XY_I_Variable_Speed_B(
    float __I_Variable_Speed_B)
{
  PID_Global_X.Set_I_Variable_Speed_B(__I_Variable_Speed_B);
  PID_Global_Y.Set_I_Variable_Speed_B(__I_Variable_Speed_B);
}

/**
 * @brief 同时设置 X、Y 位置 PID 的积分分离阈值
 */
inline void Class_Chassis_MW::Set_XY_I_Separate_Threshold(
    float __I_Separate_Threshold)
{
  PID_Global_X.Set_I_Separate_Threshold(__I_Separate_Threshold);
  PID_Global_Y.Set_I_Separate_Threshold(__I_Separate_Threshold);
}

#endif
