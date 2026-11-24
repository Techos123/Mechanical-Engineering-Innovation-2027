#ifndef CRT_MW_H
#define CRT_MW_H

#include "alg_pid.h"
#include "dvc_motor_pd42s1.h"
#include "dvc_ops.h"

/**
 * @brief 坐标与符号约定（本模块唯一权威定义）
 *
 * 一、轮组编号：a[b] 中 a 为 CAN 从机地址，b 为数组下标
 *       1[0] 4[3]
 *       2[1] 3[2]
 *     俯视图，上排为车头，即
 *       [0] 左前 FL（地址 1）  [3] 右前 FR（地址 4）
 *       [1] 左后 RL（地址 2）  [2] 右后 RR（地址 3）
 *
 * 二、车体系：+X 向前、+Y 向左、+Z 向上（右手系），绕 +Z 逆时针为正。
 *
 * 三、电机：从各自轮外侧（电机轴伸端）看，逆时针旋转为正。
 *     左轮正转 = 车轮前滚；右轮正转 = 车轮后滚，故右轮指令取反
 *     （见本模块 .cpp 的 Motor_Direction）。
 *
 * 四、OPS 世界系（上电零位实测）：
 *     车体前进 → Global_X 减小；车体左移 → Global_Y 增大。
 *     即 +X 指向车体后方、+Y 指向车体左方，固定映射为
 *     vx_zero = −vx_world，vy_zero = +vy_world。
 *
 * 五、OPS 航向：俯视顺时针为正；若实测相反，把本模块 .cpp 中的
 *     OPS_Yaw_Direction 改为 −1.0f（航向环与坐标变换同时取反）。
 *
 * 因此位置目标使用 OPS 世界坐标（mm），前进对应更小的 Global_X；
 * 调用方发布的 Target_Global_X/Y 必须与 OPS 读数同一坐标系。
 */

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
 *       坐标与符号约定见文件开头的说明。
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

  // OPS 世界坐标系目标位置，+X 向后、+Y 向左（与 OPS 读数同一坐标系），单位 mm。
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

  // Set yaw-angle PID parameters.
  inline void Set_Yaw_K_P(float __K_P);
  inline void Set_Yaw_K_I(float __K_I);
  inline void Set_Yaw_K_D(float __K_D);
  inline void Set_Yaw_K_F(float __K_F);

  inline void Set_Yaw_I_Out_Max(float __I_Out_Max);
  inline void Set_Yaw_Out_Max(float __Out_Max);



  void Init(Class_OPS *__OPS);

  void TIM_2ms_Resolution_PeriodElapsedCallback();

  // 内部包含 osDelay，必须由 RTOS 任务调用。
  void Control_PeriodElapsedCallback();

  void Start_Motor();

protected:
  // 几何尺寸，单位 m，轮距为半轴距/半轮距。
  const float Wheel_Radius = 0.0375f;
  const float Wheel_Point_X = 0.150f;
  const float Wheel_Point_Y = 0.150f;

  // OPS 约定下的目标航向，deg，顺时针为正。
  float Target_Angle = 0.0f;

  // OPS 世界坐标系目标位置，+X 向后、+Y 向左，单位 mm。
  float Target_Global_X = 0.0f;
  float Target_Global_Y = 0.0f;

  // 与 OPS 共用上电零点，deg，顺时针为正。
  float Angle_Yaw = 0.0f;

  // 四轮目标角速度，单位 rad/s，已按电机正方向（逆时针为正）换算。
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
 * @brief 设置 OPS 世界坐标系目标 X 坐标（+X 向后），单位 mm
 */
inline void Class_Chassis_MW::Set_Target_Global_X(float __Target_Global_X)
{
  Target_Global_X = __Target_Global_X;
}

/**
 * @brief 设置 OPS 世界坐标系目标 Y 坐标（+Y 向左），单位 mm
 */
inline void Class_Chassis_MW::Set_Target_Global_Y(float __Target_Global_Y)
{
  Target_Global_Y = __Target_Global_Y;
}

/**
 * @brief 同时设置 OPS 世界坐标系目标坐标（+X 向后、+Y 向左），单位 mm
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
 * @brief Set yaw-angle PID proportional gain.
 */
inline void Class_Chassis_MW::Set_Yaw_K_P(float __K_P)
{
  PID_YawAngle.Set_K_P(__K_P);
}

/**
 * @brief Set yaw-angle PID integral gain.
 */
inline void Class_Chassis_MW::Set_Yaw_K_I(float __K_I)
{
  PID_YawAngle.Set_K_I(__K_I);
}

/**
 * @brief Set yaw-angle PID derivative gain.
 */
inline void Class_Chassis_MW::Set_Yaw_K_D(float __K_D)
{
  PID_YawAngle.Set_K_D(__K_D);
}

/**
 * @brief Set yaw-angle PID feedforward gain.
 */
inline void Class_Chassis_MW::Set_Yaw_K_F(float __K_F)
{
  PID_YawAngle.Set_K_F(__K_F);
}

/**
 * @brief Set yaw-angle PID integral output limit.
 */
inline void Class_Chassis_MW::Set_Yaw_I_Out_Max(float __I_Out_Max)
{
  PID_YawAngle.Set_I_Out_Max(__I_Out_Max);
}

/**
 * @brief Set yaw-angle PID output limit.
 */
inline void Class_Chassis_MW::Set_Yaw_Out_Max(float __Out_Max)
{
  PID_YawAngle.Set_Out_Max(__Out_Max);
}


#endif
