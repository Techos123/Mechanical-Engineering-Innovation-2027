#include "crt_mw.h"
#include "alg_basic.h"
#include "cmsis_os2.h"

/**
 * @brief 轮组编号：a[b] 中 a 为 CAN 从机地址，b 为数组下标
 *        1[0] 4[3]
 *        2[1] 3[2]
 *        俯视图，上排为车头：0=左前、1=左后、2=右后、3=右前。
 *        车体系：前 X、左 Y、上 Z，绕 +Z 逆时针为正。
 */

namespace
{
/**
 * @brief OPS 航向符号
 * @note 俯视顺时针为正时取 +1.0f；若实测逆时针为正，改为 -1.0f。
 *       该常量同时作用于航向环和坐标变换，两者必须保持一致。
 */
constexpr float OPS_Yaw_Direction = +1.0f;

/**
 * @brief 电机正方向到“车轮前滚为正”的映射
 * @note 约定：从各自轮外侧（电机轴伸端）看，逆时针旋转为正。
 *       左轮轴朝车体 +Y，正转即车轮前滚，取 +1；
 *       右轮轴朝车体 -Y，正转时车轮后滚，取 -1。
 *       若实测四轮转向与上述约定整体相反，把四个符号同时取反。
 */
constexpr float Motor_Direction[4] = {
    +1.0f, // [0] 左前，从站地址 1
    +1.0f, // [1] 左后，从站地址 2
    -1.0f, // [2] 右后，从站地址 3
    -1.0f, // [3] 右前，从站地址 4
};
} // namespace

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
void Class_Chassis_MW::Control_PeriodElapsedCallback()
{
  Output_To_Motor();
}

/**
 * @brief 计算最短航向误差
 * @param target_yaw 目标航向，deg，OPS 约定
 * @param current_yaw 实际航向，deg，OPS 约定
 * @return 归化到 [-180, 180) 的误差，正值代表当前偏航向正方向
 */
float Class_Chassis_MW::Get_Shortest_Yaw_Error(
    float target_yaw, float current_yaw)
{
  // 取 当前 − 目标，使输出符号直接对应“逆时针为正”的角速度。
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

  // OPS 俯视顺时针为正时，误差 (当前 − 目标) > 0 表示航向偏顺时针，
  // 需要用逆时针（+Z）角速度修正，因此直接送入航向 PID。
  const float yaw_error =
      OPS_Yaw_Direction *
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
 * @brief OPS 世界系速度转换为车体系速度，再计算四轮角速度
 */
void Class_Chassis_MW::Dynamics_Inverse_Resolution()
{
  // OPS 世界坐标系中的目标线速度，单位 m/s。
  const float vx_world = PID_Global_X.Get_Out();
  const float vy_world = PID_Global_Y.Get_Out();

  // ① OPS 世界系 → 上电车体系（固定安装映射，与航向无关）。
  //    实测：车体前进(+) 使 OPS X 减小，车体左移(+) 使 OPS Y 增大，
  //    即 车体 +X = OPS −X，车体 +Y = OPS +Y。
  const float vx_zero = -vx_world;
  const float vy_zero = +vy_world;

  // ② 上电车体系 → 当前车体系。
  //    车体系相对上电姿态顺时针转 ψ，则同一矢量的分量逆时针转 ψ，
  //    直接使用标准旋转矩阵 R(ψ)。
  const float yaw_rad =
      OPS_Yaw_Direction * Angle_Yaw * BASIC_MATH_DEG_TO_RAD;
  const float c = arm_cos_f32(yaw_rad);
  const float s = arm_sin_f32(yaw_rad);

  const float vx_body = c * vx_zero - s * vy_zero;
  const float vy_body = s * vx_zero + c * vy_zero;

  // ③ 车体系三自由度 → 四轮“前滚为正”的角速度，单位 rad/s。
  //    轮序 0=左前 1=左后 2=右后 3=右前，rotation 为自转项 ω·(lx+ly)。
  const float omega = PID_YawAngle.Get_Out();
  const float rotation = omega * (Wheel_Point_X + Wheel_Point_Y);

  const float wheel_forward[4] = {
      (vx_body - vy_body - rotation) / Wheel_Radius, // [0] 左前
      (vx_body + vy_body - rotation) / Wheel_Radius, // [1] 左后
      (vx_body - vy_body + rotation) / Wheel_Radius, // [2] 右后
      (vx_body + vy_body + rotation) / Wheel_Radius, // [3] 右前
  };

  // ④ 车轮前滚 → 电机正方向：左右电机镜像安装，右轮取反。
  for (int i = 0; i < 4; i++)
  {
    Target_Wheel_Omega[i] = Motor_Direction[i] * wheel_forward[i];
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
        Motor_Wheel[i].Set_Status_DISABLE();
        osDelay(3);
      }
      break;
    }
    case (Chassis_Control_Type_NORMAL):
    {
      for (int i = 0; i < 4; i++)
      {
        Motor_Wheel[i].Set_Target_Omega(Target_Wheel_Omega[i]);
        osDelay(3);
      }
      break;
    }
  }
}


void Class_Chassis_MW::Start_Motor()
{
  for (int i = 0; i < 4; i++)
  {
    Motor_Wheel[i].Set_Status_ENABLE();
    osDelay(3);
  }
}
