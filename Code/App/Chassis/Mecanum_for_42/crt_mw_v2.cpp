#include "crt_mw_v2.h"
#include "alg_basic.h"
#include "cmsis_os2.h"

/**
 * @brief 轮组编号：a[b] 中 a 为 CAN 从机地址，b 为数组下标
 *        1[0] 4[3]
 *        2[1] 3[2]
 *        俯视图，上排为车头：0=左前、1=左后、2=右后、3=右前。
 *        车体系：前 X、左 Y、上 Z，绕 +Z 逆时针为正。
 *        OPS 实测方向表见 crt_mw_v2.h。当前解算直接使用实测对应的 yaw 旋转矩阵。
 *
 *        时序：解算 6 ms，下发电机命令 12 ms 一轮，一轮 4 个 3 ms 槽。
 *        每槽只发一条命令，命令之间的 ≥2 ms 间隔由调用方的 osDelay(3) 保证。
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

  // 位置 PID：输入 mm，输出 m/s。时间片 0.006 s = 解算周期 6 ms。
  PID_Global_X.Init(
      0.0020f, 0.0f, 0.0f, 0.0f, 0.0f, 0.6f, 0.006f);
  PID_Global_Y.Init(
      0.0020f, 0.0f, 0.0f, 0.0f, 0.0f, 0.6f, 0.006f);

  // 航向 PID：输入 deg，输出 rad/s。时间片同为 6 ms。
  PID_YawAngle.Init(
      0.1f, 0.0f, 0.0f, 0.0f, 0.0f, 1.5f, 0.006f, 0.01f);

  Motor_Wheel[0].Init_Speed_Mode(&hcan1, 0x01U, 1.0f, 5U);
  Motor_Wheel[1].Init_Speed_Mode(&hcan1, 0x02U, 1.0f, 5U);
  Motor_Wheel[2].Init_Speed_Mode(&hcan1, 0x03U, 1.0f, 5U);
  Motor_Wheel[3].Init_Speed_Mode(&hcan1, 0x04U, 1.0f, 5U);
}

/**
 * @brief 底盘解算回调，按 6 ms 周期调度
 * @note 纯计算：只产出四轮目标角速度，不做使能/失能判定
 *       （判定放在 Control_Wheel() 的下发槽里，直接看 OPS 状态与人工锁）。
 */
void Class_Chassis_MW::TIM_6ms_Resolution_PeriodElapsedCallback()
{
  Resolve_PID();
  Dynamics_Inverse_Resolution();
}

/**
 * @brief 下发状态判定
 * @note 只切换 Send_State，不发任何 CAN 帧；是唯一读取 OPS 在线状态与人工锁的地方。
 *       由解算任务每 6 ms 调用一次，对掉线/stop 的响应最坏滞后 6 ms。
 */
void Class_Chassis_MW::Update_Send_State()
{
  // 允许动的唯一判据：OPS 在线 且 未被人为锁定。
  const bool Allowed = (OPS->Get_Status() == OPS_Status_ENABLE) && !Manual_Disable;

  switch (Send_State)
  {
    case Chassis_Send_State_ENABLE:
    case Chassis_Send_State_NORMAL:
    {
      if (!Allowed)
      {
        Send_State = Chassis_Send_State_DISABLE;
        Enable_Remaining = 0U;
      }
      else if (Enable_Remaining == 0U)
      {
        // 四条使能已在上一轮发完，本轮开始发速度。
        Send_State = Chassis_Send_State_NORMAL;
      }
      break;
    }
    case Chassis_Send_State_DISABLE:
    default:
    {
      if (Allowed)
      {
        Send_State = Chassis_Send_State_ENABLE;
        Enable_Remaining = 4U;
      }
      break;
    }
  }
}

/**
 * @brief 一轮下发：遍历四台电机，每条命令之间间隔一个槽
 * @note 一条命令占一个 3 ms 槽，四条命令 + 末尾槽 = 12 ms 一轮。
 *       同一条总线上的不同命令之间必须 ≥2 ms：1 ms 节拍下 osDelay(3)
 *       的实际延时为 (2, 3] ms，这是能证明该间隔的最小写法。
 *       不读 OPS、不读人工锁，只按 Send_State 机械执行；
 *       状态由解算任务通过 Update_Send_State() 维护。
 * @note 内部含 osDelay，必须在 RTOS 任务上下文调用。
 */
void Class_Chassis_MW::Control_Wheel()
{
  for (uint8_t i = 0U; i < 4U; i++)
  {
    switch (Send_State)
    {
      case Chassis_Send_State_NORMAL:
      {
        Motor_Wheel[i].Set_Target_Omega(Target_Wheel_Omega[i]);
        break;
      }
      case Chassis_Send_State_ENABLE:
      {
        Motor_Wheel[i].Set_Status_ENABLE();
        // 只递减计数；转 NORMAL 由下一轮的 Update_Send_State() 完成。
        if (Enable_Remaining > 0U)
        {
          Enable_Remaining--;
        }
        break;
      }
      case Chassis_Send_State_DISABLE:
      default:
      {
        Motor_Wheel[i].Set_Status_DISABLE();
        break;
      }
    }

    // 槽间隔：同时保证本条命令与下一条命令之间 ≥2 ms。
    osDelay(3U);
  }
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
  // X/Y 位置反馈直接使用 OPS 当前运行坐标系中的 pose.Global_X/Y，不要按 yaw
  // 再旋转位置值。上位机按本次启动位置发布目标，MCU 不做跨启动场地坐标映射。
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

  // OPS yaw 俯视顺时针为正，车体 +X 向前、+Y 向左。
  const float yaw_rad =
      OPS_Yaw_Direction * Angle_Yaw * BASIC_MATH_DEG_TO_RAD;
  const float c = arm_cos_f32(yaw_rad);
  const float s = arm_sin_f32(yaw_rad);

  // OPS 世界系速度 → 当前车体系速度，按四方向实测直接旋转。
  const float vx_body = c * vx_world - s * vy_world;
  const float vy_body = s * vx_world + c * vy_world;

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
