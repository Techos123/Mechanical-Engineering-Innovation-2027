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
 * 四、OPS 方向实测（角度以度表示，俯视顺时针为正）：
 *     yaw = 0°：前进使 Global_X 增大，右移使 Global_Y 减小。
 *     yaw = 90°：前进使 Global_Y 减小，右移使 Global_X 减小。
 *     yaw = 180°：前进使 Global_X 减小，右移使 Global_Y 增大。
 *     yaw = -90°：前进使 Global_Y 增大，右移使 Global_X 增大。
 *     因此 yaw = 0° 时 OPS +X 对应车体前方，OPS +Y 对应车体左方。
 *
 * 五、OPS 航向：俯视顺时针为正（实测）；若实测相反，把本模块 .cpp 中的
 *     OPS_Yaw_Direction 改为 −1.0f（航向环与坐标变换同时取反）。
 *
 * 六、按上述实测，世界系 → 当前车体系（车体 +X 前、+Y 左）的期望变换为：
 *       [ vx_body ]   [ cosψ  −sinψ ] [ vx_world ]
 *       [ vy_body ] = [ sinψ   cosψ ] [ vy_world ]
 *     其中 ψ 是 OPS yaw。对应的车体前进/右移 → OPS 世界位移为：
 *       ΔX = cosψ·forward − sinψ·right
 *       ΔY = −sinψ·forward − cosψ·right
 *     实测角度序列 0°→90°→180°/−180°→−90°→0°在上述关系下连续。
 *     航向回绕（例如 180° 跳到 −180°）不改变该变换结果。
 *
 * 七、启动基准：OPS 内部完成上电 2 s 采样后，将本次运行的 X/Y/Yaw 设为 0。
 *     MCU 等待 2 s 或上位机等待 2 s 是控制放行门控，不代替 OPS 内部采样。
 *     若确需再次调用 Clear_Position，应在采样结束后由任务调用，无需检查
 *     HAL_BUSY/HAL_OK。目标由上位机按本次启动位置发布，MCU 不统一跨启动原点。
 */

/**
 * @brief 下发状态机（底盘唯一状态）
 * @note ENABLE：上电或从失能恢复时，正在连续发四条使能命令（四槽一轮）；
 *       NORMAL：正常下发四轮速度；
 *       DISABLE：持续下发失能命令（每个下发周期重发一轮）。
 *       是否"允许动"不单独缓存，由 Control_Wheel() 在每个下发槽里
 *       按 OPS 在线状态与 Manual_Disable 实时推导。
 */
enum Enum_Chassis_Send_State
{
  Chassis_Send_State_ENABLE = 0,
  Chassis_Send_State_NORMAL,
  Chassis_Send_State_DISABLE,
};

/**
 * @brief 麦克纳姆轮底盘
 * @note 初始化完成后再调用控制接口及周期回调。
 *       目标值和 PID 参数由调用方保证合法。
 *       坐标与符号约定见文件开头的说明。
 *       时序：解算 6 ms（与 OPS 上报周期一致），下发电机命令 12 ms 一轮，
 *       一轮分 4 个 3 ms 槽，每槽只发一条命令（2 帧 CAN 连发）。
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

  // 下发层当前是否处于可动状态（ENABLE / NORMAL 为真）。
  inline bool Is_Chassis_Enabled() const;

  // 人工失能锁：true 禁止底盘自动使能，需显式置 false 才能恢复。
  inline void Set_Manual_Disable(bool __Manual_Disable);

  // 目标航向采用 OPS 约定，deg，顺时针为正。
  inline void Set_Target_Angle(float __Target_Angle);

  // OPS 当前坐标系目标位置，单位 mm；目标由上位机按本次启动位置发布。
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

  // 6 ms 解算：读取一帧 OPS、航向/位置 PID、逆运动学，发布四轮目标角速度。
  void TIM_6ms_Resolution_PeriodElapsedCallback();

  // 下发状态判定：只根据 OPS 在线状态与人工锁切换 Send_State，不发任何帧。
  // 由解算任务每 6 ms 调用一次；对掉线/stop 的响应最坏滞后 6 ms。
  void Update_Send_State();

  // 一轮下发：按 0→1→2→3 遍历四台电机，每条命令之间 osDelay(3)，一轮 12 ms。
  // 不读 OPS、不读人工锁，只按 Send_State 机械执行，是所有电机帧的唯一出口。
  // 内部含 osDelay，必须由 RTOS 任务调用；状态由 Update_Send_State() 维护。
  void Control_Wheel();

protected:
  // 几何尺寸，单位 m，轮距为半轴距/半轮距。
  const float Wheel_Radius = 0.0375f;
  const float Wheel_Point_X = 0.1135f;
  const float Wheel_Point_Y = 0.1135f;

  // OPS 约定下的目标航向，deg，顺时针为正。
  float Target_Angle = 0.0f;

  // OPS 当前坐标系目标位置，单位 mm；目标由上位机按本次启动位置发布。
  float Target_Global_X = 0.0f;
  float Target_Global_Y = 0.0f;

  // 与 OPS 共用上电零点，deg，顺时针为正。
  float Angle_Yaw = 0.0f;

  // 四轮目标角速度，单位 rad/s，已按电机正方向（逆时针为正）换算。
  // 由 6 ms 解算任务写、12 ms 下发任务读。单个 32 位 float 的读写在
  // Cortex-M4 上原子；四轮之间不要求同一拍快照，因此无需临界区。
  volatile float Target_Wheel_Omega[4] = {};

  // 人工失能锁：true 时禁止底盘自动使能。
  // 由串口中断写、下发任务读。
  volatile bool Manual_Disable = false;

  // 下发状态机当前状态（底盘唯一状态），以及使能阶段剩余的使能命令条数。
  // Send_State 只有一个写者（解算任务的 Update_Send_State），但 Is_Chassis_Enabled()
  // 允许其他任务读，所以加 volatile。
  volatile Enum_Chassis_Send_State Send_State = Chassis_Send_State_ENABLE;
  // 解算任务重置为 4、下发任务逐条递减，两个任务共享，必须 volatile。
  volatile uint8_t Enable_Remaining = 4U;

  void Resolve_PID();

  void Dynamics_Inverse_Resolution();

  float Get_Shortest_Yaw_Error(
      float target_yaw, float current_yaw);
};

/**
 * @brief 下发层当前是否处于可动状态
 */
inline bool Class_Chassis_MW::Is_Chassis_Enabled() const
{
  return Send_State != Chassis_Send_State_DISABLE;
}

/**
 * @brief 设置人工失能锁
 * @note true：锁定后即使 OPS 在线也不会自动使能（下一个下发槽生效）。
 *       false：解除锁定，下一个下发槽按 OPS 状态决定是否恢复。
 */
inline void Class_Chassis_MW::Set_Manual_Disable(bool __Manual_Disable)
{
  Manual_Disable = __Manual_Disable;
}

/**
 * @brief 设置 OPS 约定下的目标航向
 */
inline void Class_Chassis_MW::Set_Target_Angle(float __Target_Angle)
{
  Target_Angle = __Target_Angle;
}

/**
 * @brief 设置 OPS 当前坐标系目标 X 坐标，单位 mm（yaw 0° 时前进为 +X）
 */
inline void Class_Chassis_MW::Set_Target_Global_X(float __Target_Global_X)
{
  Target_Global_X = __Target_Global_X;
}

/**
 * @brief 设置 OPS 当前坐标系目标 Y 坐标，单位 mm（yaw 0° 时左移为 +Y）
 */
inline void Class_Chassis_MW::Set_Target_Global_Y(float __Target_Global_Y)
{
  Target_Global_Y = __Target_Global_Y;
}

/**
 * @brief 同时设置 OPS 当前坐标系目标坐标，单位 mm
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
