/**
 * @file crt_decare.h
 * @brief 三关节机械臂与夹爪控制
 */

#ifndef CRT_DECARE_H
#define CRT_DECARE_H

#include "dvc_motor_pd42s1.h"
#include "dvc_motor_servo.h"

/**
 * @brief 夹爪开合状态
 * @note 枚举只表示逻辑状态，对应的舵机目标角度在 crt_decare.cpp 内标定。
 */
enum Enum_Gripper_State : uint8_t
{
  Open = 0, // 张开
  Closed,   // 闭合
};

/**
 * @brief 机械臂预设位姿
 * @note 关节目标位置为 PD42S1 编码器计数，每转 51200 计数，
 *       以各驱动器的当前零点为参考；夹爪为逻辑开关状态。
 *       数组下标 0、1、2 依次对应从机 0x05、0x06、0x07。
 */
struct Struct_Arm_Pose
{
  int Joint_Encoder[3];
  Enum_Gripper_State Gripper_State;
};

// 初始化位姿：按通信协议中的编码器初值设置，夹爪闭合。
inline constexpr Struct_Arm_Pose Arm_Init_Pose = {
    {23118, 0, -51200}, Closed};

/**
 * @brief CAN2 三关节机械臂，TIM1 CH1 PWM 舵机夹爪
 * @note 调用约定：
 *       1. Init 前完成 CAN2、TIM1 和 GPIO 初始化，并调用
 *          CAN_Init(&hcan2, CAN_Frame_Type::Extended, 回调)。
 *       2. TIM1 计数频率为 1 MHz，ARR = 19999，CH1 尚未启动。
 *       3. Init 在 RTOS 任务中调用一次，随后才能调用控制接口。
 *       4. Init 和关节控制接口包含任务延时，不在中断或关中断时调用。
 *       5. 同一 CAN2 的命令发送、查询及本类接口由调用方串行调度，
 *          每条电机命令提交前保证至少有两个空闲发送邮箱。
 *       6. 调用方保证关节索引、枚举及编码器计数合法，不做运行时参数校验。
 */
class Class_Arm_Decare
{
public:
  // 舵机物理最大转角默认 180 度，应按实际舵机规格传入。
  // 初始化设备后，内部发送一次 Arm_Init_Pose，不执行零点标定。
  void Init(float Gripper_Max_Angle = 180.0f);

  void Set_Gripper_State(Enum_Gripper_State State);

  // Joint_Index 为 0~2；Target_Encoder 为输出轴绝对目标位置，单位编码器计数。
  void Set_Joint_Position(uint8_t Joint_Index, int Target_Encoder);

  // 一次传入三个关节的绝对目标编码器位置，依次发送，不等待机械运动完成。
  void Set_Joint_Positions(int Joint1, int Joint2, int Joint3);

  // 一次设置三个关节的绝对目标编码器位置和夹爪状态。
  void Set_Pose(const Struct_Arm_Pose &Pose);

  // 直接传参版本，避免在调用点构造聚合体。
  void Set_Pose(int Joint1, int Joint2, int Joint3,
                Enum_Gripper_State Gripper_State);

  void Process_Position_Query();

  inline bool Get_Joint_Position_Reached(uint8_t Joint_Index) const
  {
    return Motor_Joint[Joint_Index].Get_Position_Reached();
  }

  inline void Brake_Joint(uint8_t Joint_Index)
  {
    Motor_Joint[Joint_Index].Brake();
  }

  void CAN_RxCpltCallback(const CAN_RxHeaderTypeDef &Rx_Header,
                          const uint8_t *Rx_Buffer);

protected:
  uint8_t Query_Motor_Index = 0U;

  Class_Motor_PD42S1 Motor_Joint[3];
  Class_Motor_Servo Motor_Gripper;
};

#endif // CRT_DECARE_H
