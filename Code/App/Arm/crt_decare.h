/**
 * @file crt_decare.h
 * @brief 三关节机械臂与夹爪控制
 */

#ifndef CRT_DECARE_H
#define CRT_DECARE_H

#include "dvc_motor_pd42s1.h"
#include "dvc_motor_servo.h"

/**
 * @brief 夹爪开合状态，与舵机角度表的下标一致
 */
enum Enum_Gripper_State
{
  Gripper_State_OPEN = 0,
  Gripper_State_CLOSED,
};

/**
 * @brief 机械臂预设位姿
 * @note 关节角度单位为度，以各驱动器的当前零点为参考。
 *       数组下标 0、1、2 依次对应从机 0x05、0x06、0x07。
 */
struct Struct_Arm_Pose
{
  float Joint_Angle[3];
  Enum_Gripper_State Gripper_State;
};

// 夹爪张开、闭合对应的舵机角度，待实测后分别修改，单位度。
inline constexpr float Gripper_Angle[2] = {0.0f, 0.0f};

// 初始化位姿：三个关节暂定 0 度，夹爪张开。
inline constexpr Struct_Arm_Pose Arm_Init_Pose = {
    {0.0f, 0.0f, 0.0f}, Gripper_State_OPEN};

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
 *       6. 调用方保证关节索引、枚举及角度合法，不做运行时参数校验。
 */
class Class_Arm_Decare
{
public:
  Class_Motor_PD42S1 Motor_Joint[3];
  Class_Motor_Servo Motor_Gripper;

  // 舵机物理最大转角默认 180 度，应按实际舵机规格传入。
  // 初始化设备后，内部发送一次 Arm_Init_Pose，不执行零点标定。
  void Init(float Gripper_Max_Angle = 180.0f);

  void Set_Gripper_State(Enum_Gripper_State State);

  // Joint_Index 为 0~2；Angle 为输出轴绝对目标角度，单位度。
  void Set_Joint_Angle(uint8_t Joint_Index, float Angle);

  // 一次传入三个关节的绝对目标角度，依次发送，不等待机械运动完成。
  void Set_Joint_Angles(float Joint1, float Joint2, float Joint3);

  // 一次设置三个关节的绝对目标角度和夹爪状态。
  void Set_Pose(const Struct_Arm_Pose &Pose);
};

#endif // CRT_DECARE_H
