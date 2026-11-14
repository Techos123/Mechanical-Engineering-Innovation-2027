/**
 * @file dvc_motor_pd42s1.h
 * @brief PD42S1 闭环步进电机配置与操作
 */

#ifndef DVC_MOTOR_PD42S1_H
#define DVC_MOTOR_PD42S1_H

/* Includes ------------------------------------------------------------------*/

#include "drv_can.h"

/* Exported types ------------------------------------------------------------*/

/**
 * @brief PD42S1 自定义协议电机驱动，使用 1 Mbps 经典 CAN 扩展帧
 * @note 发送 ID 固定 0x1001；接收不按 CAN ID 过滤，按从机地址识别数据来源。
 *       广播/分组地址下驱动器不应答，反馈不会更新。
 *       对外速度单位为 rad/s，位置单位为度，均以减速后的输出轴为准。
 *       Init 仅绑定 CAN 句柄、从机地址和可选减速比，不初始化 CAN 外设，也不发送电机命令。
 *       应用层需先调用 CAN_Init(&hcanX, CAN_Frame_Type::Extended, 回调)；
 *       驱动接收时间戳依赖 SYS_Timestamp，需先初始化。
 */
class Class_Motor_PD42S1
{
public:
  void Init(CAN_HandleTypeDef *hcan, uint8_t __Slave_Address,
            float __Gearbox_Rate = 1.0f);

  inline float Get_Target_Omega() const;

  // HAL_OK仅表示两帧已入邮箱; HAL_BUSY表示邮箱不足, HAL_ERROR表示CAN未启动/提交失败。
  HAL_StatusTypeDef Set_Target_Omega(const float &__Target_Omega);

  void Set_Target_Absolute_Angle(const float &__Angle);

  void Set_Target_Relative_Angle(const float &__Angle);

  void Set_Status_DISABLE();

  void Clear_State();

  void Brake();

  void TIM_1ms_Process_PeriodElapsedCallback();

  void CAN_RxCpltCallback();

  inline float Get_Now_Current() const;

  inline float Get_Now_Angle() const;

  inline float Get_Now_Omega() const;

  inline bool Get_Position_Reached() const;

protected:
  // 初始化相关变量

  // 实际传入的 CAN 句柄及其对应的公共管理对象
  CAN_HandleTypeDef *CAN_Handler = nullptr;
  Struct_CAN_Manage_Object *CAN_Manage_Object = nullptr;
  // 协议从机地址，0 为广播地址，1~255 为从机/分组地址；不校验
  // 广播/分组地址下驱动器不应答，反馈不会更新
  uint8_t Slave_Address = 0U;
  // 主机发送的扩展 ID，固定 0x1001；协议不要求接收 CAN ID
  uint32_t CAN_Tx_ID = 0x1001U;
  // 电机轴转速 / 输出轴转速，默认直连
  float Gearbox_Rate = 1.0f;
  // 速度模式加减速档位，0~200；0 表示直接启动
  const uint8_t Speed_Acceleration = 0U;
  // 绝对位置模式加减速档位，0~200；0 表示直接启动
  const uint8_t Absolute_Position_Acceleration = 25U;
  // 绝对位置模式的输出轴最大角速度，rad/s；300 RPM = 10π rad/s
  const float Absolute_Position_Omega = 31.415926536f;
  // 相对位置模式加减速档位，0~200；0 表示直接启动
  const uint8_t Relative_Position_Acceleration = 25U;
  // 相对位置模式的输出轴最大角速度，rad/s；300 RPM = 10π rad/s
  const float Relative_Position_Omega = 31.415926536f;

  // 目标速度，rad/s，正负表示正反转
  float Target_Omega = 0.0f;

  // 接收回调更新的反馈缓存；初值不代表已收到电机反馈
  volatile float Now_Current = 0.0f; // 相电流，A
  volatile float Now_Angle = 0.0f;   // 输出轴累计位置，度，保留正负号
  volatile float Now_Omega = 0.0f;   // 输出轴角速度，rad/s，保留正负号
  volatile bool Position_Reached = false;

  // 反馈有效标志：收到有效反馈后置位，超时后清零
  volatile bool Feedback_Valid = false;
  // 最近一次有效反馈的毫秒节拍
  volatile uint32_t Last_Feedback_Tick = 0U;

  // 位置反馈共 10 字节，由同一从机地址的 8 + 2 字节两帧组成
  uint8_t Rx_Command_Buffer[10] = {0};
  volatile bool Rx_Position_Pending = false;
  // 收到位置反馈前半段时的毫秒节拍，用于超时清理
  volatile uint32_t Rx_Position_Pending_Tick = 0U;

  // 周期查询顺序：电流、位置、速度、到位标志
  uint8_t Query_Index = 0U;
  // 已提交查询帧的硬件发送缓冲区掩码，0 表示当前无查询帧待发出
  uint32_t Query_Tx_Buffer = 0U;
  // 最近一次确认查询帧已离开发送缓冲区的时间，单位 ms
  uint32_t Query_Tx_Finished_Tick = 0U;
  // 最近一次提交查询帧的时间，单位 ms，用于超时判断
  uint32_t Query_Tx_Submit_Tick = 0U;
  // 查询计时是否已初始化，避免上电后第一条查询立刻发出
  bool Query_Timer_Initialized = false;

  // 两帧命令发送期间置位，1 ms 查询回调据此避让
  volatile bool Tx_Transaction_Busy = false;

  // 内部诊断计数
  volatile uint32_t Rx_Error_Count = 0U;
  volatile uint32_t Query_Timeout_Count = 0U;
  volatile uint8_t Last_Rx_Error_Code = 0U;
};

/* Exported function declarations --------------------------------------------*/

/**
 * @brief 获取输出轴目标角速度
 * @return float 目标角速度，rad/s，正负表示正反转
 */
inline float Class_Motor_PD42S1::Get_Target_Omega() const
{
  return (Target_Omega);
}

/**
 * @brief 获取最近一次有效反馈的相电流
 * @return float 相电流，单位 A
 * @note 只读取缓存，不发送 CAN 帧；首次有效电流反馈前返回初值 0。
 */
inline float Class_Motor_PD42S1::Get_Now_Current() const
{
  return (Now_Current);
}

/**
 * @brief 获取最近一次有效反馈的输出轴累计角度
 * @return float 累计角度，单位度，保留正负号，不限制在一圈内
 * @note 减速比已在接收回调中换算；只读取缓存，不发送 CAN 帧。
 *       首次有效位置反馈前返回初值 0。
 */
inline float Class_Motor_PD42S1::Get_Now_Angle() const
{
  return (Now_Angle);
}

/**
 * @brief 获取最近一次有效反馈的输出轴角速度
 * @return float 角速度，单位 rad/s，正负表示正反转
 * @note 减速比已在接收回调中换算；只读取缓存，不发送 CAN 帧。
 *       首次有效速度反馈前返回初值 0。
 */
inline float Class_Motor_PD42S1::Get_Now_Omega() const
{
  return (Now_Omega);
}

/**
 * @brief 获取最近一次有效反馈的到位标志
 * @return bool true 表示到位，false 表示未到位
 * @note 只读取缓存，不发送 CAN 帧；首次有效到位标志反馈前返回初值 false。
 */
inline bool Class_Motor_PD42S1::Get_Position_Reached() const
{
  return (Position_Reached);
}

#endif
