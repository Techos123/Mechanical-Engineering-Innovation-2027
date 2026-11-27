/**
 * @file dvc_ops.h
 * @brief Odom1lite OPS V2 串口协议封装
 */
#ifndef DVC_OPS_H
#define DVC_OPS_H

#include "drv_uart.h"

enum Enum_OPS_Status
{
  OPS_Status_DISABLE = 0,
  OPS_Status_ENABLE,
};

enum Enum_OPS_Data_Type : uint8_t
{
  OPS_Data_Type_Telemetry = 0x01,
  OPS_Data_Type_Command = 0x10,
  OPS_Data_Type_ACK = 0x11,
  OPS_Data_Type_Status = 0x12,
};

enum Enum_OPS_Command : uint8_t
{
  OPS_Command_Send_Period = 0x03,
  OPS_Command_Reboot = 0x09,
  OPS_Command_Clear_Position = 0x0e,
  OPS_Command_Wheel_Diameter = 0x0f,
};

enum Enum_OPS_ACK_Status : uint8_t
{
  OPS_ACK_Status_OK = 0x00,
  OPS_ACK_Status_Invalid_Parameter = 0x01,
  OPS_ACK_Status_Unsupported = 0x02,
  OPS_ACK_Status_Execution_Failed = 0x03,
};

/**
 * @brief 最近一帧遥测。位置 mm，航向 deg，速度 mm/s，加速度 mm/s^2。
 * @note 本层按协议原样换算数值，不归一化轴向或航向符号；项目方向约定见底盘模块。
 */
struct Struct_OPS_Telemetry_Data
{
  uint16_t Sequence = 0;        // 设备发送的遥测帧递增序号，16 位循环计数
  float Global_X = 0.0f;        // 世界坐标系 X 轴位置，单位 mm，协议原始值 / 100
  float Global_Y = 0.0f;        // 世界坐标系 Y 轴位置，单位 mm，协议原始值 / 100
  float Yaw = 0.0f;             // 航向角，单位 deg，协议原始值 / 1000，保留设备输出范围
  float Velocity_X = 0.0f;      // 机体坐标系 X 轴速度，单位 mm/s，协议原始值 / 1000
  float Velocity_Y = 0.0f;      // 机体坐标系 Y 轴速度，单位 mm/s，协议原始值 / 1000
  float Acceleration_X = 0.0f;  // 机体坐标系 X 轴加速度，单位 mm/s^2，协议原始值 / 1000
  float Acceleration_Y = 0.0f;  // 机体坐标系 Y 轴加速度，单位 mm/s^2，协议原始值 / 1000
};

/** @brief 最近一帧命令应答，Sequence 用于匹配发送命令。 */
struct Struct_OPS_ACK_Data
{
  uint16_t Sequence = 0;
  Enum_OPS_Command Command = static_cast<Enum_OPS_Command>(0);
  Enum_OPS_ACK_Status Status = OPS_ACK_Status_OK;
  uint32_t Value = 0;
};

/**
 * @brief OPS V2 里程计，使用外部已配置的921600/8N1串口。
 * @note 本对象需持续存活并独占绑定串口；发送接口由同一任务调用。
 *       Init 应在通信启动前调用，不配置串口、不发送命令。
 */
class Class_OPS
{
public:
  void Init(UART_HandleTypeDef *huart);
  inline Enum_OPS_Status Get_Status() const;
  inline float Get_Global_X() const;
  inline float Get_Global_Y() const;
  inline float Get_Angle_Yaw() const;
  inline float Get_Velocity_X() const;
  inline float Get_Velocity_Y() const;
  inline float Get_Accelerate_X() const;
  inline float Get_Accelerate_Y() const;

  // 按值读取完整帧，临界区只复制数据；遥测在线状态由 Get_Status() 判断。
  Struct_OPS_Telemetry_Data Get_Telemetry_Data() const;
  Struct_OPS_ACK_Data Get_ACK_Data() const;
  void UART_RxCpltCallback(uint8_t *Rx_Data, uint16_t Length);
  // 由外部每 12 ms 调用；遥测序号一个周期未变化即判离线。
  // 调用周期必须大于设备的遥测发送周期（本工程为 6 ms），否则正常数据也会被判离线。
  void TIM_12ms_Alive_PeriodElapsedCallback();

  // 返回 HAL_OK/HAL_BUSY/HAL_ERROR；HAL_OK 仅表示已提交发送，执行结果见 ACK。
  uint8_t Send_Command(Enum_OPS_Command Command, uint32_t Value = 0U);
  inline uint8_t Set_Send_Period(uint32_t Period_ms);
  inline uint8_t Reboot();
  inline uint8_t Clear_Position();
  inline uint8_t Set_Wheel_Diameter(uint16_t Diameter_mm);

  inline uint16_t Get_Last_Command_Sequence() const;

protected:
  Struct_UART_Manage_Object *UART_Manage_Object = nullptr;
  Struct_OPS_Telemetry_Data Data_Telemetry{};
  Struct_OPS_ACK_Data Data_ACK{};
  volatile Enum_OPS_Status OPS_Status = OPS_Status_ENABLE;
  // 上次存活检查看到的遥测序号。
  uint16_t Last_Alive_Sequence = 0;
  // LEN 为一个字节，缓存最大通用帧，以便整帧跳过未定义载荷的状态帧。
  uint8_t Rx_Buffer[255U + 8U]{};
  uint16_t Rx_Length = 0;
  uint8_t Tx_Buffer[15]{};
  uint16_t Next_Command_Sequence = 0;
  uint16_t Last_Command_Sequence = 0;

  bool Try_Process_Frame();
  void Discard_Stream_Prefix(uint16_t Length);
  void Data_Process();
};

inline Enum_OPS_Status Class_OPS::Get_Status() const
{
  return OPS_Status;
}
inline float Class_OPS::Get_Global_X() const
{
  return Get_Telemetry_Data().Global_X;
}
inline float Class_OPS::Get_Global_Y() const
{
  return Get_Telemetry_Data().Global_Y;
}
inline float Class_OPS::Get_Angle_Yaw() const
{
  return Get_Telemetry_Data().Yaw;
}
inline float Class_OPS::Get_Velocity_X() const
{
  return Get_Telemetry_Data().Velocity_X;
}
inline float Class_OPS::Get_Velocity_Y() const
{
  return Get_Telemetry_Data().Velocity_Y;
}
inline float Class_OPS::Get_Accelerate_X() const
{
  return Get_Telemetry_Data().Acceleration_X;
}
inline float Class_OPS::Get_Accelerate_Y() const
{
  return Get_Telemetry_Data().Acceleration_Y;
}
inline uint16_t Class_OPS::Get_Last_Command_Sequence() const
{
  return Last_Command_Sequence;
}
inline uint8_t Class_OPS::Set_Send_Period(uint32_t Period_ms)
{
  return Send_Command(OPS_Command_Send_Period, Period_ms);
}
inline uint8_t Class_OPS::Reboot()
{
  return Send_Command(OPS_Command_Reboot);
}
inline uint8_t Class_OPS::Clear_Position()
{
  return Send_Command(OPS_Command_Clear_Position);
}
inline uint8_t Class_OPS::Set_Wheel_Diameter(uint16_t Diameter_mm)
{
  return Send_Command(OPS_Command_Wheel_Diameter, Diameter_mm);
}

#endif
