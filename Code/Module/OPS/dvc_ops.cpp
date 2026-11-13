#include "dvc_ops.h"
#include <string.h>


namespace
{
// 0x1021 多项式的字节查表，常量表占用 512 字节 Flash。
constexpr uint16_t CRC_16_Table[256] = {
  0x0000U, 0x1021U, 0x2042U, 0x3063U, 0x4084U, 0x50a5U, 0x60c6U, 0x70e7U,
  0x8108U, 0x9129U, 0xa14aU, 0xb16bU, 0xc18cU, 0xd1adU, 0xe1ceU, 0xf1efU,
  0x1231U, 0x0210U, 0x3273U, 0x2252U, 0x52b5U, 0x4294U, 0x72f7U, 0x62d6U,
  0x9339U, 0x8318U, 0xb37bU, 0xa35aU, 0xd3bdU, 0xc39cU, 0xf3ffU, 0xe3deU,
  0x2462U, 0x3443U, 0x0420U, 0x1401U, 0x64e6U, 0x74c7U, 0x44a4U, 0x5485U,
  0xa56aU, 0xb54bU, 0x8528U, 0x9509U, 0xe5eeU, 0xf5cfU, 0xc5acU, 0xd58dU,
  0x3653U, 0x2672U, 0x1611U, 0x0630U, 0x76d7U, 0x66f6U, 0x5695U, 0x46b4U,
  0xb75bU, 0xa77aU, 0x9719U, 0x8738U, 0xf7dfU, 0xe7feU, 0xd79dU, 0xc7bcU,
  0x48c4U, 0x58e5U, 0x6886U, 0x78a7U, 0x0840U, 0x1861U, 0x2802U, 0x3823U,
  0xc9ccU, 0xd9edU, 0xe98eU, 0xf9afU, 0x8948U, 0x9969U, 0xa90aU, 0xb92bU,
  0x5af5U, 0x4ad4U, 0x7ab7U, 0x6a96U, 0x1a71U, 0x0a50U, 0x3a33U, 0x2a12U,
  0xdbfdU, 0xcbdcU, 0xfbbfU, 0xeb9eU, 0x9b79U, 0x8b58U, 0xbb3bU, 0xab1aU,
  0x6ca6U, 0x7c87U, 0x4ce4U, 0x5cc5U, 0x2c22U, 0x3c03U, 0x0c60U, 0x1c41U,
  0xedaeU, 0xfd8fU, 0xcdecU, 0xddcdU, 0xad2aU, 0xbd0bU, 0x8d68U, 0x9d49U,
  0x7e97U, 0x6eb6U, 0x5ed5U, 0x4ef4U, 0x3e13U, 0x2e32U, 0x1e51U, 0x0e70U,
  0xff9fU, 0xefbeU, 0xdfddU, 0xcffcU, 0xbf1bU, 0xaf3aU, 0x9f59U, 0x8f78U,
  0x9188U, 0x81a9U, 0xb1caU, 0xa1ebU, 0xd10cU, 0xc12dU, 0xf14eU, 0xe16fU,
  0x1080U, 0x00a1U, 0x30c2U, 0x20e3U, 0x5004U, 0x4025U, 0x7046U, 0x6067U,
  0x83b9U, 0x9398U, 0xa3fbU, 0xb3daU, 0xc33dU, 0xd31cU, 0xe37fU, 0xf35eU,
  0x02b1U, 0x1290U, 0x22f3U, 0x32d2U, 0x4235U, 0x5214U, 0x6277U, 0x7256U,
  0xb5eaU, 0xa5cbU, 0x95a8U, 0x8589U, 0xf56eU, 0xe54fU, 0xd52cU, 0xc50dU,
  0x34e2U, 0x24c3U, 0x14a0U, 0x0481U, 0x7466U, 0x6447U, 0x5424U, 0x4405U,
  0xa7dbU, 0xb7faU, 0x8799U, 0x97b8U, 0xe75fU, 0xf77eU, 0xc71dU, 0xd73cU,
  0x26d3U, 0x36f2U, 0x0691U, 0x16b0U, 0x6657U, 0x7676U, 0x4615U, 0x5634U,
  0xd94cU, 0xc96dU, 0xf90eU, 0xe92fU, 0x99c8U, 0x89e9U, 0xb98aU, 0xa9abU,
  0x5844U, 0x4865U, 0x7806U, 0x6827U, 0x18c0U, 0x08e1U, 0x3882U, 0x28a3U,
  0xcb7dU, 0xdb5cU, 0xeb3fU, 0xfb1eU, 0x8bf9U, 0x9bd8U, 0xabbbU, 0xbb9aU,
  0x4a75U, 0x5a54U, 0x6a37U, 0x7a16U, 0x0af1U, 0x1ad0U, 0x2ab3U, 0x3a92U,
  0xfd2eU, 0xed0fU, 0xdd6cU, 0xcd4dU, 0xbdaaU, 0xad8bU, 0x9de8U, 0x8dc9U,
  0x7c26U, 0x6c07U, 0x5c64U, 0x4c45U, 0x3ca2U, 0x2c83U, 0x1ce0U, 0x0cc1U,
  0xef1fU, 0xff3eU, 0xcf5dU, 0xdf7cU, 0xaf9bU, 0xbfbaU, 0x8fd9U, 0x9ff8U,
  0x6e17U, 0x7e36U, 0x4e55U, 0x5e74U, 0x2e93U, 0x3eb2U, 0x0ed1U, 0x1ef0U,
};

// CCITT-FALSE，覆盖 VERSION、TYPE、LEN 和载荷，不包含帧头、CRC与帧尾。
uint16_t CRC_16(const uint8_t *Data, uint16_t Length)
{
  uint16_t Checksum = 0xffffU;
  for (uint16_t i = 0; i < Length; ++i)
  {
    const uint8_t Index = static_cast<uint8_t>((Checksum >> 8U) ^ Data[i]);
    Checksum = static_cast<uint16_t>((Checksum << 8U) ^ CRC_16_Table[Index]);
  }
  return Checksum;
}

template <typename T>
T Read_Snapshot(const T &Data)
{
  const uint32_t Primask = __get_PRIMASK();
  __disable_irq();
  const T Snapshot = Data;
  if (Primask == 0U)
  {
    __enable_irq();
  }
  return Snapshot;
}
} // namespace

void Class_OPS::Init(UART_HandleTypeDef *huart)
{
  UART_Manage_Object = UART_Get_Manage_Object(huart);
  Data_Telemetry = {};
  Data_ACK = {};
  OPS_Status = OPS_Status_DISABLE;
  Last_Alive_Sequence = 0;
  Rx_Length = 0;
  Next_Command_Sequence = 0;
  Last_Command_Sequence = 0;
}

Struct_OPS_Telemetry_Data Class_OPS::Get_Telemetry_Data() const
{
  return Read_Snapshot(Data_Telemetry);
}

Struct_OPS_ACK_Data Class_OPS::Get_ACK_Data() const
{
  return Read_Snapshot(Data_ACK);
}

void Class_OPS::UART_RxCpltCallback(uint8_t *Rx_Data, uint16_t Length)
{
  if (Rx_Data == nullptr)
  {
    return;
  }
  for (uint16_t i = 0; i < Length; ++i)
  {
    // 每字节尝试解析，完整帧立即消费，单次大输入也不会被截断。
    Rx_Buffer[Rx_Length++] = Rx_Data[i];
    while (Try_Process_Frame())
    {
    }
  }
}

bool Class_OPS::Try_Process_Frame()
{
  if (Rx_Length == 0U)
  {
    return false;
  }
  if (Rx_Buffer[0] != 0xaaU ||
      (Rx_Length >= 2U && Rx_Buffer[1] != 0x55U) ||
      (Rx_Length >= 3U && Rx_Buffer[2] != 0x02U))
  {
    Discard_Stream_Prefix(1U);
    return true;
  }
  if (Rx_Length < 5U)
  {
    return false;
  }

  uint8_t Payload_Length;
  switch (Rx_Buffer[3])
  {
    case OPS_Data_Type_Telemetry:
      Payload_Length = 30U;
      break;
    case OPS_Data_Type_ACK:
      Payload_Length = 8U;
      break;
    case OPS_Data_Type_Status:
      // 说明书只定义类型，校验后整帧跳过，不解释状态载荷。
      Payload_Length = Rx_Buffer[4];
      break;
    default:
      Discard_Stream_Prefix(1U);
      return true;
  }
  if (Rx_Buffer[4] != Payload_Length)
  {
    Discard_Stream_Prefix(1U);
    return true;
  }
  const uint16_t Frame_Length = Payload_Length + 8U;
  if (Rx_Length < Frame_Length)
  {
    return false;
  }
  uint16_t Received_CRC;
  memcpy(&Received_CRC, &Rx_Buffer[Frame_Length - 3U], sizeof(Received_CRC));
  if (Rx_Buffer[Frame_Length - 1U] != 0xa5U ||
      Received_CRC != CRC_16(&Rx_Buffer[2], Frame_Length - 5U))
  {
    Discard_Stream_Prefix(1U);
    return true;
  }

  Data_Process();
  Discard_Stream_Prefix(Frame_Length);
  return true;
}

void Class_OPS::Discard_Stream_Prefix(uint16_t Length)
{
  Rx_Length -= Length;
  memmove(Rx_Buffer, &Rx_Buffer[Length], Rx_Length);
}

void Class_OPS::Data_Process()
{
  const uint8_t *Payload = &Rx_Buffer[5];
  switch (Rx_Buffer[3])
  {
    case OPS_Data_Type_Telemetry:
    {
      Struct_OPS_Telemetry_Data Data{};
      // 序号后连续排列 7 个有符号测量值，复制到对齐的局部数组后换算。
      int32_t Raw[7];
      memcpy(Raw, &Payload[2], sizeof(Raw));
      memcpy(&Data.Sequence, Payload, sizeof(Data.Sequence));
      Data.Global_X = static_cast<float>(Raw[0]) / 100.0f;
      Data.Global_Y = static_cast<float>(Raw[1]) / 100.0f;
      Data.Yaw = static_cast<float>(Raw[2]) / 1000.0f;
      Data.Velocity_X = static_cast<float>(Raw[3]) / 1000.0f;
      Data.Velocity_Y = static_cast<float>(Raw[4]) / 1000.0f;
      Data.Acceleration_X = static_cast<float>(Raw[5]) / 1000.0f;
      Data.Acceleration_Y = static_cast<float>(Raw[6]) / 1000.0f;
      // 序号前进才说明收到设备新帧；重复帧不刷新在线状态，交给存活检查判离线。
      const bool Sequence_Advanced = (Data.Sequence != Data_Telemetry.Sequence);
      Data_Telemetry = Data;
      if (Sequence_Advanced)
      {
        OPS_Status = OPS_Status_ENABLE;
      }
      break;
    }
    case OPS_Data_Type_ACK:
    {
      Struct_OPS_ACK_Data Data{};
      memcpy(&Data.Sequence, Payload, sizeof(Data.Sequence));
      Data.Command = static_cast<Enum_OPS_Command>(Payload[2]);
      Data.Status = static_cast<Enum_OPS_ACK_Status>(Payload[3]);
      memcpy(&Data.Value, &Payload[4], sizeof(Data.Value));
      Data_ACK = Data;
      break;
    }
  }
}

void Class_OPS::TIM_100ms_Alive_PeriodElapsedCallback()
{
  const uint32_t Primask = __get_PRIMASK();
  __disable_irq();
  // 设备每发送一帧遥测，Sequence 递增 1（16 位循环），用不等比较即可判断是否前进。
  // 每 100 ms 检查一次，序号一个周期未变化即判定离线。
  if (Data_Telemetry.Sequence != Last_Alive_Sequence)
  {
    Last_Alive_Sequence = Data_Telemetry.Sequence;
  }
  else
  {
    OPS_Status = OPS_Status_DISABLE;
  }
  if (Primask == 0U)
  {
    __enable_irq();
  }
}

uint8_t Class_OPS::Send_Command(Enum_OPS_Command Command, uint32_t Value)
{
  if (UART_Manage_Object == nullptr || UART_Manage_Object->UART_Handler == nullptr ||
      UART_Manage_Object->UART_Handler->hdmatx == nullptr)
  {
    return HAL_ERROR;
  }
  switch (Command)
  {
    case OPS_Command_Send_Period:
    case OPS_Command_Reboot:
    case OPS_Command_Clear_Position:
    case OPS_Command_Wheel_Diameter:
      break;
    default:
      return HAL_ERROR;
  }
  UART_HandleTypeDef *huart = UART_Manage_Object->UART_Handler;
  // DMA引用对象缓冲区，检查忙状态后才可写入下一条命令。
  if (huart->gState != HAL_UART_STATE_READY)
  {
    return HAL_BUSY;
  }
  Tx_Buffer[0] = 0xaaU;
  Tx_Buffer[1] = 0x55U;
  Tx_Buffer[2] = 0x02U;
  Tx_Buffer[3] = OPS_Data_Type_Command;
  Tx_Buffer[4] = 7U;
  memcpy(&Tx_Buffer[5], &Next_Command_Sequence, sizeof(Next_Command_Sequence));
  Tx_Buffer[7] = Command;
  memcpy(&Tx_Buffer[8], &Value, sizeof(Value));
  const uint16_t Checksum = CRC_16(&Tx_Buffer[2], 10U);
  memcpy(&Tx_Buffer[12], &Checksum, sizeof(Checksum));
  Tx_Buffer[14] = 0xa5U;

  const uint8_t Result = UART_Send_Data(huart, Tx_Buffer, sizeof(Tx_Buffer));
  if (Result == HAL_OK)
  {
    Last_Command_Sequence = Next_Command_Sequence++;
  }
  return Result;
}
