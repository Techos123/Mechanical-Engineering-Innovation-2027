/**
 * @file ros_protocol.cpp
 * @brief 树莓派与 F407 之间的 USB CDC 控制协议实现。
 */

#include "ros_protocol.h"

#include <cmath>
#include <cstring>

namespace
{
constexpr uint32_t ROS_PROTOCOL_INTERBYTE_TIMEOUT_MS = 20U;
constexpr uint8_t ROS_PROTOCOL_DONE_DATA_LENGTH = 2U;
constexpr uint16_t ROS_PROTOCOL_DONE_FRAME_LENGTH = 10U;

constexpr int32_t ROS_JOINT5_ENCODER_MIN = 12784;
constexpr int32_t ROS_JOINT5_ENCODER_MAX = 104919;
constexpr int32_t ROS_JOINT6_ENCODER_MIN = -6844;
constexpr int32_t ROS_JOINT6_ENCODER_MAX = 154014;
constexpr int32_t ROS_JOINT7_ENCODER_MIN = -159124;
constexpr int32_t ROS_JOINT7_ENCODER_MAX = 108188;
} // namespace

Class_ROS_Protocol_USB *Class_ROS_Protocol_USB::Active_Instance = nullptr;

static_assert(sizeof(float) == 4U,
              "ROS protocol requires IEEE-754 float32");

void Class_ROS_Protocol_USB::Init()
{
  Rx_Head = 0U;
  Rx_Tail = 0U;
  Rx_Overflow_Count = 0U;
  Command_Head = 0U;
  Command_Tail = 0U;
  Command_Overflow_Count = 0U;
  Rx_Frame_Length = 0U;
  Rx_Last_Byte_Timestamp_Valid = false;
  Tx_Head = 0U;
  Tx_Tail = 0U;
  Tx_Overflow_Count = 0U;
  Statistics = {};

  Active_Instance = this;
  USB_Init(USB_Rx_Adapter);
}

bool Class_ROS_Protocol_USB::Enqueue_Command(
    const Struct_ROS_Protocol_Command &Command)
{
  const uint8_t next_head = static_cast<uint8_t>(
      (Command_Head + 1U) % ROS_PROTOCOL_COMMAND_QUEUE_SIZE);
  if (next_head == Command_Tail)
  {
    Command_Overflow_Count++;
    Send_Done(Command.Command, Command.Sequence, false);
    return false;
  }

  Command_Queue[Command_Head] = Command;
  Command_Head = next_head;
  return true;
}

bool Class_ROS_Protocol_USB::Get_Command(
    Struct_ROS_Protocol_Command &Command)
{
  if (Command_Tail == Command_Head)
  {
    return false;
  }

  Command = Command_Queue[Command_Tail];
  Command_Tail = static_cast<uint8_t>(
      (Command_Tail + 1U) % ROS_PROTOCOL_COMMAND_QUEUE_SIZE);
  return true;
}

void Class_ROS_Protocol_USB::USB_Rx_Adapter(
    uint8_t *Rx_Data, uint16_t Length)
{
  Active_Instance->USB_RxCpltCallback(Rx_Data, Length);
}

void Class_ROS_Protocol_USB::USB_RxCpltCallback(
    uint8_t *Rx_Data, uint16_t Length)
{
  const uint8_t next_head = static_cast<uint8_t>(
      (Rx_Head + 1U) % ROS_PROTOCOL_RX_PACKET_QUEUE_SIZE);
  if (next_head == Rx_Tail)
  {
    Rx_Overflow_Count++;
    return;
  }

  Struct_ROS_Rx_Packet &packet = Rx_Packet_Queue[Rx_Head];
  memcpy(packet.Data, Rx_Data, Length);
  packet.Length = Length;
  packet.Timestamp = HAL_GetTick();
  Rx_Head = next_head;
}

void Class_ROS_Protocol_USB::Process()
{
  Process_Rx_Packets();
  Process_Interbyte_Timeout(HAL_GetTick());
  Service_Tx();

  Statistics.Rx_Overflow_Count = Rx_Overflow_Count;
  Statistics.Tx_Overflow_Count = Tx_Overflow_Count;
}

void Class_ROS_Protocol_USB::Process_Rx_Packets()
{
  uint8_t tail = Rx_Tail;
  while (tail != Rx_Head)
  {
    const Struct_ROS_Rx_Packet &packet = Rx_Packet_Queue[tail];
    Process_Interbyte_Timeout(packet.Timestamp);

    for (uint16_t i = 0U; i < packet.Length; i++)
    {
      Process_Rx_Byte(packet.Data[i], packet.Timestamp);
    }

    tail = static_cast<uint8_t>(
        (tail + 1U) % ROS_PROTOCOL_RX_PACKET_QUEUE_SIZE);
    Rx_Tail = tail;
  }
}

void Class_ROS_Protocol_USB::Process_Rx_Byte(
    uint8_t Byte, uint32_t Timestamp)
{
  Process_Interbyte_Timeout(Timestamp);
  Rx_Frame_Buffer[Rx_Frame_Length++] = Byte;
  Rx_Last_Byte_Timestamp = Timestamp;
  Rx_Last_Byte_Timestamp_Valid = true;
  Process_Rx_Frame_Buffer();
}

void Class_ROS_Protocol_USB::Process_Interbyte_Timeout(uint32_t Timestamp)
{
  if (Rx_Frame_Length == 0U || !Rx_Last_Byte_Timestamp_Valid ||
      static_cast<uint32_t>(Timestamp - Rx_Last_Byte_Timestamp) <=
          ROS_PROTOCOL_INTERBYTE_TIMEOUT_MS)
  {
    return;
  }

  if (Rx_Frame_Length >= 5U &&
      Rx_Frame_Buffer[0] == ROS_PROTOCOL_FRAME_HEADER_0 &&
      Rx_Frame_Buffer[1] == ROS_PROTOCOL_FRAME_HEADER_1 &&
      Rx_Frame_Buffer[3] > 0U &&
      Is_Request_Command(Rx_Frame_Buffer[2]))
  {
    Dispatch_Invalid_Command(Rx_Frame_Buffer[2], Rx_Frame_Buffer[4]);
  }

  Statistics.Format_Error_Count++;
  Rx_Frame_Length = 0U;
  Rx_Last_Byte_Timestamp_Valid = false;
}

void Class_ROS_Protocol_USB::Process_Rx_Frame_Buffer()
{
  while (true)
  {
    if (Rx_Frame_Length < 2U)
    {
      if (Rx_Frame_Length == 1U &&
          Rx_Frame_Buffer[0] != ROS_PROTOCOL_FRAME_HEADER_0)
      {
        Rx_Frame_Length = 0U;
      }
      return;
    }

    uint16_t header_position = 0U;
    while (header_position + 1U < Rx_Frame_Length &&
           (Rx_Frame_Buffer[header_position] != ROS_PROTOCOL_FRAME_HEADER_0 ||
            Rx_Frame_Buffer[header_position + 1U] !=
                ROS_PROTOCOL_FRAME_HEADER_1))
    {
      header_position++;
    }

    if (header_position + 1U >= Rx_Frame_Length)
    {
      const bool keep_header_start =
          Rx_Frame_Buffer[Rx_Frame_Length - 1U] ==
          ROS_PROTOCOL_FRAME_HEADER_0;
      Rx_Frame_Length = keep_header_start ? 1U : 0U;
      if (keep_header_start)
      {
        Rx_Frame_Buffer[0] = ROS_PROTOCOL_FRAME_HEADER_0;
      }
      return;
    }

    if (header_position > 0U)
    {
      Remove_Leading_Bytes(header_position);
    }

    if (Rx_Frame_Length < 4U)
    {
      return;
    }

    const uint8_t data_length = Rx_Frame_Buffer[3];
    const uint16_t frame_length = static_cast<uint16_t>(data_length) +
                                  ROS_PROTOCOL_FRAME_OVERHEAD;
    if (Rx_Frame_Length < frame_length)
    {
      return;
    }

    const uint16_t calculated_crc = Calculate_CRC16_Modbus(
        Rx_Frame_Buffer + 2U, static_cast<uint16_t>(data_length) + 2U);
    const uint16_t received_crc =
        static_cast<uint16_t>(Rx_Frame_Buffer[4U + data_length]) |
        (static_cast<uint16_t>(Rx_Frame_Buffer[5U + data_length]) << 8U);

    if (calculated_crc != received_crc)
    {
      Statistics.CRC_Error_Count++;
      if (data_length > 0U && Is_Request_Command(Rx_Frame_Buffer[2]))
      {
        Dispatch_Invalid_Command(Rx_Frame_Buffer[2], Rx_Frame_Buffer[4]);
      }
      Remove_Leading_Bytes(1U);
      continue;
    }

    if (Rx_Frame_Buffer[6U + data_length] != 0x0DU ||
        Rx_Frame_Buffer[7U + data_length] != 0x0AU)
    {
      Statistics.Format_Error_Count++;
      if (data_length > 0U && Is_Request_Command(Rx_Frame_Buffer[2]))
      {
        Dispatch_Invalid_Command(Rx_Frame_Buffer[2], Rx_Frame_Buffer[4]);
      }
      Remove_Leading_Bytes(1U);
      continue;
    }

    Dispatch_Frame(Rx_Frame_Buffer[2], Rx_Frame_Buffer + 4U, data_length);
    Remove_Leading_Bytes(frame_length);
  }
}

void Class_ROS_Protocol_USB::Dispatch_Frame(
    uint8_t Command, const uint8_t *Data, uint8_t Length)
{
  if (!Is_Request_Command(Command))
  {
    Statistics.Format_Error_Count++;
    return;
  }

  if (Length == 0U)
  {
    Statistics.Format_Error_Count++;
    return;
  }

  Struct_ROS_Protocol_Command decoded = {};
  decoded.Command = static_cast<Enum_ROS_Protocol_Command>(Command);
  decoded.Sequence = Data[0];

  switch (decoded.Command)
  {
    case ROS_Protocol_Command_STOP:
    case ROS_Protocol_Command_START:
    {
      if (Length != 1U)
      {
        Statistics.Format_Error_Count++;
        Dispatch_Invalid_Command(Command, decoded.Sequence);
        return;
      }
      break;
    }
    case ROS_Protocol_Command_SET_ARM:
    {
      if (Length != 14U)
      {
        Statistics.Format_Error_Count++;
        Dispatch_Invalid_Command(Command, decoded.Sequence);
        return;
      }

      decoded.Joint5_Encoder = Decode_Int32_LE(Data + 1U);
      decoded.Joint6_Encoder = Decode_Int32_LE(Data + 5U);
      decoded.Joint7_Encoder = Decode_Int32_LE(Data + 9U);
      decoded.Gripper = Data[13];

      if (decoded.Joint5_Encoder < ROS_JOINT5_ENCODER_MIN ||
          decoded.Joint5_Encoder > ROS_JOINT5_ENCODER_MAX ||
          decoded.Joint6_Encoder < ROS_JOINT6_ENCODER_MIN ||
          decoded.Joint6_Encoder > ROS_JOINT6_ENCODER_MAX ||
          decoded.Joint7_Encoder < ROS_JOINT7_ENCODER_MIN ||
          decoded.Joint7_Encoder > ROS_JOINT7_ENCODER_MAX ||
          decoded.Gripper > 1U)
      {
        Statistics.Format_Error_Count++;
        Dispatch_Invalid_Command(Command, decoded.Sequence);
        return;
      }
      break;
    }
    case ROS_Protocol_Command_SET_GIMBAL_ANGLE:
    case ROS_Protocol_Command_MOVE_TO_GLOBAL_X:
    case ROS_Protocol_Command_MOVE_TO_GLOBAL_Y:
    case ROS_Protocol_Command_SET_TARGET_YAW:
    {
      if (Length != 5U || !Decode_Float32_LE(Data + 1U, decoded.Float_Value))
      {
        Statistics.Format_Error_Count++;
        Dispatch_Invalid_Command(Command, decoded.Sequence);
        return;
      }

      if (decoded.Command == ROS_Protocol_Command_SET_TARGET_YAW &&
          (decoded.Float_Value < -180.0f || decoded.Float_Value >= 180.0f))
      {
        Statistics.Format_Error_Count++;
        Dispatch_Invalid_Command(Command, decoded.Sequence);
        return;
      }
      break;
    }
    case ROS_Protocol_Command_NONE:
    default:
    {
      Statistics.Format_Error_Count++;
      return;
    }
  }

  decoded.Valid = true;
  Statistics.Valid_Frame_Count++;
  Enqueue_Command(decoded);
}

void Class_ROS_Protocol_USB::Dispatch_Invalid_Command(
    uint8_t Command, uint8_t Sequence)
{
  Struct_ROS_Protocol_Command decoded = {};
  decoded.Command = static_cast<Enum_ROS_Protocol_Command>(Command);
  decoded.Sequence = Sequence;
  decoded.Valid = false;
  Enqueue_Command(decoded);
}

bool Class_ROS_Protocol_USB::Send_Done(
    Enum_ROS_Protocol_Command Command, uint8_t Sequence, bool Success)
{
  const uint8_t next_head = static_cast<uint8_t>(
      (Tx_Head + 1U) % ROS_PROTOCOL_TX_FRAME_QUEUE_SIZE);
  if (next_head == Tx_Tail)
  {
    Tx_Overflow_Count++;
    return false;
  }

  Struct_ROS_Tx_Frame &frame = Tx_Frame_Queue[Tx_Head];
  frame.Data[0] = ROS_PROTOCOL_FRAME_HEADER_0;
  frame.Data[1] = ROS_PROTOCOL_FRAME_HEADER_1;
  frame.Data[2] = static_cast<uint8_t>(Command) | 0x80U;
  frame.Data[3] = ROS_PROTOCOL_DONE_DATA_LENGTH;
  frame.Data[4] = Sequence;
  frame.Data[5] = Success ? 1U : 0U;

  const uint16_t crc = Calculate_CRC16_Modbus(frame.Data + 2U, 4U);
  frame.Data[6] = static_cast<uint8_t>(crc & 0xFFU);
  frame.Data[7] = static_cast<uint8_t>(crc >> 8U);
  frame.Data[8] = 0x0DU;
  frame.Data[9] = 0x0AU;
  Tx_Head = next_head;
  return true;
}

void Class_ROS_Protocol_USB::Service_Tx()
{
  while (Tx_Tail != Tx_Head)
  {
    Struct_ROS_Tx_Frame &frame = Tx_Frame_Queue[Tx_Tail];
    const uint8_t status = USB_Transmit_Data(
        frame.Data, ROS_PROTOCOL_DONE_FRAME_LENGTH);
    if (status == USBD_BUSY)
    {
      return;
    }

    Tx_Tail = static_cast<uint8_t>(
        (Tx_Tail + 1U) % ROS_PROTOCOL_TX_FRAME_QUEUE_SIZE);
  }
}

bool Class_ROS_Protocol_USB::Is_Request_Command(uint8_t Command)
{
  switch (Command)
  {
    case ROS_Protocol_Command_STOP:
    case ROS_Protocol_Command_START:
    case ROS_Protocol_Command_SET_ARM:
    case ROS_Protocol_Command_SET_GIMBAL_ANGLE:
    case ROS_Protocol_Command_MOVE_TO_GLOBAL_X:
    case ROS_Protocol_Command_MOVE_TO_GLOBAL_Y:
    case ROS_Protocol_Command_SET_TARGET_YAW:
      return true;
    default:
      return false;
  }
}

bool Class_ROS_Protocol_USB::Decode_Float32_LE(
    const uint8_t *Data, float &Value)
{
  const uint32_t raw_value =
      static_cast<uint32_t>(Data[0]) |
      (static_cast<uint32_t>(Data[1]) << 8U) |
      (static_cast<uint32_t>(Data[2]) << 16U) |
      (static_cast<uint32_t>(Data[3]) << 24U);
  memcpy(&Value, &raw_value, sizeof(Value));
  return std::isfinite(Value);
}

int32_t Class_ROS_Protocol_USB::Decode_Int32_LE(const uint8_t *Data)
{
  const uint32_t raw_value =
      static_cast<uint32_t>(Data[0]) |
      (static_cast<uint32_t>(Data[1]) << 8U) |
      (static_cast<uint32_t>(Data[2]) << 16U) |
      (static_cast<uint32_t>(Data[3]) << 24U);
  int32_t value = 0;
  memcpy(&value, &raw_value, sizeof(value));
  return value;
}

uint16_t Class_ROS_Protocol_USB::Calculate_CRC16_Modbus(
    const uint8_t *Data, uint16_t Length)
{
  uint16_t crc = 0xFFFFU;
  for (uint16_t i = 0U; i < Length; i++)
  {
    crc ^= Data[i];
    for (uint8_t bit = 0U; bit < 8U; bit++)
    {
      crc = (crc & 1U) != 0U
                ? static_cast<uint16_t>((crc >> 1U) ^ 0xA001U)
                : static_cast<uint16_t>(crc >> 1U);
    }
  }
  return crc;
}

void Class_ROS_Protocol_USB::Remove_Leading_Bytes(uint16_t Length)
{
  if (Length >= Rx_Frame_Length)
  {
    Rx_Frame_Length = 0U;
    return;
  }

  const uint16_t remaining_length =
      static_cast<uint16_t>(Rx_Frame_Length - Length);
  memmove(Rx_Frame_Buffer, Rx_Frame_Buffer + Length, remaining_length);
  Rx_Frame_Length = remaining_length;
}

Struct_ROS_Protocol_Statistics
Class_ROS_Protocol_USB::Get_Statistics() const
{
  Struct_ROS_Protocol_Statistics result = Statistics;
  result.Rx_Overflow_Count = Rx_Overflow_Count;
  result.Tx_Overflow_Count = Tx_Overflow_Count;
  result.Command_Overflow_Count = Command_Overflow_Count;
  return result;
}
