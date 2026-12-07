/**
 * @file ros_protocol.h
 * @brief 树莓派与 F407 之间的 USB CDC 控制协议。
 */

#ifndef ROS_PROTOCOL_H
#define ROS_PROTOCOL_H

#include "drv_usb.h"

#include <stdint.h>

#define ROS_PROTOCOL_FRAME_HEADER_0 0xAAU
#define ROS_PROTOCOL_FRAME_HEADER_1 0x55U
#define ROS_PROTOCOL_FRAME_OVERHEAD 8U
#define ROS_PROTOCOL_MAX_DATA_LENGTH 255U
#define ROS_PROTOCOL_MAX_FRAME_LENGTH \
  (ROS_PROTOCOL_MAX_DATA_LENGTH + ROS_PROTOCOL_FRAME_OVERHEAD)
#define ROS_PROTOCOL_RX_PACKET_QUEUE_SIZE 16U
#define ROS_PROTOCOL_TX_FRAME_QUEUE_SIZE 16U
#define ROS_PROTOCOL_COMMAND_QUEUE_SIZE 16U
#define ROS_GIMBAL_DONE_DELAY_MS 4000U

enum Enum_ROS_Protocol_Command : uint8_t
{
  ROS_Protocol_Command_NONE = 0x00U,
  ROS_Protocol_Command_STOP = 0x02U,
  ROS_Protocol_Command_START = 0x04U,
  ROS_Protocol_Command_SET_ARM = 0x07U,
  ROS_Protocol_Command_SET_GIMBAL_ANGLE = 0x0AU,
  ROS_Protocol_Command_MOVE_TO_GLOBAL_X = 0x0EU,
  ROS_Protocol_Command_MOVE_TO_GLOBAL_Y = 0x0FU,
  ROS_Protocol_Command_SET_TARGET_YAW = 0x10U,
};

struct Struct_ROS_Protocol_Command
{
  Enum_ROS_Protocol_Command Command = ROS_Protocol_Command_NONE;
  uint8_t Sequence = 0U;
  float Float_Value = 0.0f;
  int32_t Joint5_Encoder = 0;
  int32_t Joint6_Encoder = 0;
  int32_t Joint7_Encoder = 0;
  uint8_t Gripper = 0U;
  bool Valid = false;
};

struct Struct_ROS_Protocol_Statistics
{
  uint32_t Valid_Frame_Count = 0U;
  uint32_t CRC_Error_Count = 0U;
  uint32_t Format_Error_Count = 0U;
  uint32_t Rx_Overflow_Count = 0U;
  uint32_t Tx_Overflow_Count = 0U;
  uint32_t Command_Overflow_Count = 0U;
};

class Class_ROS_Protocol_USB
{
public:
  // Register the FS CDC receive hook. USB reception is copied into a fixed queue.
  void Init();

  // Drain received packets, dispatch commands, expire partial frames and send replies.
  void Process();

  // Read decoded commands after Process(). Returns false when the queue is empty.
  bool Get_Command(Struct_ROS_Protocol_Command &Command);

  // Enqueue the terminal response for a recognized request command.
  bool Send_Done(Enum_ROS_Protocol_Command Command,
                 uint8_t Sequence,
                 bool Success);

  Struct_ROS_Protocol_Statistics Get_Statistics() const;

private:
  struct Struct_ROS_Rx_Packet
  {
    uint8_t Data[CDC_DATA_FS_MAX_PACKET_SIZE] = {};
    uint16_t Length = 0U;
    uint32_t Timestamp = 0U;
  };

  struct Struct_ROS_Tx_Frame
  {
    uint8_t Data[ROS_PROTOCOL_FRAME_OVERHEAD + 2U] = {};
  };

  static Class_ROS_Protocol_USB *Active_Instance;
  static void USB_Rx_Adapter(uint8_t *Rx_Data, uint16_t Length);
  void USB_RxCpltCallback(uint8_t *Rx_Data, uint16_t Length);

  Struct_ROS_Rx_Packet Rx_Packet_Queue[ROS_PROTOCOL_RX_PACKET_QUEUE_SIZE] = {};
  volatile uint8_t Rx_Head = 0U;
  volatile uint8_t Rx_Tail = 0U;
  volatile uint32_t Rx_Overflow_Count = 0U;

  Struct_ROS_Protocol_Command
      Command_Queue[ROS_PROTOCOL_COMMAND_QUEUE_SIZE] = {};
  uint8_t Command_Head = 0U;
  uint8_t Command_Tail = 0U;
  uint32_t Command_Overflow_Count = 0U;

  uint8_t Rx_Frame_Buffer[ROS_PROTOCOL_MAX_FRAME_LENGTH] = {};
  uint16_t Rx_Frame_Length = 0U;
  uint32_t Rx_Last_Byte_Timestamp = 0U;
  bool Rx_Last_Byte_Timestamp_Valid = false;

  Struct_ROS_Tx_Frame Tx_Frame_Queue[ROS_PROTOCOL_TX_FRAME_QUEUE_SIZE] = {};
  uint8_t Tx_Head = 0U;
  uint8_t Tx_Tail = 0U;
  uint32_t Tx_Overflow_Count = 0U;

  Struct_ROS_Protocol_Statistics Statistics = {};

  bool Enqueue_Command(const Struct_ROS_Protocol_Command &Command);
  void Process_Rx_Packets();
  void Process_Rx_Byte(uint8_t Byte, uint32_t Timestamp);
  void Process_Rx_Frame_Buffer();
  void Process_Interbyte_Timeout(uint32_t Timestamp);
  void Dispatch_Frame(uint8_t Command, const uint8_t *Data, uint8_t Length);
  void Dispatch_Invalid_Command(uint8_t Command, uint8_t Sequence);
  void Remove_Leading_Bytes(uint16_t Length);
  void Service_Tx();

  static bool Is_Request_Command(uint8_t Command);
  static bool Decode_Float32_LE(const uint8_t *Data, float &Value);
  static int32_t Decode_Int32_LE(const uint8_t *Data);
  static uint16_t Calculate_CRC16_Modbus(const uint8_t *Data,
                                         uint16_t Length);
};

#endif
