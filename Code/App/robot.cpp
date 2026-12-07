#include "robot.h"

#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "cmsis_os2.h"
#include "main.h"
#include "task.h"
#include "tim.h"

#include "crt_decare.h"
#include "crt_music.h"
#include "crt_mw_v2.h"
#include "drv_can.h"
#include "drv_uart.h"
#include "dvc_motor_servo.h"
#include "dvc_ops.h"
#include "ros_protocol.h"

#include <cmath>

osThreadId_t ArmTaskHandle;
osThreadId_t Chassis_ResolutionTaskHandle;
osThreadId_t Chassis_ControlTaskHandle;
osThreadId_t ROSTaskHandle;
osThreadId_t BootTaskHandle;
osThreadId_t GimbalTaskHandle;

osMessageQueueId_t ROS_Chassis_Command_Queue;
osMessageQueueId_t ROS_Arm_Command_Queue;
osMessageQueueId_t ROS_Gimbal_Command_Queue;
osMessageQueueId_t ROS_Receipt_Queue;

Class_Arm_Decare arm;
Class_OPS ops;
Class_Chassis_MW Chassis;
Class_Motor_Servo Gimbal_Servo;
Class_ROS_Protocol_USB ROS_Protocol;

volatile float Target_Global_X = 0.0f;
volatile float Target_Global_Y = 0.0f;
volatile float Target_Yaw = 0.0f;
volatile float Gimbal_Target_Angle = 0.0f;

namespace
{
constexpr uint32_t ROS_COMPONENT_COMMAND_QUEUE_LENGTH = 16U;
constexpr uint32_t ROS_RECEIPT_QUEUE_LENGTH = 32U;

struct Struct_ROS_Receipt
{
  Enum_ROS_Protocol_Command Command = ROS_Protocol_Command_NONE;
  uint8_t Sequence = 0U;
  bool Success = false;
};

struct Struct_Chassis_Axis_Progress
{
  Enum_ROS_Protocol_Command Command = ROS_Protocol_Command_NONE;
  uint8_t Sequence = 0U;
  uint32_t Started_At = 0U;
  uint32_t Reached_At = 0U;
  bool Active = false;
  bool In_Tolerance = false;
};

Struct_Chassis_Axis_Progress Chassis_X_Progress;
Struct_Chassis_Axis_Progress Chassis_Y_Progress;
Struct_Chassis_Axis_Progress Chassis_Yaw_Progress;

void Publish_ROS_Receipt(
    Enum_ROS_Protocol_Command Command,
    uint8_t Sequence,
    bool Success)
{
  const Struct_ROS_Receipt Receipt = {Command, Sequence, Success};
  const osStatus_t Status = osMessageQueuePut(
      ROS_Receipt_Queue, &Receipt, 0U, 0U);
  configASSERT(Status == osOK);
}

void Route_ROS_Command(const Struct_ROS_Protocol_Command &Command)
{
  osMessageQueueId_t Queue = nullptr;

  switch (Command.Command)
  {
    case ROS_Protocol_Command_START:
    case ROS_Protocol_Command_STOP:
    case ROS_Protocol_Command_MOVE_TO_GLOBAL_X:
    case ROS_Protocol_Command_MOVE_TO_GLOBAL_Y:
    case ROS_Protocol_Command_SET_TARGET_YAW:
      Queue = ROS_Chassis_Command_Queue;
      break;

    case ROS_Protocol_Command_SET_ARM:
      Queue = ROS_Arm_Command_Queue;
      break;

    case ROS_Protocol_Command_SET_GIMBAL_ANGLE:
      Queue = ROS_Gimbal_Command_Queue;
      break;

    case ROS_Protocol_Command_NONE:
    default:
      Publish_ROS_Receipt(
          Command.Command, Command.Sequence, false);
      return;
  }

  if (osMessageQueuePut(Queue, &Command, 0U, 0U) != osOK)
  {
    Publish_ROS_Receipt(Command.Command, Command.Sequence, false);
  }
}

void Finish_Chassis_Axis(
    Struct_Chassis_Axis_Progress &Axis, bool Success)
{
  if (Axis.Active)
  {
    Publish_ROS_Receipt(Axis.Command, Axis.Sequence, Success);
    Axis.Active = false;
  }
}

void Start_Chassis_Axis(
    Struct_Chassis_Axis_Progress &Axis,
    const Struct_ROS_Protocol_Command &Command,
    volatile float &Target)
{
  Finish_Chassis_Axis(Axis, false);

  Axis.Command = Command.Command;
  Axis.Sequence = Command.Sequence;
  Axis.Started_At = HAL_GetTick();
  Axis.Reached_At = 0U;
  Axis.In_Tolerance = false;
  Axis.Active = true;
  Target = Command.Float_Value;
}

void Update_Chassis_Axis(
    Struct_Chassis_Axis_Progress &Axis,
    float Target,
    float Current,
    float Tolerance,
    uint32_t Timeout,
    bool Normalize_Yaw)
{
  if (!Axis.Active)
  {
    return;
  }

  float Error = Current - Target;
  if (Normalize_Yaw)
  {
    if (Error >= 180.0f)
    {
      Error -= 360.0f;
    }
    else if (Error < -180.0f)
    {
      Error += 360.0f;
    }
  }

  const uint32_t Now = HAL_GetTick();
  if (std::fabs(Error) <= Tolerance)
  {
    if (!Axis.In_Tolerance)
    {
      Axis.In_Tolerance = true;
      Axis.Reached_At = Now;
    }
    else if (static_cast<uint32_t>(Now - Axis.Reached_At) >= 200U)
    {
      Finish_Chassis_Axis(Axis, true);
      return;
    }
  }
  else
  {
    Axis.In_Tolerance = false;
  }

  if (static_cast<uint32_t>(Now - Axis.Started_At) >= Timeout)
  {
    Finish_Chassis_Axis(Axis, false);
  }
}

void Process_Chassis_Commands(
    const Struct_OPS_Telemetry_Data &Pose)
{
  Struct_ROS_Protocol_Command Command = {};
  while (osMessageQueueGet(
             ROS_Chassis_Command_Queue, &Command, nullptr, 0U) == osOK)
  {
    if (!Command.Valid)
    {
      Publish_ROS_Receipt(Command.Command, Command.Sequence, false);
      continue;
    }

    switch (Command.Command)
    {
      case ROS_Protocol_Command_START:
      {
        Chassis.Set_Manual_Disable(false);
        Publish_ROS_Receipt(Command.Command, Command.Sequence, true);
        break;
      }
      case ROS_Protocol_Command_STOP:
      {
        Target_Global_X = Pose.Global_X;
        Target_Global_Y = Pose.Global_Y;
        Target_Yaw = Pose.Yaw;
        Finish_Chassis_Axis(Chassis_X_Progress, false);
        Finish_Chassis_Axis(Chassis_Y_Progress, false);
        Finish_Chassis_Axis(Chassis_Yaw_Progress, false);
        Publish_ROS_Receipt(Command.Command, Command.Sequence, true);
        break;
      }
      case ROS_Protocol_Command_MOVE_TO_GLOBAL_X:
      {
        Start_Chassis_Axis(
            Chassis_X_Progress, Command, Target_Global_X);
        break;
      }
      case ROS_Protocol_Command_MOVE_TO_GLOBAL_Y:
      {
        Start_Chassis_Axis(
            Chassis_Y_Progress, Command, Target_Global_Y);
        break;
      }
      case ROS_Protocol_Command_SET_TARGET_YAW:
      {
        Start_Chassis_Axis(
            Chassis_Yaw_Progress, Command, Target_Yaw);
        break;
      }
      case ROS_Protocol_Command_SET_ARM:
      case ROS_Protocol_Command_SET_GIMBAL_ANGLE:
      case ROS_Protocol_Command_NONE:
      default:
      {
        Publish_ROS_Receipt(Command.Command, Command.Sequence, false);
        break;
      }
    }
  }
}
} // namespace

static void CAN2_PD42S1_Rx_Callback(CAN_RxHeaderTypeDef &Header,
                                    uint8_t *Buffer)
{
  arm.CAN_RxCpltCallback(Header, Buffer);
}

void UART_OPS_Call_Back(uint8_t *Buffer, uint16_t Length)
{
  ops.UART_RxCpltCallback(Buffer, Length);
}

static void StartGimbalTASK(void *argument);

void Robot_Init()
{
  // 关闭中断,防止在初始化过程中发生中断
  // 请不要在初始化过程中使用中断和延时函数！

  __disable_irq();

  SYS_Timestamp.Init(&htim5);
  HAL_TIM_Base_Start(&htim5);

  ops.Init(&huart1);
  UART_Init(&huart1, UART_OPS_Call_Back, 264);
  Chassis.Init(&ops);
  Chassis.Set_Manual_Disable(true);
  CAN_Init(&hcan1, CAN_Frame_Type::Extended, nullptr);
  CAN_Init(&hcan2, CAN_Frame_Type::Extended, CAN2_PD42S1_Rx_Callback);

  ROS_Protocol.Init();

  OSTaskInit();

  // 初始化完成,开启中断
  __enable_irq();
}

/**
 * @brief 初始化机器人任务,所有持续运行的任务都在这里初始化
 */
void OSTaskInit()
{
  ROS_Chassis_Command_Queue = osMessageQueueNew(
      ROS_COMPONENT_COMMAND_QUEUE_LENGTH,
      sizeof(Struct_ROS_Protocol_Command), nullptr);
  ROS_Arm_Command_Queue = osMessageQueueNew(
      ROS_COMPONENT_COMMAND_QUEUE_LENGTH,
      sizeof(Struct_ROS_Protocol_Command), nullptr);
  ROS_Gimbal_Command_Queue = osMessageQueueNew(
      ROS_COMPONENT_COMMAND_QUEUE_LENGTH,
      sizeof(Struct_ROS_Protocol_Command), nullptr);
  ROS_Receipt_Queue = osMessageQueueNew(
      ROS_RECEIPT_QUEUE_LENGTH, sizeof(Struct_ROS_Receipt), nullptr);

  const osThreadAttr_t BootTask_attributes = {
      .name = "BootTask",
      .stack_size = 1024,
      .priority = osPriorityHigh,
  };
  BootTaskHandle = osThreadNew(StartBootTASK, NULL, &BootTask_attributes);

  const osThreadAttr_t Chassis_Resolution_attributes = {
      .name = "Chassis_ResolutionTask",
      .stack_size = 1536,
      .priority = osPriorityAboveNormal1,
  };
  Chassis_ResolutionTaskHandle = osThreadNew(
      StartChassis_ResolutionTASK, NULL, &Chassis_Resolution_attributes);

  const osThreadAttr_t Chassis_Control_attributes = {
      .name = "Chassis_ControlTask",
      .stack_size = 1024,
      .priority = osPriorityAboveNormal,
  };
  Chassis_ControlTaskHandle = osThreadNew(
      StartChassis_ControlTASK, NULL, &Chassis_Control_attributes);

  const osThreadAttr_t ROS_attributes = {
      .name = "ROSTask",
      .stack_size = 2048,
      .priority = osPriorityNormal,
  };
  ROSTaskHandle = osThreadNew(StartROSTASK, NULL, &ROS_attributes);

  const osThreadAttr_t ArmTask_attributes = {
      .name = "ArmTask",
      .stack_size = 1024,
      .priority = osPriorityNormal,
  };
  ArmTaskHandle = osThreadNew(StartARMTASK, NULL, &ArmTask_attributes);

  const osThreadAttr_t Gimbal_attributes = {
      .name = "GimbalTask",
      .stack_size = 512,
      .priority = osPriorityLow,
  };
  GimbalTaskHandle = osThreadNew(StartGimbalTASK, NULL, &Gimbal_attributes);

  configASSERT(ROS_Chassis_Command_Queue != nullptr);
  configASSERT(ROS_Arm_Command_Queue != nullptr);
  configASSERT(ROS_Gimbal_Command_Queue != nullptr);
  configASSERT(ROS_Receipt_Queue != nullptr);
  configASSERT(BootTaskHandle != nullptr);
  configASSERT(Chassis_ResolutionTaskHandle != nullptr);
  configASSERT(Chassis_ControlTaskHandle != nullptr);
  configASSERT(ROSTaskHandle != nullptr);
  configASSERT(ArmTaskHandle != nullptr);
  configASSERT(GimbalTaskHandle != nullptr);
  configASSERT(xPortGetFreeHeapSize() >= 2048U);
}

/**
 * @brief 开机任务：开机音乐 3 s → 清零点位 → 等 ACK → 重锁目标航向 → 放开底盘 → 挂起
 * @note 只跑一次。等待 ACK 不设超时：收不到就一直等，底盘保持失能，任务不会挂起。
 *       清零点位后重新锁定目标航向，避免底盘一使能就转回清零前的朝向。
 */
void StartBootTASK(void *argument)
{
  Chariot_Music.Play_Startup();
  HAL_Delay(1877U);

  while (ops.Clear_Position() != HAL_OK)
  {
    HAL_Delay(1U);
  }
  for (;;)
  {
    const Struct_OPS_ACK_Data Ack = ops.Get_ACK_Data();
    if (Ack.Command == OPS_Command_Clear_Position &&
        Ack.Status == OPS_ACK_Status_OK)
    {
      break;
    }
    HAL_Delay(1U);
  }

  HAL_Delay(20U);
  Target_Yaw = ops.Get_Angle_Yaw();
  Chassis.Set_Manual_Disable(false);

  for (;;)
  {
    osThreadSuspend(osThreadGetId());
  }
}

void StartARMTASK(void *argument)
{
  arm.Init();

  Struct_ROS_Protocol_Command Command = {};
  uint32_t Started_At[3] = {};
  uint32_t Reached_At[3] = {};
  bool Joint_Done[3] = {};
  bool Joint_In_Tolerance[3] = {};
  bool Success = true;
  bool Active = false;
  uint8_t Active_Sequence = 0U;

  for (;;)
  {
    while (osMessageQueueGet(
               ROS_Arm_Command_Queue, &Command, nullptr, 0U) == osOK)
    {
      if (!Command.Valid || Active)
      {
        Publish_ROS_Receipt(
            ROS_Protocol_Command_SET_ARM, Command.Sequence, false);
        continue;
      }

      const uint32_t Now = HAL_GetTick();
      Active = true;
      Active_Sequence = Command.Sequence;
      Success = true;

      for (uint8_t Index = 0U; Index < 3U; Index++)
      {
        Started_At[Index] = Now;
        Reached_At[Index] = 0U;
        Joint_Done[Index] = false;
        Joint_In_Tolerance[Index] = false;
      }

      arm.Set_Pose(
          static_cast<int>(Command.Joint5_Encoder),
          static_cast<int>(Command.Joint6_Encoder),
          static_cast<int>(Command.Joint7_Encoder),
          Command.Gripper == 0U ? Open : Closed);
    }

    arm.Process_Position_Query();

    if (Active)
    {
      const uint32_t Now = HAL_GetTick();
      bool All_Done = true;

      for (uint8_t Index = 0U; Index < 3U; Index++)
      {
        if (Joint_Done[Index])
        {
          continue;
        }

        All_Done = false;

        if (static_cast<uint32_t>(Now - Started_At[Index]) >= 10000U)
        {
          arm.Brake_Joint(Index);
          Joint_Done[Index] = true;
          Success = false;
          continue;
        }

        if (arm.Get_Joint_Position_Reached(Index))
        {
          if (!Joint_In_Tolerance[Index])
          {
            Joint_In_Tolerance[Index] = true;
            Reached_At[Index] = Now;
          }
          else if (static_cast<uint32_t>(Now - Reached_At[Index]) >= 200U)
          {
            Joint_Done[Index] = true;
          }
        }
        else
        {
          Joint_In_Tolerance[Index] = false;
        }
      }

      for (bool Done : Joint_Done)
      {
        All_Done = All_Done && Done;
      }

      if (All_Done)
      {
        Publish_ROS_Receipt(
            ROS_Protocol_Command_SET_ARM, Active_Sequence, Success);
        Active = false;
      }
    }

    osDelay(2U);
  }
}

void StartChassis_ControlTASK(void *argument)
{
  for (;;)
  {
    Chassis.Control_Wheel();
  }
}

void StartChassis_ResolutionTASK(void *argument)
{
  uint8_t Alive_Divider = 0U;

  for (;;)
  {
    const Struct_OPS_Telemetry_Data Pose = ops.Get_Telemetry_Data();
    Process_Chassis_Commands(Pose);

    Update_Chassis_Axis(
        Chassis_X_Progress, Target_Global_X, Pose.Global_X,
        5.0f, 20000U, false);
    Update_Chassis_Axis(
        Chassis_Y_Progress, Target_Global_Y, Pose.Global_Y,
        5.0f, 20000U, false);
    Update_Chassis_Axis(
        Chassis_Yaw_Progress, Target_Yaw, Pose.Yaw,
        0.5f, 10000U, true);

    Chassis.Set_Target_Global_X(Target_Global_X);
    Chassis.Set_Target_Global_Y(Target_Global_Y);
    Chassis.Set_Target_Angle(Target_Yaw);
    Chassis.TIM_6ms_Resolution_PeriodElapsedCallback();

    if (++Alive_Divider >= 2U)
    {
      Alive_Divider = 0U;
      ops.TIM_12ms_Alive_PeriodElapsedCallback();
    }

    Chassis.Update_Send_State();
    osDelay(6U);
  }
}

void StartROSTASK(void *argument)
{
  for (;;)
  {
    ROS_Protocol.Process();

    Struct_ROS_Protocol_Command Command = {};
    while (ROS_Protocol.Get_Command(Command))
    {
      Route_ROS_Command(Command);
    }

    Struct_ROS_Receipt Receipt = {};
    while (osMessageQueueGet(
               ROS_Receipt_Queue, &Receipt, nullptr, 0U) == osOK)
    {
      ROS_Protocol.Send_Done(
          Receipt.Command, Receipt.Sequence, Receipt.Success);
    }

    osDelay(2U);
  }
}

static void StartGimbalTASK(void *argument)
{
  Gimbal_Servo.Init(&htim1, TIM_CHANNEL_2, 0.0f, 360.0f, 1000000U);

  Struct_ROS_Protocol_Command Command = {};
  bool Active = false;
  uint8_t Active_Sequence = 0U;
  uint32_t Started_At = 0U;

  for (;;)
  {
    while (osMessageQueueGet(
               ROS_Gimbal_Command_Queue, &Command, nullptr, 0U) == osOK)
    {
      if (!Command.Valid)
      {
        Publish_ROS_Receipt(
            ROS_Protocol_Command_SET_GIMBAL_ANGLE,
            Command.Sequence,
            false);
        continue;
      }

      if (Active)
      {
        Publish_ROS_Receipt(
            ROS_Protocol_Command_SET_GIMBAL_ANGLE,
            Active_Sequence,
            false);
      }

      Active = true;
      Active_Sequence = Command.Sequence;
      Started_At = HAL_GetTick();
      Gimbal_Target_Angle = Command.Float_Value;
      Gimbal_Servo.Set_Target_Angle(Gimbal_Target_Angle);
    }

    if (Active &&
        static_cast<uint32_t>(HAL_GetTick() - Started_At) >=
            ROS_GIMBAL_DONE_DELAY_MS)
    {
      Publish_ROS_Receipt(
          ROS_Protocol_Command_SET_GIMBAL_ANGLE,
          Active_Sequence,
          true);
      Active = false;
    }

    Gimbal_Servo.Set_Target_Angle(Gimbal_Target_Angle);
    osDelay(50U);
  }
}
