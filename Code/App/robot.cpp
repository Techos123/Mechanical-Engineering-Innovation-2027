#include "robot.h"

#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "main.h"
#include "task.h"

#include "crt_decare.h"
#include "crt_mw_v2.h"
#include "drv_can.h"
#include "drv_uart.h"
#include "dvc_ops.h"
#include "dvc_synex.h"

osThreadId_t Chassis_ResolutionTaskHandle;
osThreadId_t Chassis_ControlTaskHandle;
osThreadId_t SynexHandle;

Class_OPS ops;
Class_Chassis_MW Chassis;
Class_Serialplot Synex;

float Target_Global_X = 0.0f;
float Now_Global_X = 0.0f;
float Target_Global_Y = 0.0f;
float Now_Global_Y = 0.0f;
float Target_Yaw = 0.0f;
float Now_Yaw = 0.0f;

float kp = 0.0f;
float ki = 0.0f;
float kd = 0.0f;

// static void CAN2_PD42S1_Rx_Callback(CAN_RxHeaderTypeDef &Header,
//                                     uint8_t *Buffer)
// {
//   arm.CAN_RxCpltCallback(Header, Buffer);
// }

// int jiont1 = 0;
// int jiont2 = 0;
// int jiont3 = 0;

Enum_Gripper_State gripper_state = Closed;

static char Variable_Assignment_List[][SERIALPLOT_RX_VARIABLE_ASSIGNMENT_MAX_LENGTH] = {
    // 关节目标位置，单位编码器计数（每转 51200 计数）
    "X",
    "Y",
    "Yaw",
    "kp",
    "ki",
    "kd",
    "iom",
    "om",
    "stop",
    "ap",
    "ai",
    "ad",
    "aiom",
    "aom"

};

void UART_Synex_Call_Back(uint8_t *Buffer, uint16_t Length)
{
  Synex.UART_RxCpltCallback(Buffer, Length);
  switch (Synex.Get_Variable_Index())
  {
    case (0):
    {
      Target_Global_X = Synex.Get_Variable_Value();
      break;
    }
    case (1):
    {
      Target_Global_Y = Synex.Get_Variable_Value();
      break;
    }
    case (2):
    {
      Target_Yaw = Synex.Get_Variable_Value();
      break;
    }
    case (3):
    {
      kp = Synex.Get_Variable_Value();
      Chassis.Set_XY_K_P(kp);
      break;
    }
    case (4):
    {
      ki = Synex.Get_Variable_Value();
      Chassis.Set_XY_K_I(ki);
      break;
    }
    case (5):
    {
      kd = Synex.Get_Variable_Value();
      Chassis.Set_XY_K_D(kd);
      break;
    }
    case (6):
    {
      Chassis.Set_XY_I_Out_Max(Synex.Get_Variable_Value());
      break;
    }
    case (7):
    {
      Chassis.Set_XY_Out_Max(Synex.Get_Variable_Value());
      break;
    }
    case (8):
    {
      Chassis.Set_Chassis_Control_Type(Chassis_Control_Type_DISABLE);
      break;
    }
    case (9):
    {
      kp = ;
      Chassis.Set_XY_K_P(Synex.Get_Variable_Value());
      break;
    }
    case (4):
    {
      ki = Synex.Get_Variable_Value();
      Chassis.Set_XY_K_I(ki);
      break;
    }
    case (5):
    {
      kd = Synex.Get_Variable_Value();
      Chassis.Set_XY_K_D(kd);
      break;
    }
    case (6):
    {
      Chassis.Set_XY_I_Out_Max(Synex.Get_Variable_Value());
      break;
    }
    case (7):
    {
      Chassis.Set_XY_Out_Max(Synex.Get_Variable_Value());
      break;
    }

    default:
      break;
  }
}

void UART_OPS_Call_Back(uint8_t *Buffer, uint16_t Length)
{
  ops.UART_RxCpltCallback(Buffer, Length);
}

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
  CAN_Init(&hcan1, CAN_Frame_Type::Extended, nullptr);

  // CAN_Init(&hcan2, CAN_Frame_Type::Extended, CAN2_PD42S1_Rx_Callback);

  Synex.Init(&huart6, Serialplot_Checksum_8_ENABLE, 14, (char **)Variable_Assignment_List, Serialplot_Data_Type_INT32);
  UART_Init(&huart6, UART_Synex_Call_Back, 512);

  OSTaskInit(); // 创建基础任务

  // 初始化完成,开启中断
  __enable_irq();
}

/**
 * @brief 初始化机器人任务,所有持续运行的任务都在这里初始化
 *
 */
void OSTaskInit()
{
  // const osThreadAttr_t ArmTask_attributes = {

  //     .name = "ArmTask",
  //     .stack_size = 1024 * 4,
  //     .priority = osPriorityAboveNormal,
  // };
  // ArmTaskHandle = osThreadNew(StartARMTASK, NULL, &ArmTask_attributes);

  const osThreadAttr_t Chassis_Resolution_attributes = {
      .name = "Chassis_ResolutionTask",
      .stack_size = 1024 * 4,
      .priority = osPriorityAboveNormal,
  };
  Chassis_ResolutionTaskHandle = osThreadNew(StartChassis_ResolutionTASK, NULL, &Chassis_Resolution_attributes);

  const osThreadAttr_t Chassis_Control_attributes = {
      .name = "Chassis_ControlTask",
      .stack_size = 1024 * 4,
      .priority = osPriorityAboveNormal,
  };
  Chassis_ControlTaskHandle = osThreadNew(StartChassis_ControlTASK, NULL, &Chassis_Control_attributes);

  const osThreadAttr_t Synex_attributes = {
      .name = "SynexTask",
      .stack_size = 1024 * 4,
      .priority = osPriorityAboveNormal,
  };
  SynexHandle = osThreadNew(StartSYNEXTASK, NULL, &Synex_attributes);
}

// void StartARMTASK(void *argument)
// {
//   arm.Init();

//   for (;;)
//   {
//     arm.Set_Pose(jiont1, jiont2, jiont3, gripper_state);
//     arm.Process_Position_Query();
//     osDelay(2U);
//   }
// }

void StartChassis_ControlTASK(void *argument)
{

  for (;;)
  {
    Chassis.Start_Motor();
    Chassis.Control_PeriodElapsedCallback();
  }
}

void StartChassis_ResolutionTASK(void *argument)
{

  for (;;)
  {
    Chassis.Set_Target_Global_X(Target_Global_X);
    Chassis.Set_Target_Global_Y(Target_Global_Y);
    Chassis.Set_Target_Angle(Target_Yaw);
    Chassis.TIM_2ms_Resolution_PeriodElapsedCallback();
    osDelay(2U);
  }
}

void StartSYNEXTASK(void *argument)
{

  for (;;)
  {

    Now_Global_X = ops.Get_Global_X();

    Now_Global_Y = ops.Get_Global_Y();

    Now_Yaw = ops.Get_Angle_Yaw();

    Synex.Set_Data(&Target_Global_X, &Now_Global_X, &Target_Global_Y, &Now_Global_Y, &Target_Yaw, &Now_Yaw, &kp, &ki, &kd);
    Synex.JustFloat_Output();
    osDelay(2);
  }
}
