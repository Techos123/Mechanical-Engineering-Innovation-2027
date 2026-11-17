#include "robot.h"

#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "main.h"
#include "task.h"

#include "crt_decare.h"
#include "drv_can.h"
#include "drv_uart.h"
#include "dvc_synex.h"


osThreadId_t ArmTaskHandle;
osThreadId_t SynexHandle;

Class_Arm_Decare arm;
Class_Serialplot Synex;

static void CAN2_PD42S1_Rx_Callback(CAN_RxHeaderTypeDef &Header,
                                   uint8_t *Buffer)
{
  arm.CAN_RxCpltCallback(Header, Buffer);
}

int jiont1 = 0;
int jiont2 = 0;
int jiont3 = 0;

Enum_Gripper_State gripper_state = Closed;

static char Variable_Assignment_List[][SERIALPLOT_RX_VARIABLE_ASSIGNMENT_MAX_LENGTH] = {
    // 关节目标位置，单位编码器计数（每转 51200 计数）
    "jiont1",
    "jiont2",
    "jiont3",
    "gripper",
};

void UART_Synex_Call_Back(uint8_t *Buffer, uint16_t Length)
{
  Synex.UART_RxCpltCallback(Buffer, Length);
  switch (Synex.Get_Variable_Index())
  {
    case (0):
    {
      jiont1 = static_cast<int>(Synex.Get_Variable_Value() * 10);
      break;
    }
    case (1):
    {
      jiont2 = static_cast<int>(Synex.Get_Variable_Value() * 10);
      break;
    }
    case (2):
    {
      jiont3 = static_cast<int>(Synex.Get_Variable_Value() * 10);
      break;
    }
    case (3):
    {
      gripper_state = (gripper_state == Open) ? Closed : Open;
      break;
    }
    case (4):
    {
      break;
    }
    default:
      break;
  }
}

void Robot_Init()
{
  // 关闭中断,防止在初始化过程中发生中断
  // 请不要在初始化过程中使用中断和延时函数！

  __disable_irq();

  SYS_Timestamp.Init(&htim5);
  HAL_TIM_Base_Start(&htim5);

  CAN_Init(&hcan1, CAN_Frame_Type::Extended, nullptr);
  CAN_Init(&hcan2, CAN_Frame_Type::Extended, CAN2_PD42S1_Rx_Callback);

  Synex.Init(&huart6, Serialplot_Checksum_8_ENABLE, 4, (char **)Variable_Assignment_List, Serialplot_Data_Type_INT32);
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
  const osThreadAttr_t ArmTask_attributes = {

      .name = "ArmTask",
      .stack_size = 1024 * 4,
      .priority = osPriorityAboveNormal,
  };
  ArmTaskHandle = osThreadNew(StartARMTASK, NULL, &ArmTask_attributes);

  const osThreadAttr_t Synex_attributes = {
      .name = "SynexTask",
      .stack_size = 1024 * 4,
      .priority = osPriorityAboveNormal,
  };
  SynexHandle = osThreadNew(StartSYNEXTASK, NULL, &Synex_attributes);
}

void StartARMTASK(void *argument)
{
  arm.Init();

  for (;;)
  {
    arm.Set_Pose(jiont1, jiont2, jiont3, gripper_state);
    arm.Process_Position_Query();
    osDelay(2U);
  }
}

void StartSYNEXTASK(void *argument)
{
  float joint1_float = 0.0f;
  float joint2_float = 0.0f;
  float joint3_float = 0.0f;

  for (;;)
  {
    joint1_float = static_cast<float>(jiont1);
    joint2_float = static_cast<float>(jiont2);
    joint3_float = static_cast<float>(jiont3);
    Synex.Set_Data(&joint1_float, &joint2_float, &joint3_float);
    Synex.JustFloat_Output();
    osDelay(2);
  }
}
