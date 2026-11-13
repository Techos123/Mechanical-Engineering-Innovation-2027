#include "robot.h"

#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "main.h"
#include "task.h"

#include "drv_can.h"
#include "drv_uart.h"
#include "dvc_motor_pd42s1.h"
#include "dvc_synex.h"

osThreadId_t motor42TaskHandle;
osThreadId_t SynexHandle;

Class_Motor_PD42S1 Motor;
Class_Serialplot Synex;

float target_omega = 0.0f;

static char Variable_Assignment_List[][SERIALPLOT_RX_VARIABLE_ASSIGNMENT_MAX_LENGTH] = {
    // 电机调PID
    "x",
    "y",
    "z",
    "stop",
    "start",

};

void UART_Synex_Call_Back(uint8_t *Buffer, uint16_t Length)
{
  Synex.UART_RxCpltCallback(Buffer, Length);
  switch (Synex.Get_Variable_Index())
  {
    case (0):
    {
      target_omega = Synex.Get_Variable_Value();
      break;
    }
    case (1):
    {
      break;
    }
    case (2):
    {
      break;
    }
    case (3):
    {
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

  Synex.Init(&huart6, Serialplot_Checksum_8_ENABLE, 5, (char **)Variable_Assignment_List, Serialplot_Data_Type_FLOAT);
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
  const osThreadAttr_t motor42Task_attributes = {

      .name = "motor42Task",
      .stack_size = 1024 * 4,
      .priority = osPriorityAboveNormal,
  };
  motor42TaskHandle = osThreadNew(StartMOTOR42TASK, NULL, &motor42Task_attributes);

  const osThreadAttr_t Synex_attributes = {
      .name = "SynexTask",
      .stack_size = 1024 * 4,
      .priority = osPriorityAboveNormal,
  };
  SynexHandle = osThreadNew(StartSYNEXTASK, NULL, &Synex_attributes);
}

void StartMOTOR42TASK(void *argument)
{
  Motor.Clear_State(); // 清除失能、刹车和堵转状态

  for (;;)
  {
    Motor.Set_Target_Omega(target_omega);

    osDelay(2);
  }
}

void StartSYNEXTASK(void *argument)
{

  for (;;)
  {
    Synex.Set_Data(&target_omega);
    Synex.JustFloat_Output();
    osDelay(2);
  }
}
