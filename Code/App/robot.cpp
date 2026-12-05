#include "robot.h"

#include "FreeRTOS.h"
#include "cmsis_os.h"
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
#include "dvc_synex.h"
#include "dvc_ws2812.h"

osThreadId_t ArmTaskHandle;
osThreadId_t Chassis_ResolutionTaskHandle;
osThreadId_t Chassis_ControlTaskHandle;
osThreadId_t SynexHandle;
osThreadId_t BootTaskHandle;
osThreadId_t Fill_LightTaskHandle;
osThreadId_t GimbalTaskHandle;

Class_Arm_Decare arm;
Class_OPS ops;
Class_Chassis_MW Chassis;
Class_Serialplot Synex;
Class_WS2812 Fill_Light;
Class_Motor_Servo Gimbal_Servo;

float Target_Global_X = 0.0f;
float Now_Global_X = 0.0f;
float Target_Global_Y = 0.0f;
float Now_Global_Y = 0.0f;
float Target_Yaw = 0.0f;
float Now_Yaw = 0.0f;

float kp = 0.0f;
float ki = 0.0f;
float kd = 0.0f;

// 上位机下发的白光亮度：USART6 中断写，光照任务读。
volatile uint8_t Fill_Light_Brightness = 0U;

// 上位机下发的云台目标角度（度）：USART6 中断写，云台任务读。
volatile float Gimbal_Target_Angle = 0.0f;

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
    "aom",
    "jiont1",
    "jiont2",
    "jiont3",
    "gripper",
    "light",
    "gimbal"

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
      Chassis.Set_Manual_Disable(true);
      break;
    }
    case (9):
    {
      Chassis.Set_Yaw_K_P(Synex.Get_Variable_Value());
      break;
    }
    case (10):
    {
      Chassis.Set_Yaw_K_I(Synex.Get_Variable_Value());
      break;
    }
    case (11):
    {
      Chassis.Set_Yaw_K_D(Synex.Get_Variable_Value());
      break;
    }
    case (12):
    {
      Chassis.Set_Yaw_I_Out_Max(Synex.Get_Variable_Value());
      break;
    }
    case (13):
    {
      Chassis.Set_Yaw_Out_Max(Synex.Get_Variable_Value());
      break;
    }
    case (14):
    {
      jiont1 = static_cast<int>(Synex.Get_Variable_Value() * 10);
      break;
    }
    case (15):
    {
      jiont2 = static_cast<int>(Synex.Get_Variable_Value() * 10);
      break;
    }
    case (16):
    {
      jiont3 = static_cast<int>(Synex.Get_Variable_Value() * 10);
      break;
    }
    case (17):
    {
      gripper_state = (gripper_state == Open) ? Closed : Open;
      break;
    }
    case (18):
    {
      // 上位机保证取值 0~255，这里不做钳制。
      Fill_Light_Brightness = static_cast<uint8_t>(Synex.Get_Variable_Value());
      break;
    }
    case (19):
    {
      // 单位度，允许小数；超范围由舵机类限幅到 [0, 360]。
      Gimbal_Target_Angle = Synex.Get_Variable_Value();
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

static void StartFill_LightTASK(void *argument);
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
  // 清零改由开机任务在 3 s 后发送并等待 ACK，这里不再提前发送。
  Chassis.Init(&ops);
  // 启动门控：开机任务清零并重锁目标航向之前禁止使能，底盘只发失能帧。
  Chassis.Set_Manual_Disable(true);
  CAN_Init(&hcan1, CAN_Frame_Type::Extended, nullptr);

  CAN_Init(&hcan2, CAN_Frame_Type::Extended, CAN2_PD42S1_Rx_Callback);

  Synex.Init(&huart6, Serialplot_Checksum_8_ENABLE, 20, (char **)Variable_Assignment_List, Serialplot_Data_Type_INT32);
  UART_Init(&huart6, UART_Synex_Call_Back, 512);

  if (Fill_Light.Init(&htim8, TIM_CHANNEL_3, 8U) != HAL_OK)
  {
    Error_Handler();
  }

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
  const osThreadAttr_t BootTask_attributes = {
      .name = "BootTask",
      .stack_size = 1024,
      // 40 = osPriorityHigh，高于解算(33)与下发(32)，调度器一启动先跑它。
      .priority = osPriorityHigh,
  };
  BootTaskHandle = osThreadNew(StartBootTASK, NULL, &BootTask_attributes);

  const osThreadAttr_t Chassis_Resolution_attributes = {
      .name = "Chassis_ResolutionTask",
      // 实测任务链峰值 < 400 B（含 FPU 上下文），1536 B 约 3 倍余量。
      .stack_size = 1536,
      // 解算任务必须高于下发任务：6 ms 与 12 ms 在 t=0/6/12 同刻唤醒，
      // 解算先跑完，槽 2 才能拿到本拍结果而不是上一拍结果。
      .priority = osPriorityAboveNormal1,
  };
  Chassis_ResolutionTaskHandle = osThreadNew(StartChassis_ResolutionTASK, NULL, &Chassis_Resolution_attributes);

  const osThreadAttr_t Chassis_Control_attributes = {
      .name = "Chassis_ControlTask",
      .stack_size = 1024,
      .priority = osPriorityAboveNormal,
  };
  Chassis_ControlTaskHandle = osThreadNew(StartChassis_ControlTASK, NULL, &Chassis_Control_attributes);

  const osThreadAttr_t ArmTask_attributes = {
      .name = "ArmTask",
      .stack_size = 1024,
      .priority = osPriorityNormal,
  };
  ArmTaskHandle = osThreadNew(StartARMTASK, NULL, &ArmTask_attributes);

  const osThreadAttr_t Synex_attributes = {
      .name = "SynexTask",
      .stack_size = 1024,
      // 遥测是尽力而为：降到后台带，避免与下发任务同优先级时间片竞争。
      .priority = osPriorityBelowNormal,

  };
  SynexHandle = osThreadNew(StartSYNEXTASK, NULL, &Synex_attributes);

  const osThreadAttr_t Fill_Light_attributes = {
      .name = "Fill_LightTask",
      // 最深调用链 Set_RGB → Set_All 约 150 B，加 FPU 异常帧 104 B，余量约 250 B。
      .stack_size = 512,
      // 纯显示刷新、100 ms 一次：最低业务优先级，不与控制环竞争。
      .priority = osPriorityLow,
  };
  Fill_LightTaskHandle = osThreadNew(StartFill_LightTASK, NULL, &Fill_Light_attributes);

  const osThreadAttr_t Gimbal_attributes = {
      .name = "GimbalTask",
      // 一次 Init 加每 50 ms 一次限幅与 CCR 写入，调用链不足 100 B。
      .stack_size = 512,
      // 慢速执行器刷新、与控制环无关：最低业务优先级。
      .priority = osPriorityLow,
  };
  GimbalTaskHandle = osThreadNew(StartGimbalTASK, NULL, &Gimbal_attributes);

  /* 堆满时 osThreadNew 会静默返回 NULL，启动阶段直接拦住。 */
  configASSERT(BootTaskHandle != nullptr);
  configASSERT(Chassis_ResolutionTaskHandle != nullptr);
  configASSERT(Chassis_ControlTaskHandle != nullptr);
  configASSERT(ArmTaskHandle != nullptr);
  configASSERT(SynexHandle != nullptr);
  configASSERT(Fill_LightTaskHandle != nullptr);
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
  // ── 1) 开机音乐 1123 ms + 静默 1877 ms = 3000 ms ─────────
  //     乐谱改了要同步改 1877（2+200+3+200+3+200+15+500 = 1123）
  Chariot_Music.Play_Startup();
  HAL_Delay(1877U);

  // ── 2) 发清零，阻塞等 ACK（不设超时）────────────────────
  while (ops.Clear_Position() != HAL_OK)
  {
    HAL_Delay(1U); // 发送队列忙，稍后重发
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

  // ── 3) 等清零在位姿上生效（≈3 个遥测帧），再锁目标航向 ────
  HAL_Delay(20U);
  Target_Yaw = ops.Get_Angle_Yaw();  // 清零后实测航向≈0
  Chassis.Set_Manual_Disable(false); // 门控放开

  // ── 4) 挂起（函数不能 return）───────────────────────────
  for (;;)
  {
    // osThreadSuspend(NULL);
    // osDelay(1000U);
    osThreadSuspend(osThreadGetId());
  }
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

/**
 * @brief 电机命令下发任务
 * @note 判定与发送都封装在 Control_Wheel() 里：每轮先判一次许可，
 *       再遍历 0~3 下发四条命令，内部用 osDelay(3) 撑出一轮 12 ms。
 *       同一条总线上的不同命令之间必须 ≥2 ms：1 ms 节拍下 osDelay(3)
 *       的实际延时为 (2, 3] ms，这是能证明该间隔的最小写法。
 */
void StartChassis_ControlTASK(void *argument)
{
  for (;;)
  {
    Chassis.Control_Wheel();
  }
}

/**
 * @brief 底盘解算任务
 * @note 6 ms 解算一次，与 OPS 6 ms 上报周期一致；
 *       每 2 拍（12 ms）做一次 OPS 存活检测，检测周期必须大于上报周期。
 */
void StartChassis_ResolutionTASK(void *argument)
{
  uint8_t Alive_Divider = 0U;

  for (;;)
  {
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

void StartSYNEXTASK(void *argument)
{
  float joint1_float = 0.0f;
  float joint2_float = 0.0f;
  float joint3_float = 0.0f;

  for (;;)
  {

    Now_Global_X = ops.Get_Global_X();

    Now_Global_Y = ops.Get_Global_Y();

    Now_Yaw = ops.Get_Angle_Yaw();

    joint1_float = static_cast<float>(jiont1);
    joint2_float = static_cast<float>(jiont2);
    joint3_float = static_cast<float>(jiont3);

    Synex.Set_Data(
        &Target_Global_X,
        &Now_Global_X,
        &Target_Global_Y,
        &Now_Global_Y,
        &Target_Yaw,
        &Now_Yaw,
        &kp,
        &ki,
        &kd,
        &joint1_float,
        &joint2_float,
        &joint3_float);
    Synex.JustFloat_Output();
    osDelay(2);
  }
}

/**
 * @brief 白光亮度跟随任务：每 100 ms 直接按上位机当前值刷新整条灯带。
 * @note 不做变化比较，也不做 0~255 钳制，取值范围由上位机保证。
 *       Set_RGB 只写颜色缓存，实际发送由驱动在帧边界完成。
 */
static void StartFill_LightTASK(void *argument)
{
  for (;;)
  {
    const uint8_t Brightness = Fill_Light_Brightness;
    Fill_Light.Set_RGB(Brightness, Brightness, Brightness);
    osDelay(100U);
  }
}

/**
 * @brief 云台任务：每 50 ms 把上位机最新角度下发到 TIM1_CH2 舵机
 * @note 初始化放在任务内而不是 Robot_Init：TIM1 的主输出（MOE）由同一组的
 *       CH1、CH2 共用，提前启动 CH2 会连带打开夹爪通道的输出，改变机械臂
 *       任务接管前的上电时序。本任务优先级低于机械臂任务，Init 时 CH1
 *       已经带有有效脉宽。
 *       TIM1 计数频率 1 MHz、ARR = 19999（50 Hz），与舵机类约定一致；
 *       本任务只写 CCR2，CH1 由机械臂任务独立管理。
 */
static void StartGimbalTASK(void *argument)
{
  // 360 度行程、上电默认 0 度；0 度对应 500 us，360 度对应 2500 us。
  Gimbal_Servo.Init(&htim1, TIM_CHANNEL_2, 0.0f, 360.0f, 1000000U);

  for (;;)
  {
    // 没收到上位机数据时保持下发默认 0 度；超范围由舵机类限幅到 [0, 360]。
    Gimbal_Servo.Set_Target_Angle(Gimbal_Target_Angle);
    osDelay(50U);
  }
}
