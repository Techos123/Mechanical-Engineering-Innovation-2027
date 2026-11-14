/**
 * @file dvc_motor_servo.cpp
 * @brief 位置型 PWM 舵机配置与操作
 */

/* Includes ------------------------------------------------------------------*/

#include "dvc_motor_servo.h"

#include <algorithm>

/* Function definitions ------------------------------------------------------*/

void Class_Motor_Servo::Init(
    TIM_HandleTypeDef *htim,
    uint32_t Channel,
    float Default_Angle,
    float Max_Angle,
    uint32_t Counter_Frequency_Hz,
    uint32_t Min_Pulse_Us,
    uint32_t Max_Pulse_Us)
{
  this->TIM_Handler = htim;
  this->TIM_Channel = Channel;
  this->Counter_Frequency_Hz = Counter_Frequency_Hz;
  this->Auto_Reload = __HAL_TIM_GET_AUTORELOAD(htim);
  this->Min_Pulse_Us = Min_Pulse_Us;
  this->Max_Pulse_Us = Max_Pulse_Us;
  this->Max_Angle = Max_Angle;

  // 先写入默认角度对应的比较值，再启动 PWM。
  // 开启比较预装载时，新值在定时器更新事件时生效。
  Set_Target_Angle(Default_Angle);

  (void)HAL_TIM_PWM_Start(TIM_Handler, TIM_Channel);
}

void Class_Motor_Servo::Set_Target_Angle(float Angle)
{
  // 将目标角度限制在舵机物理行程内。
  Target_Angle = std::clamp(Angle, 0.0f, Max_Angle);

  uint32_t compare = 0U;
  Calculate_Output(Target_Angle, compare, Duty_Ratio);

  __HAL_TIM_SET_COMPARE(TIM_Handler, TIM_Channel, compare);
}

void Class_Motor_Servo::Calculate_Output(
    float Angle,
    uint32_t &Compare,
    float &Output_Duty_Ratio) const
{
  // 角度线性映射为高电平脉宽，单位 us。
  // 0 度对应最小脉宽，最大转角对应最大脉宽。
  const double pulse_us =
      static_cast<double>(Min_Pulse_Us) +
      (static_cast<double>(Max_Pulse_Us) -
       static_cast<double>(Min_Pulse_Us)) *
          (static_cast<double>(Angle) /
           static_cast<double>(Max_Angle));

  // 将脉宽换算为定时器计数值，四舍五入得到 CCR。
  const double compare_value =
      pulse_us *
      static_cast<double>(Counter_Frequency_Hz) /
      1000000.0;

  Compare = static_cast<uint32_t>(compare_value + 0.5);

  // PWM1、向上计数、高电平有效：
  // 一个周期共有 ARR + 1 个计数，高电平持续 CCR 个计数，
  // 因此占空比为 CCR / (ARR + 1)。
  //
  // 一般舵机使用 50 Hz PWM，即 20 ms 周期。
  // 当计数频率为 1 MHz 时，ARR = 19999；
  // 默认 500 ~ 2500 us 脉宽对应 2.5% ~ 12.5% 占空比。
  Output_Duty_Ratio = static_cast<float>(
      static_cast<double>(Compare) /
      (static_cast<double>(Auto_Reload) + 1.0));
}
