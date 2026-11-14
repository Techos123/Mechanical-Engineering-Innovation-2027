/**
 * @file dvc_motor_servo.h
 * @brief 位置型 PWM 舵机配置与操作
 */

#ifndef DVC_MOTOR_SERVO_H
#define DVC_MOTOR_SERVO_H

/* Includes ------------------------------------------------------------------*/

#include "stm32f4xx_hal.h"

/* Exported types ------------------------------------------------------------*/

/**
 * @brief 位置型 PWM 舵机
 *
 * @note 定时器配置约定：
 *       1. 使用 PWM1 模式、向上计数模式、高电平有效。
 *       2. 一般位置型舵机使用 50 Hz PWM，对应周期为 20 ms，
 *          具体以舵机规格为准。
 *       3. 推荐将 PSC 分频后的计数频率配置为 1 MHz，
 *          此时每个计数对应 1 us；50 Hz 对应 ARR = 20000 - 1。
 *       4. 本类不修改 PSC、ARR 和 CNT。
 *
 * @note 调用方约定：
 *       1. Init 前完成定时器和 GPIO 初始化，绑定通道尚未启动。
 *       2. 传入有效句柄和通道，一个通道只由一个对象管理。
 *       3. Init 在控制任务启动前调用一次，随后才能设置目标角度。
 *       4. 初始化后不修改定时器时基，接口之间不并发调用。
 *       5. 角度参数均为有限值；物理最大转角为正数，
 *          默认角度位于 [0, Max_Angle]。
 *       6. 计数频率必须与 PSC 分频后的实际频率一致。
 *       7. 脉宽满足 0 < Min_Pulse_Us < Max_Pulse_Us，
 *          两个端点在当前计数分辨率下可区分，且小于 PWM 周期。
 *
 * @note 角度单位为度：
 *       0 度对应最小脉宽，Max_Angle 对应最大脉宽。
 *       默认脉宽范围为 500 ~ 2500 us，可在初始化时修改。
 *       脉宽端点和物理总行程应根据舵机规格或标定确定。
 */
class Class_Motor_Servo
{
public:
  /**
   * @brief 绑定 PWM 通道，输出默认角度并启动 PWM
   * @param htim 已完成初始化的定时器句柄
   * @param Channel TIM_CHANNEL_1 ~ TIM_CHANNEL_4
   * @param Default_Angle 初始化后的默认目标角度，单位度
   * @param Max_Angle 舵机物理总行程，单位度
   * @param Counter_Frequency_Hz PSC 分频后的计数频率，单位 Hz
   * @param Min_Pulse_Us 最小高电平脉宽，单位 us，默认 500
   * @param Max_Pulse_Us 最大高电平脉宽，单位 us，默认 2500
   */
  void Init(
      TIM_HandleTypeDef *htim,
      uint32_t Channel,
      float Default_Angle,
      float Max_Angle,
      uint32_t Counter_Frequency_Hz,
      uint32_t Min_Pulse_Us = 500U,
      uint32_t Max_Pulse_Us = 2500U);

  /**
   * @brief 设置目标角度，并更新 PWM 比较值
   * @param Angle 目标角度，单位度，自动限幅至 [0, Max_Angle]
   * @note 比较值的实际生效时刻遵循定时器的预装载配置。
   */
  void Set_Target_Angle(float Angle);

  // 获取限幅后的目标指令，不代表舵机实际位置。
  inline float Get_Target_Angle() const
  {
    return Target_Angle;
  }

  // 获取目标输出对应的占空比，范围 0 ~ 1。
  inline float Get_Duty_Ratio() const
  {
    return Duty_Ratio;
  }

private:
  // 内部完成角度到脉宽、CCR 和占空比的映射。
  void Calculate_Output(
      float Angle,
      uint32_t &Compare,
      float &Output_Duty_Ratio) const;

  TIM_HandleTypeDef *TIM_Handler = nullptr;
  uint32_t TIM_Channel = TIM_CHANNEL_1;

  uint32_t Counter_Frequency_Hz = 0U;
  uint32_t Auto_Reload = 0U;

  uint32_t Min_Pulse_Us = 500U;
  uint32_t Max_Pulse_Us = 2500U;

  float Max_Angle = 0.0f;
  float Target_Angle = 0.0f;
  float Duty_Ratio = 0.0f;
};

#endif // DVC_MOTOR_SERVO_H
