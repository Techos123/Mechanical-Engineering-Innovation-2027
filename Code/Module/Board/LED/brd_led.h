#ifndef BRD_LED_H
#define BRD_LED_H

/* Includes ------------------------------------------------------------------*/

#include "tim.h"

/* Exported types ------------------------------------------------------------*/

/**
 * @brief 板载共阳极 RGB LED（PH10/PH11/PH12，TIM5_CH1/2/3）
 *
 * 该类只对外提供 Init() 一个接口。调用一次后，LED 会依次显示：
 * 熄灭 -> 蓝色最亮 -> 熄灭 -> 绿色最亮 -> 熄灭 -> 红色最亮 -> 熄灭。
 */
class Class_LED
{
public:
  /**
   * @brief 启动 LED PWM 并播放启动颜色序列
   */
  void Flicker();

private:
  static constexpr uint32_t PwmPeriod = 1000U;
  static constexpr uint32_t StepDurationMs = 500U;

  void Set_Output(uint32_t blue, uint32_t green, uint32_t red);
};

/* Exported variables --------------------------------------------------------*/

extern Class_LED Brd_LED;

#endif /* BRD_LED_H */
