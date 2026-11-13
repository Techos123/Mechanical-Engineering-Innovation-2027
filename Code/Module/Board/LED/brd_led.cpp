#include "brd_led.h"
#include "sys_delay.h"

/* Private variables ---------------------------------------------------------*/

Class_LED Brd_LED;

/* Private function definitions ---------------------------------------------*/

void Class_LED::Set_Output(uint32_t blue, uint32_t green, uint32_t red)
{
  /* TIM5 CH1/CH2/CH3 are blue/green/red respectively. The board LED is
   * active-high, so a larger compare value produces a brighter LED. */
  if (blue > PwmPeriod)
  {
    blue = PwmPeriod;
  }
  if (green > PwmPeriod)
  {
    green = PwmPeriod;
  }
  if (red > PwmPeriod)
  {
    red = PwmPeriod;
  }

  __HAL_TIM_SetCompare(&htim5, TIM_CHANNEL_1, blue);
  __HAL_TIM_SetCompare(&htim5, TIM_CHANNEL_2, green);
  __HAL_TIM_SetCompare(&htim5, TIM_CHANNEL_3, red);
}

/* Exported function definitions --------------------------------------------*/

void Class_LED::Flicker()
{
  /* MX_TIM5_Init() configures the GPIO alternate-function pins and the PWM
   * period. Start all three channels before writing their compare values. */
  HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_3);

  Set_Output(0U, 0U, 0U);
  Delay_ms(StepDurationMs);

  Set_Output(PwmPeriod, 0U, 0U); // Blue (PH10 / TIM5_CH1)
  Delay_ms(StepDurationMs);
  Set_Output(0U, 0U, 0U);
  Delay_ms(StepDurationMs);

  Set_Output(0U, PwmPeriod, 0U); // Green (PH11 / TIM5_CH2)
  Delay_ms(StepDurationMs);
  Set_Output(0U, 0U, 0U);
  Delay_ms(StepDurationMs);

  Set_Output(0U, 0U, PwmPeriod); // Red (PH12 / TIM5_CH3)
  Delay_ms(StepDurationMs);

  Set_Output(0U, 0U, 0U);
}
