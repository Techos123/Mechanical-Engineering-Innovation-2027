/**
 * @file dvc_ws2812.cpp
 * @brief WS2812 常驻刷新驱动实现
 */

#include "dvc_ws2812.h"

// 常用颜色常量，通道顺序为 RGB。
const Struct_WS2812_Color WS2812_COLOR_BLACK = {0U, 0U, 0U};
const Struct_WS2812_Color WS2812_COLOR_WHITE = {255U, 255U, 255U};
const Struct_WS2812_Color WS2812_COLOR_RED = {255U, 0U, 0U};
const Struct_WS2812_Color WS2812_COLOR_GREEN = {0U, 255U, 0U};
const Struct_WS2812_Color WS2812_COLOR_BLUE = {0U, 0U, 255U};
const Struct_WS2812_Color WS2812_COLOR_YELLOW = {255U, 255U, 0U};
const Struct_WS2812_Color WS2812_COLOR_CYAN = {0U, 255U, 255U};
const Struct_WS2812_Color WS2812_COLOR_MAGENTA = {255U, 0U, 255U};

// 由应用层创建的唯一实例，供 DMA 回调转发。
static Class_WS2812 *WS2812_Instance = nullptr;

// DMA 传输完成：一帧结束，缓冲区空闲。
extern "C" void WS2812_DMA_Complete(DMA_HandleTypeDef *hdma)
{
  if (WS2812_Instance != nullptr)
  {
    WS2812_Instance->On_DMA_Complete(hdma);
  }
}

// DMA 传输错误：停止刷新，等待重新初始化。
extern "C" void WS2812_DMA_Error(DMA_HandleTypeDef *hdma)
{
  if (WS2812_Instance != nullptr)
  {
    WS2812_Instance->On_DMA_Error(hdma);
  }
}

HAL_StatusTypeDef Class_WS2812::Init(TIM_HandleTypeDef *htim, uint32_t Channel, uint8_t LED_Count)
{
  if (Running)
  {
    return HAL_BUSY;
  }

  if (htim == nullptr)
  {
    return HAL_ERROR;
  }

  // 按通道取出 CubeMX 链接的 DMA 句柄、CC 请求位与比较寄存器地址。
  switch (Channel)
  {
    case TIM_CHANNEL_1:
      DMA_Handler = htim->hdma[TIM_DMA_ID_CC1];
      DMA_Request = TIM_DMA_CC1;
      CCR = &htim->Instance->CCR1;
      break;
    case TIM_CHANNEL_2:
      DMA_Handler = htim->hdma[TIM_DMA_ID_CC2];
      DMA_Request = TIM_DMA_CC2;
      CCR = &htim->Instance->CCR2;
      break;
    case TIM_CHANNEL_3:
      DMA_Handler = htim->hdma[TIM_DMA_ID_CC3];
      DMA_Request = TIM_DMA_CC3;
      CCR = &htim->Instance->CCR3;
      break;
    case TIM_CHANNEL_4:
      DMA_Handler = htim->hdma[TIM_DMA_ID_CC4];
      DMA_Request = TIM_DMA_CC4;
      CCR = &htim->Instance->CCR4;
      break;
    default:
      return HAL_ERROR;
  }

  if (DMA_Handler == nullptr)
  {
    return HAL_ERROR;
  }

  if (LED_Count > MAX_LED_COUNT)
  {
    LED_Count = MAX_LED_COUNT;
  }

  TIM_Handler = htim;
  this->LED_Count = LED_Count;
  Frame_Length = static_cast<uint16_t>(LED_Count * BITS_PER_LED + RESET_SLOT_COUNT);

  // 逻辑 0 / 1 的高电平占空比分别取一个周期计数的 28% 和 56%。
  const uint32_t period = __HAL_TIM_GET_AUTORELOAD(htim) + 1U;
  Level_0 = static_cast<uint16_t>((period * 28U + 50U) / 100U);
  Level_1 = static_cast<uint16_t>((period * 56U + 50U) / 100U);

  // 上电默认全黑，编码首帧。
  for (uint8_t index = 0U; index < LED_Count; ++index)
  {
    Pixel_Colors[index] = WS2812_COLOR_BLACK;
  }
  Encode_Frame();

  // 接管 DMA 完成与错误回调，之后每次传输完成都由硬件事件驱动。
  DMA_Handler->XferCpltCallback = WS2812_DMA_Complete;
  DMA_Handler->XferErrorCallback = WS2812_DMA_Error;
  WS2812_Instance = this;

  // CCR 先置 0，启动时输出低电平；使能 CC 的 DMA 请求后装载首帧并开计数器。
  __HAL_TIM_SET_COMPARE(htim, Channel, 0U);
  __HAL_TIM_ENABLE_DMA(htim, DMA_Request);
  Running = true;

  if (HAL_DMA_Start_IT(DMA_Handler, reinterpret_cast<uint32_t>(&PWM_Buffer[0]),
                       reinterpret_cast<uint32_t>(CCR), Frame_Length) != HAL_OK)
  {
    Running = false;
    return HAL_ERROR;
  }

  if (HAL_TIM_PWM_Start(htim, Channel) != HAL_OK)
  {
    Running = false;
    return HAL_ERROR;
  }

  return HAL_OK;
}

void Class_WS2812::On_DMA_Complete(DMA_HandleTypeDef *hdma)
{
  if ((hdma != DMA_Handler) || (!Running))
  {
    return;
  }

  // DMA 已停止，此时改写缓冲区不会与传输冲突。
  if (Pending)
  {
    Pending = false;
    Encode_Frame();
  }

  // 重装同一缓冲区；定时器不停，帧间保持低电平。
  Arm_Transfer();
}

void Class_WS2812::On_DMA_Error(DMA_HandleTypeDef *hdma)
{
  if (hdma != DMA_Handler)
  {
    return;
  }

  Running = false;
  __HAL_TIM_DISABLE_DMA(TIM_Handler, DMA_Request);
}

void Class_WS2812::Arm_Transfer()
{
  if (HAL_DMA_Start_IT(DMA_Handler, reinterpret_cast<uint32_t>(&PWM_Buffer[0]),
                       reinterpret_cast<uint32_t>(CCR), Frame_Length) != HAL_OK)
  {
    Running = false;
  }
}

void Class_WS2812::Encode_Frame()
{
  uint16_t index = 0U;

  // WS2812 按 GRB 顺序接收数据，每个颜色分量按最高位优先发送。
  for (uint8_t led = 0U; led < LED_Count; ++led)
  {
    const uint8_t grb[] = {
        Pixel_Colors[led].Green,
        Pixel_Colors[led].Red,
        Pixel_Colors[led].Blue};

    for (uint8_t component = 0U; component < 3U; ++component)
    {
      for (uint8_t bit = 0x80U; bit != 0U; bit = static_cast<uint8_t>(bit >> 1U))
      {
        PWM_Buffer[index++] =
            ((grb[component] & bit) != 0U) ? Level_1 : Level_0;
      }
    }
  }

  // 帧尾补零，提供复位低电平。
  while (index < Frame_Length)
  {
    PWM_Buffer[index++] = 0U;
  }
}

bool Class_WS2812::Set_Pixel(uint8_t Index, const Struct_WS2812_Color &Color)
{
  if (Index >= LED_Count)
  {
    return false;
  }

  // 与 DMA 完成中断互斥，保证中断内编码读到完整的三字节结构。
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  Pixel_Colors[Index] = Color;
  Pending = true;
  if (primask == 0U)
  {
    __enable_irq();
  }
  return true;
}

void Class_WS2812::Set_All(const Struct_WS2812_Color &Color)
{
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  for (uint8_t index = 0U; index < LED_Count; ++index)
  {
    Pixel_Colors[index] = Color;
  }
  Pending = true;
  if (primask == 0U)
  {
    __enable_irq();
  }
}

void Class_WS2812::Set_Red(uint8_t Red)
{
  Set_All({Red, 0U, 0U});
}

void Class_WS2812::Set_Green(uint8_t Green)
{
  Set_All({0U, Green, 0U});
}

void Class_WS2812::Set_Blue(uint8_t Blue)
{
  Set_All({0U, 0U, Blue});
}

void Class_WS2812::Set_RGB(uint8_t Red, uint8_t Green, uint8_t Blue)
{
  Set_All({Red, Green, Blue});
}
