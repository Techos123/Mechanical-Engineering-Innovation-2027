/**
 * @file dvc_ws2812.h
 * @brief 使用定时器 PWM 和 DMA 驱动 WS2812 灯带
 */

#ifndef DVC_WS2812_H
#define DVC_WS2812_H

#include "stm32f4xx_hal.h"

struct Struct_WS2812_Color
{
  // RGB 三个颜色分量，取值范围为 0 到 255。
  uint8_t Red;
  uint8_t Green;
  uint8_t Blue;
};

class Class_WS2812
{
public:
  // 驱动内部像素缓存最多容纳的灯珠数量。
  static constexpr uint8_t MAX_LED_COUNT = 8U;

  // 初始化定时器、通道和灯珠数量；数量不得超过 MAX_LED_COUNT。
  void Init(TIM_HandleTypeDef *htim, uint32_t Channel, uint8_t LED_Count);

  // 设置指定像素或整条灯带的颜色。像素索引从 0 开始。
  void Set_Pixel(uint8_t Index, const Struct_WS2812_Color &Color);

  // 将所有像素设为指定颜色或 RGB 分量。
  void Set_Red(uint8_t Red);
  void Set_Green(uint8_t Green);
  void Set_Blue(uint8_t Blue);
  void Set_RGB(uint8_t Red, uint8_t Green, uint8_t Blue);
  void Set_All(const Struct_WS2812_Color &Color);

  // 编码并启动一帧发送；上一帧尚未发送完成时返回 HAL_BUSY。
  HAL_StatusTypeDef Show();
  // 处理 PWM-DMA 完成回调，停止发送并清除忙碌状态。
  void PWM_DMA_Complete_Callback(TIM_HandleTypeDef *htim);

private:
  // 每颗灯珠的数据位数、帧尾复位时隙数量及 PWM 缓冲区容量。
  static constexpr uint16_t BITS_PER_LED = 24U;
  static constexpr uint16_t RESET_SLOT_COUNT = 64U;
  static constexpr uint16_t PWM_BUFFER_SIZE =
      MAX_LED_COUNT * BITS_PER_LED + RESET_SLOT_COUNT;
  // 表示逻辑 0 和逻辑 1 时使用的 PWM 比较值，需与定时器周期配置匹配。
  static constexpr uint16_t LEVEL_0 = 59U;
  static constexpr uint16_t LEVEL_1 = 118U;

  // 将像素颜色转换为按位排列的 PWM 比较值，并追加帧尾复位时隙。
  void Encode_Frame();

  // 定时器句柄、PWM 通道和当前配置的灯珠数量。
  TIM_HandleTypeDef *TIM_Handler = nullptr;
  uint32_t TIM_Channel = TIM_CHANNEL_3;
  uint8_t LED_Count = 0U;
  // 像素颜色缓存、DMA 发送数据缓冲区及 DMA 忙碌标志。
  Struct_WS2812_Color Pixel_Colors[MAX_LED_COUNT] = {};
  uint16_t PWM_Buffer[PWM_BUFFER_SIZE] = {};
  volatile bool DMA_Busy = false;
};

// 预定义颜色常量，颜色分量按 RGB 顺序排列。
extern const Struct_WS2812_Color WS2812_COLOR_BLACK;
extern const Struct_WS2812_Color WS2812_COLOR_WHITE;
extern const Struct_WS2812_Color WS2812_COLOR_RED;
extern const Struct_WS2812_Color WS2812_COLOR_GREEN;
extern const Struct_WS2812_Color WS2812_COLOR_BLUE;
extern const Struct_WS2812_Color WS2812_COLOR_YELLOW;
extern const Struct_WS2812_Color WS2812_COLOR_CYAN;
extern const Struct_WS2812_Color WS2812_COLOR_MAGENTA;

extern Class_WS2812 BSP_WS2812;

#endif // DVC_WS2812_H
