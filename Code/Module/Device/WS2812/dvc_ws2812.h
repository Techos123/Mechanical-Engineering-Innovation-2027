/**
 * @file dvc_ws2812.h
 * @brief WS2812 常驻刷新驱动：PWM 比较事件触发 DMA 逐次搬运，帧边界自动续帧
 *
 * 数据通路：TIM8_CH3 每个 PWM 周期产生一次 CC3 比较事件，DMA 由此请求搬运
 * PWM_Buffer 中的一个半字到 CCR3，改变输出占空比。一帧结束后在 DMA 传输完成
 * 中断里按需重编码并重装同一缓冲区，帧间由 64 个比较值为 0 的槽和重装间隙
 * 构成复位低电平。
 *
 * 使用约定（由代码编写规范保证，驱动只在参数越界时做最小保护）：
 *   1. Init 只在 Robot_Init 中调用一次，运行期不重复初始化；
 *   2. 没有 Show 接口：所有 Set 只写颜色缓存，颜色在下一帧自动生效；
 *   3. 本板 CubeMX 只为 TIM8_CH3 链接 DMA，传入其他通道 Init 返回 HAL_ERROR；
 *   4. TIM8 保持 PSC=0、ARR=209（800 kHz），逻辑电平由 ARR 推导，改周期会失配；
 *   5. 调试断点停在 DMA 完成中断会冻结刷新，调试前先停止刷新。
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

  // 装配定时器、DMA 与首帧。只在 Robot_Init 中调用一次，重复调用返回 HAL_BUSY。
  HAL_StatusTypeDef Init(TIM_HandleTypeDef *htim, uint32_t Channel, uint8_t LED_Count);

  // 以下接口只写颜色缓存，不触及定时器与 DMA，颜色在下一帧生效。
  // Index 从 0 开始，越界时返回 false 且不做任何修改。
  bool Set_Pixel(uint8_t Index, const Struct_WS2812_Color &Color);
  void Set_All(const Struct_WS2812_Color &Color);
  void Set_Red(uint8_t Red);
  void Set_Green(uint8_t Green);
  void Set_Blue(uint8_t Blue);
  void Set_RGB(uint8_t Red, uint8_t Green, uint8_t Blue);

  // DMA 错误后停止刷新时为 false。
  bool Is_Running() const
  {
    return Running;
  }

  // 由文件内 DMA 回调转发，应用层不要调用。
  void On_DMA_Complete(DMA_HandleTypeDef *hdma);
  void On_DMA_Error(DMA_HandleTypeDef *hdma);

private:
  // 每颗灯的数据位数、帧尾复位槽数量及 PWM 缓冲区容量。
  static constexpr uint8_t BITS_PER_LED = 24U;
  static constexpr uint16_t RESET_SLOT_COUNT = 64U;
  static constexpr uint16_t PWM_BUFFER_SIZE =
      MAX_LED_COUNT * BITS_PER_LED + RESET_SLOT_COUNT;

  // 将像素颜色编码为按位排列的 PWM 比较值，并补齐帧尾复位槽。
  void Encode_Frame();
  // 把 PWM_Buffer 重新交给 DMA，长度与上一次相同。
  void Arm_Transfer();

  // 定时器、DMA 句柄、比较寄存器地址与 CC 通道的 DMA 请求位。
  TIM_HandleTypeDef *TIM_Handler = nullptr;
  DMA_HandleTypeDef *DMA_Handler = nullptr;
  volatile uint32_t *CCR = nullptr;
  uint32_t DMA_Request = 0U;
  // 当前灯珠数量、本帧传输项数以及逻辑 0 / 1 的比较值。
  uint8_t LED_Count = 0U;
  uint16_t Frame_Length = 0U;
  uint16_t Level_0 = 0U;
  uint16_t Level_1 = 0U;
  // 颜色缓存、待编码标志与刷新状态。
  volatile bool Pending = false;
  volatile bool Running = false;
  Struct_WS2812_Color Pixel_Colors[MAX_LED_COUNT] = {};
  // DMA 源缓冲区，必须位于普通 SRAM，不能放入 CCM。
  alignas(4) uint16_t PWM_Buffer[PWM_BUFFER_SIZE] = {};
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

#endif // DVC_WS2812_H
