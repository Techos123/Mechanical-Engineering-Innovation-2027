/**
 * @file dvc_ws2812.cpp
 * @brief 使用定时器 PWM 和 DMA 驱动 WS2812 灯带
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

Class_WS2812 BSP_WS2812;

void Class_WS2812::Init(TIM_HandleTypeDef *htim, uint32_t Channel, uint8_t LED_Count)
{
    // 保存定时器配置，并将当前灯带的所有像素初始化为黑色。
    TIM_Handler = htim;
    TIM_Channel = Channel;
    this->LED_Count = LED_Count;
    DMA_Busy = false;

    for (uint8_t i = 0U; i < LED_Count; ++i)
    {
        Pixel_Colors[i] = WS2812_COLOR_BLACK;
    }

    Encode_Frame();
}

void Class_WS2812::Set_Pixel(uint8_t Index, const Struct_WS2812_Color &Color)
{
    // 更新指定像素的颜色，Index 从 0 开始。
    Pixel_Colors[Index] = Color;

    if (!DMA_Busy)
    {
        Encode_Frame();
    }
}

void Class_WS2812::Set_All(const Struct_WS2812_Color &Color)
{
    // 将灯带中已配置的所有像素设为同一颜色。
    for (uint8_t i = 0U; i < LED_Count; ++i)
    {
        Pixel_Colors[i] = Color;
    }

    if (!DMA_Busy)
    {
        Encode_Frame();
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



HAL_StatusTypeDef Class_WS2812::Show()
{
    // 上一帧仍在 DMA 发送时，不覆盖正在使用的发送缓冲区。
    if (DMA_Busy)
    {
        return HAL_BUSY;
    }

    // 零占空比时隙保持输出低电平，CC3 比较事件从缓冲区搬运首个数据值。
    __HAL_TIM_SET_COMPARE(TIM_Handler, TIM_Channel, 0U);
    // 产生更新事件并复位计数器，清除启动前遗留的通道和更新标志。
    __HAL_TIM_GENERATE_EVENT(TIM_Handler, TIM_EVENTSOURCE_UPDATE);
    __HAL_TIM_SET_COUNTER(TIM_Handler, 0U);
    __HAL_TIM_CLEAR_FLAG(TIM_Handler, TIM_FLAG_CC3 | TIM_FLAG_UPDATE);

    DMA_Busy = true;
    const uint16_t dma_length = static_cast<uint16_t>(
        LED_Count * BITS_PER_LED + RESET_SLOT_COUNT);
    const HAL_StatusTypeDef status = HAL_TIM_PWM_Start_DMA(
        TIM_Handler,
        TIM_Channel,
        reinterpret_cast<const uint32_t *>(&PWM_Buffer[0]),
        dma_length);

    if (status != HAL_OK)
    {
        // DMA 启动失败时恢复空闲状态，允许后续重试。
        DMA_Busy = false;
    }

    return status;
}

void Class_WS2812::PWM_DMA_Complete_Callback(TIM_HandleTypeDef *htim)
{
    // 忽略其他定时器或非通道 3 触发的完成回调。
    if ((htim != TIM_Handler) || (htim->Channel != HAL_TIM_ACTIVE_CHANNEL_3))
    {
        return;
    }

    // 停止 PWM-DMA 并标记发送完成。
    (void)HAL_TIM_PWM_Stop_DMA(TIM_Handler, TIM_Channel);
    DMA_Busy = false;
    Encode_Frame();
}

void Class_WS2812::Encode_Frame()
{
    uint16_t buffer_index = 0U;

    // WS2812 按 GRB 顺序接收数据，每个颜色分量按最高位优先发送。
    for (uint8_t led = 0U; led < LED_Count; ++led)
    {
        const uint8_t grb[] = {
            Pixel_Colors[led].Green,
            Pixel_Colors[led].Red,
            Pixel_Colors[led].Blue};

        for (uint8_t component = 0U; component < 3U; ++component)
        {
            for (uint8_t bit = 8U; bit > 0U; --bit)
            {
                const uint8_t mask = static_cast<uint8_t>(1U << (bit - 1U));
                // 每个数据位转换为对应逻辑电平的 PWM 比较值。
                PWM_Buffer[buffer_index++] =
                    (grb[component] & mask) != 0U ? LEVEL_1 : LEVEL_0;
            }
        }
    }

    // 帧尾追加低电平时隙，为灯带提供复位/锁存时间。
    for (uint16_t slot = 0U; slot < RESET_SLOT_COUNT; ++slot)
    {
        PWM_Buffer[buffer_index++] = 0U;
    }
}

extern "C" void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim)
{
    // 转发 HAL 的 PWM-DMA 完成回调，由驱动实例处理状态和停止操作。
    BSP_WS2812.PWM_DMA_Complete_Callback(htim);
}
