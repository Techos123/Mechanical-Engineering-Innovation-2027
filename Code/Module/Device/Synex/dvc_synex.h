/**
 * @file dvc_serialplot.h
 * @author yssickjgd (1345578933@qq.com)
 * @brief 串口绘图
 * @version 0.1
 * @date 2023-08-29 0.1 23赛季定稿
 * @date 2026.3.29 0.2 去除帧头标,适配vofa+串口调试软件
 *
 * @copyright USTC-RoboWalker (c) 2023
 *
 */

#ifndef DVC_SERIALPLOT_H
#define DVC_SERIALPLOT_H

/* Includes ------------------------------------------------------------------*/

#include "drv_uart.h"
#include "alg_basic.h"
#include <stdarg.h>

/* Exported macros -----------------------------------------------------------*/

// 串口绘图单条指令最大长度
#define SERIALPLOT_RX_VARIABLE_ASSIGNMENT_MAX_LENGTH (100)

/* Exported types ------------------------------------------------------------*/

/**
 * @brief 是否开启校验和
 *
 */
enum Enum_Serialplot_Checksum_8
{
    Serialplot_Checksum_8_DISABLE = 0,
    Serialplot_Checksum_8_ENABLE,
};

/**
 * @brief 串口绘图传输数据类型
 *
 */
enum Enum_Serialplot_Data_Type
{
    Serialplot_Data_Type_UINT8 = 0,
    Serialplot_Data_Type_UINT16,
    Serialplot_Data_Type_UINT32,
    Serialplot_Data_Type_INT8,
    Serialplot_Data_Type_INT16,
    Serialplot_Data_Type_INT32,
    Serialplot_Data_Type_FLOAT,
    Serialplot_Data_Type_DOUBLE,
};

/**
 * @brief Specialized, 串口绘图工具, 最多支持32个通道
 *
 */
class Class_Serialplot
{
public:
    void Init(UART_HandleTypeDef *huart,
              Enum_Serialplot_Checksum_8 __Checksum_8 = Serialplot_Checksum_8_ENABLE,
              uint8_t __Rx_Variable_Assignment_Num = 0,
              char **__Rx_Variable_Assignment_List = NULL,
              Enum_Serialplot_Data_Type __Data_Type = Serialplot_Data_Type_FLOAT);

    inline int8_t Get_Variable_Index();

    inline float Get_Variable_Value();

    template <typename... Args>
    inline void Set_Data(const Args *...args);

    void UART_RxCpltCallback(uint8_t *Rx_Data, uint16_t Length);

    void TIM_1ms_Write_PeriodElapsedCallback();

    uint8_t JustFloat_Output();

    inline uint32_t Get_Tx_Busy_Skip_Count() const;

    uint8_t ROSdata_Output();


protected:
    // 初始化相关常量

    // 绑定的UART
    Struct_UART_Manage_Object *UART_Manage_Object = nullptr;
    // 是否开启校验和
    Enum_Serialplot_Checksum_8 Checksum_8 = Serialplot_Checksum_8_DISABLE;
    // 接收指令字典的数量
    uint8_t Rx_Variable_Num = 0;
    // 接收指令字典列表指针
    char **Rx_Variable_List = nullptr;
    // 串口绘图数据类型
    Enum_Serialplot_Data_Type Tx_Data_Type = Serialplot_Data_Type_FLOAT;

    // 常量

    // 内部变量

    // 需要绘图的各个变量数据地址
    const void *Data[32];
    // 当前发送的数据长度, 等价于新数据偏移量
    uint8_t Data_Number = 0;
    // 当前接收的指令在指令字典中的编号
    int8_t Variable_Index = 0;
    // 当前接收的指令在指令字典中的值
    float Variable_Value = 0.0f;
    uint32_t Tx_Busy_Skip_Count = 0;

    // 读变量

    // 写变量

    // 读写变量

    // 内部函数

    void Data_Process(uint16_t Length);

    uint8_t _Judge_Variable_Name(uint16_t Length);

    void _Judge_Variable_Value(uint16_t Length, int flag);

    void Output();
};

/* Exported variables --------------------------------------------------------*/

/* Exported function declarations --------------------------------------------*/

/**
 * @brief 获取当前接收的指令在指令字典中的编号
 *
 * @return int8_t 当前接收的指令在指令字典中的编号
 */
inline int8_t Class_Serialplot::Get_Variable_Index()
{
    return (Variable_Index);
}

/**
 * @brief 获取当前接收的指令在指令字典中的值
 *
 * @return float 当前接收的指令在指令字典中的值
 */
inline float Class_Serialplot::Get_Variable_Value()
{
    return (Variable_Value);
}

inline uint32_t Class_Serialplot::Get_Tx_Busy_Skip_Count() const
{
    return Tx_Busy_Skip_Count;
}

/**
 * @brief 添加被发送的数据，通道数量由编译器从实参个数自动推导
 *
 * @tparam Args 参数类型包，编译器从实参自动推导
 * @param args 每个数据的指针
 */
template <typename... Args>
inline void Class_Serialplot::Set_Data(const Args *...args)
{
    static_assert(sizeof...(Args) <= 32, "Class_Serialplot supports at most 32 channels");
    const void *ptrs[] = {static_cast<const void *>(args)...};
    const uint8_t n = sizeof...(Args);
    for (int i = 0; i < n; i++)
    {
        Data[i] = ptrs[i];
    }
    Data_Number = n;
}

#endif

