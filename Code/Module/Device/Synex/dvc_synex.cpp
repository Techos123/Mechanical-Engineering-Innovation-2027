/**
 * @file dvc_synex.cpp
 * @author Techos(3069104675@qq.com)
 * @brief 串口绘图
 * @version 0.1
 * @date 2023-08-29 0.1 23赛季定稿
 * @date 2026.3.29 0.2 去除帧头标,适配vofa+串口调试软件
 *
 * @copyright USTC-RoboWalker (c) 2023
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "dvc_synex.h"

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* Private function declarations ---------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/

/**
 * @brief 串口绘图初始化
 *
 * @param __huart 指定的UART
 * @param __Checksum_8 是否启用8位校验和, 默认不启用
 * @param __Rx_Variable_Assignment_Num 接收指令字典的数量
 * @param __Rx_Variable_Assignment_List 接收指令字典列表
 * @param __Data_Type 传输数据类型, 默认float
 */
void Class_Serialplot::Init(UART_HandleTypeDef *huart,
                            Enum_Serialplot_Checksum_8 __Checksum_8,
                            uint8_t __Rx_Variable_Assignment_Num,
                            char **__Rx_Variable_Assignment_List,
                            Enum_Serialplot_Data_Type __Data_Type)
{
    // 由驱动统一完成“句柄 -> 管理对象”的查找（含空指针判断）
    UART_Manage_Object = UART_Get_Manage_Object(huart);
    if (UART_Manage_Object == nullptr)
    {
        return;
    }

    Checksum_8 = __Checksum_8;
    Rx_Variable_Num = __Rx_Variable_Assignment_Num;
    Rx_Variable_List = __Rx_Variable_Assignment_List;
    Tx_Data_Type = __Data_Type;
}

/**
 * @brief UART通信接收回调函数
 *
 * @param Rx_Data 接收的数据
 * @param Length 接收数据长度(字节数)
 */
void Class_Serialplot::UART_RxCpltCallback(uint8_t *Rx_Data, uint16_t Length)
{
    Data_Process(Length);
}

/**
 * @brief TIM定时器中断增加数据到发送缓冲区
 *
 */
void Class_Serialplot::TIM_1ms_Write_PeriodElapsedCallback()
{
    Output();

    size_t data_length = 0;
    if (Checksum_8 == Serialplot_Checksum_8_ENABLE)
    {
        data_length++;
    }

    switch (Tx_Data_Type)
    {
    case (Serialplot_Data_Type_UINT8):
    {
        data_length += Data_Number * sizeof(uint8_t);

        break;
    }
    case (Serialplot_Data_Type_UINT16):
    {
        data_length += Data_Number * sizeof(uint16_t);

        break;
    }
    case (Serialplot_Data_Type_UINT32):
    {
        data_length += Data_Number * sizeof(uint32_t);

        break;
    }
    case (Serialplot_Data_Type_INT8):
    {
        data_length += Data_Number * sizeof(int8_t);

        break;
    }
    case (Serialplot_Data_Type_INT16):
    {
        data_length += Data_Number * sizeof(int16_t);

        break;
    }
    case (Serialplot_Data_Type_INT32):
    {
        data_length += Data_Number * sizeof(int32_t);

        break;
    }
    case (Serialplot_Data_Type_FLOAT):
    {
        data_length += Data_Number * sizeof(float);

        break;
    }
    case (Serialplot_Data_Type_DOUBLE):
    {
        data_length += Data_Number * sizeof(double);

        break;
    }
    }

    // 没开DMA所以要用IT
    HAL_UART_Transmit_IT(UART_Manage_Object->UART_Handler, UART_Manage_Object->Tx_Buffer, data_length);
}

/**
 * @brief 按VOFA+ JustFloat协议发送浮点通道数据
 *
 * 协议格式: Set_Data注册的float数组(小端) + 0x00 0x00 0x80 0x7f
 *
 * @return uint8_t HAL状态
 */
uint8_t Class_Serialplot::JustFloat_Output()
{
    if (UART_Manage_Object == NULL || Data_Number == 0)
    {
        return HAL_ERROR;
    }

    // Set_Data中注册的数据按float通道进行打包
    uint16_t payload_length = Data_Number * sizeof(float);
    // 协议长度 = payload + JustFloat帧尾(4B)
    uint16_t frame_length = payload_length + 4;

    if (frame_length > UART_BUFFER_SIZE)
    {
        return HAL_ERROR;
    }

    // DMA使用共享缓冲区，必须在写缓冲区之前确认上一帧已经结束。
    uint32_t state = UART_Manage_Object->UART_Handler->gState;
    if (state == HAL_UART_STATE_BUSY_TX || state == HAL_UART_STATE_BUSY_TX_RX)
    {
        Tx_Busy_Skip_Count++;
        return HAL_BUSY;
    }

    uint8_t *tmp_buffer = UART_Manage_Object->Tx_Buffer;

    // 仅清零帧长度范围，避免512字节全清（减少DMA冲突风险）
    memset(tmp_buffer, 0, frame_length);

    // 1) 填充float通道数据
    for (uint8_t i = 0; i < Data_Number; i++)
    {
        memcpy(tmp_buffer + i * sizeof(float), Data[i], sizeof(float));
    }

    // 2) 添加JustFloat帧尾: 0x00 0x00 0x80 0x7f
    tmp_buffer[payload_length + 0] = 0x00;
    tmp_buffer[payload_length + 1] = 0x00;
    tmp_buffer[payload_length + 2] = 0x80;
    tmp_buffer[payload_length + 3] = 0x7f;

    // 3) 启动DMA发送，BUSY_RX是接收DMA正常状态，不影响发送。
    HAL_StatusTypeDef hal_ret = HAL_UART_Transmit_DMA(UART_Manage_Object->UART_Handler, tmp_buffer, frame_length);
    return (uint8_t)hal_ret;
}


/**
 * @brief CRC-16/MODBUS 计算
 *
 * @param data 数据指针
 * @param length 数据长度(字节数)
 * @return uint16_t CRC-16/MODBUS 校验值
 */
static uint16_t CRC16_Modbus(uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < length; i++)
    {
        crc ^= data[i];
        for (uint8_t j = 0; j < 8; j++)
        {
            if (crc & 0x0001)
            {
                crc = (crc >> 1) ^ 0xA001;
            }
            else
            {
                crc >>= 1;
            }
        }
    }
    return crc;
}

/**
 * @brief 按ROS串口协议发送底盘速度数据(vx, vy, wz)
 *
 * 协议格式:
 *   帧头(0xAA 0x55) + 负载长度(13) + 序号(1B)
 *   + vx(float32小端) + vy(float32小端) + wz(float32小端)
 *   + CRC-16/MODBUS(小端)
 * 整帧固定18字节
 *
 * 使用 Set_Data() 注册的 Data[0]=vx, Data[1]=vy, Data[2]=wz
 *
 * @return uint8_t HAL状态码
 */
uint8_t Class_Serialplot::ROSdata_Output()
{
    if (UART_Manage_Object == NULL || Data_Number < 3)
    {
        return HAL_ERROR;
    }

    static uint8_t seq = 0;
    const uint16_t frame_length = 18;

    if (frame_length > UART_BUFFER_SIZE)
    {
        return HAL_ERROR;
    }

    uint8_t *tmp_buffer = UART_Manage_Object->Tx_Buffer;

    // 清零帧长度范围的发送缓冲区
    memset(tmp_buffer, 0, frame_length);

    // 1) 帧头: 0xAA 0x55
    tmp_buffer[0] = 0xAA;
    tmp_buffer[1] = 0x55;

    // 2) 负载长度: 固定13
    tmp_buffer[2] = 13;

    // 3) 序号: 每帧加1, uint8_t自动溢出回0
    tmp_buffer[3] = seq++;

    // 4) vx, vy, wz (float32 小端)
    memcpy(tmp_buffer + 4, Data[0], sizeof(float));
    memcpy(tmp_buffer + 8, Data[1], sizeof(float));
    memcpy(tmp_buffer + 12, Data[2], sizeof(float));

    // 5) CRC-16/MODBUS: 计算前16字节(帧头到wz), 不含CRC自身
    uint16_t crc = CRC16_Modbus(tmp_buffer, 16);
    tmp_buffer[16] = crc & 0xFF;         // CRC低字节
    tmp_buffer[17] = (crc >> 8) & 0xFF;  // CRC高字节

    // 6) DMA发送
    uint32_t state = UART_Manage_Object->UART_Handler->gState;
    if (state == HAL_UART_STATE_BUSY_TX || state == HAL_UART_STATE_BUSY_TX_RX)
    {
        return HAL_BUSY;
    }
    HAL_StatusTypeDef hal_ret = HAL_UART_Transmit_DMA(UART_Manage_Object->UART_Handler, tmp_buffer, frame_length);
    return (uint8_t)hal_ret;
}

/**
 * @brief 数据处理过程
 * @param Length 接收数据长度
 */
void Class_Serialplot::Data_Process(uint16_t Length)
{
    int flag;
    flag = _Judge_Variable_Name(Length);
    _Judge_Variable_Value(Length, flag);
}

/**
 * @brief 判断指令变量名
 *
 * @param Length 接收数据长度
 * @return uint8_t 指令数值位置的指针, 也就是"variable=value\r"中v的坐标
 */
uint8_t Class_Serialplot::_Judge_Variable_Name(uint16_t Length)
{
    // 临时存储变量名
    char tmp_variable_name[SERIALPLOT_RX_VARIABLE_ASSIGNMENT_MAX_LENGTH];
    // 等号位置标记
    int flag;

    // 记录变量名并标记等号位置
    for (flag = 0; UART_Manage_Object->Rx_Buffer[flag] != '=' && flag < Length && UART_Manage_Object->Rx_Buffer[flag] != 0; flag++)
    {
        tmp_variable_name[flag] = UART_Manage_Object->Rx_Buffer[flag];
    }
    tmp_variable_name[flag] = 0;

    // 比对是否在列表中
    for (int i = 0; i < Rx_Variable_Num; i++)
    {
        // 如果在则标记变量名编号
        if (strcmp(tmp_variable_name, (char *)((int)Rx_Variable_List + SERIALPLOT_RX_VARIABLE_ASSIGNMENT_MAX_LENGTH * i)) == 0)
        {
            Variable_Index = i;
            return (flag + 1);
        }
    }
    // 如果变量名不在则-1
    Variable_Index = -1;
    return (flag + 1);
}

/**
 * @brief 判断指令变量数值
 *
 * @param Length 接收数据长度
 * @param flag 指令数值位置的指针
 */
void Class_Serialplot::_Judge_Variable_Value(uint16_t Length, int flag)
{
    // 小数点位置, 是否有负号
    int tmp_dot_flag, tmp_sign_coefficient, i;

    tmp_dot_flag = 0;
    tmp_sign_coefficient = 1;
    Variable_Value = 0.0f;

    // 列表里没有, 没必要比对直接返回
    if (Variable_Index == -1)
    {
        return;
    }

    // 判断是否有负号
    if (UART_Manage_Object->Rx_Buffer[flag] == '-')
    {
        tmp_sign_coefficient = -1;
        flag++;
    }

    // 计算值并注意小数点是否存在及其位置
    for (i = flag; UART_Manage_Object->Rx_Buffer[i] != '\r' && i < Length && UART_Manage_Object->Rx_Buffer[flag] != 0; i++)
    {
        if (UART_Manage_Object->Rx_Buffer[i] == '.')
        {
            tmp_dot_flag = i;
        }
        else
        {
            Variable_Value = Variable_Value * 10.0f + (UART_Manage_Object->Rx_Buffer[i] - '0');
        }
    }

    // 如果有小数点则考虑
    if (tmp_dot_flag != 0)
    {
        Variable_Value /= pow(10.0f, i - tmp_dot_flag - 1.0f);
    }

    Variable_Value *= tmp_sign_coefficient;
}

/**
 * @brief 串口绘图数据输出到UART发送缓冲区
 *
 */
void Class_Serialplot::Output()
{
    uint8_t *tmp_buffer = UART_Manage_Object->Tx_Buffer;

    // 清除发送缓冲区
    memset(tmp_buffer, 0, UART_BUFFER_SIZE);

    // 填充数据
    if (Tx_Data_Type == Serialplot_Data_Type_UINT8 || Tx_Data_Type == Serialplot_Data_Type_INT8)
    {
        for (int i = 0; i < Data_Number; i++)
        {
            memcpy(tmp_buffer + i * sizeof(uint8_t), Data[i], sizeof(uint8_t));
        }

        if (Checksum_8 != Serialplot_Checksum_8_DISABLE)
        {
            tmp_buffer[Data_Number * sizeof(uint8_t)] = Basic_Math_Sum_8(tmp_buffer, Data_Number * sizeof(uint8_t));
        }
    }
    else if (Tx_Data_Type == Serialplot_Data_Type_UINT16 || Tx_Data_Type == Serialplot_Data_Type_INT16)
    {
        for (int i = 0; i < Data_Number; i++)
        {
            memcpy(tmp_buffer + i * sizeof(uint16_t), Data[i], sizeof(uint16_t));
        }

        if (Checksum_8 != Serialplot_Checksum_8_DISABLE)
        {
            tmp_buffer[Data_Number * sizeof(uint16_t)] = Basic_Math_Sum_8(tmp_buffer, Data_Number * sizeof(uint16_t));
        }
    }
    else if (Tx_Data_Type == Serialplot_Data_Type_UINT32 || Tx_Data_Type == Serialplot_Data_Type_INT32 || Tx_Data_Type == Serialplot_Data_Type_FLOAT)
    {
        for (int i = 0; i < Data_Number; i++)
        {
            memcpy(tmp_buffer + i * sizeof(uint32_t), Data[i], sizeof(uint32_t));
        }

        if (Checksum_8 != Serialplot_Checksum_8_DISABLE)
        {
            tmp_buffer[Data_Number * sizeof(uint32_t)] = Basic_Math_Sum_8(tmp_buffer, Data_Number * sizeof(uint32_t));
        }
    }
    else if (Tx_Data_Type == Serialplot_Data_Type_DOUBLE)
    {
        for (int i = 0; i < Data_Number; i++)
        {
            memcpy(tmp_buffer + i * sizeof(uint64_t), Data[i], sizeof(uint64_t));
        }

        if (Checksum_8 != Serialplot_Checksum_8_DISABLE)
        {
            tmp_buffer[Data_Number * sizeof(uint64_t)] = Basic_Math_Sum_8(tmp_buffer, Data_Number * sizeof(uint64_t));
        }
    }
}

