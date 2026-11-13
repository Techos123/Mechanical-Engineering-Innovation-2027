# Odom1lite OPS V2 串口协议封装模块：架构与逐行代码详解

> 讲解对象：`Code/Module/OPS/dvc_ops.h]]（168 行）与 `Code/Module/OPS/dvc_ops.cpp]]（274 行）。
> 文档日期：2026-11-13。
> 工程位置：`D:/EI]]，STM32F407 + FreeRTOS + HAL 1.8.5。
> 核对方式：只读静态阅读 + 独立脚本复核（CRC 表逐项、CRC 参数、示例帧、解析器等价仿真）。**未编译、未上机、未修改任何源码。**

---

## 0 结论摘要

| 维度 | 结论 |
| --- | --- |
| 代码完整性 | 声明与定义一一对应；头文件 168 行只有 4 个 inline getter 组、1 个完整快照接口、1 个发送接口和 4 个便捷封装；源文件 274 行实现了 CRC、解析、解码、在线检测与组帧 |
| 协议一致性 | 帧格式为 `AA 55 02 TYPE LEN PAYLOAD CRC16(小端) A5]]，`LEN]] 为载荷长度，整帧 `LEN + 8]] 字节；遥测 38 B、ACK 16 B、命令 15 B、状态帧最长 263 B |
| CRC | 256 项查表与 0x1021 生成多项式逐项吻合；CRC 参数等价 CRC-16/CCITT-FALSE，''123456789'' 校验值 0x29B1 与标准一致 |
| 解析健壮性 | 帧头/类型/长度/帧尾/CRC 任一不匹配都只丢 1 字节重新同步；仿真覆盖垃圾前缀、拆包、坏 CRC、0xAA 洪水、最长状态帧，未发现越界或死循环 |
| 并发模型 | 接收与解码在 DMA IDLE 中断上下文；任务通过 PRIMASK 临界区复制整帧快照；发送在任务上下文组帧后交 DMA，用 HAL 的 `gState]] 作为发送互斥 |
| 接入状态 | **模块已编译进工程，但尚未在 `robot.cpp]] 中实例化、未接接收回调、未调度 100 ms 存活检查**，上电后不会工作；接入方法见第 7 章 |
| 主要风险 | `Get_Status()]] 与三次 getter 之间可能混帧；`Send_Command()]] 依赖"同一任务调用"；ACK 只保留最后一帧；100 ms 存活窗口与设备发送周期强耦合；接收缓冲区没有显式容量断言 |

**一句话总结**：这是一个职责清晰的"协议适配层"——不碰硬件配置、不动态分配内存、不依赖 RTOS，把 OPS V2 的字节流收敛成"一帧遥测快照 + 一帧 ACK 快照 + 在线状态 + 命令发送"四件事。

---

## 1 模块概览

### 1.1 一句话定位

`Class_OPS]] 把 Odom1lite OPS V2 里程计的串口字节流，转换为上层可直接使用的**世界坐标位置、航向、车体系速度/加速度**，并提供在线检测和四条配置命令。

它不负责：串口初始化、波特率/引脚配置、DMA 配置、FreeRTOS 任务创建、控制算法。这些分别属于 `drv_uart]]、STM32CubeMX 生成的 `usart.c]] 和 `crt_mw]] 底盘类。

### 1.2 两个文件

| 文件 | 行数 | 职责 |
| --- | --- | --- |
| `dvc_ops.h]] | 168 | 协议常量（类型码、命令码、ACK 状态码）、两个数据快照结构体、`Class_OPS]] 接口声明、inline getter |
| `dvc_ops.cpp]] | 274 | CRC16 查表与计算、中断安全快照模板、帧同步状态机、遥测/ACK 解码、100 ms 在线检测、命令组帧与发送 |

两个文件的包含关系：

```text
dvc_ops.cpp
   └── #include "dvc_ops.h"        (dvc_ops.cpp:1)
          └── #include "drv_uart.h" (dvc_ops.h:8)
                 ├── stm32f4xx_hal.h
                 ├── usart.h
                 └── <string.h>
]]

注意：`dvc_ops.h]] 不直接包含 HAL 头文件，而是通过 `drv_uart.h]] 间接获得 `UART_HandleTypeDef]]、`Struct_UART_Manage_Object]]、`UART_Send_Data]] 和定长整数类型。这使模块的"硬件依赖面"只有驱动层一个入口。

### 1.3 依赖与分层边界

```text
┌───────────────────────────────────────────────────────────────┐
│ 应用层                                                         │
│   Code/App/robot.cpp（组合根，main.c:103 调用 Robot_Init）      │
│   Code/App/Chassis/Mecanum_for_42/crt_mw.*（持有 Class_OPS*）   │
└───────────────────────────┬───────────────────────────────────┘
                            │ 只调用公开接口
┌───────────────────────────▼───────────────────────────────────┐
│ 设备协议层                                                     │
│   Code/Module/OPS/dvc_ops.*                                    │
│   帧同步 / CRC / 解码 / 组帧 / 在线状态                         │
└───────────────────────────┬───────────────────────────────────┘
                            │ 只依赖 drv_uart.h
┌───────────────────────────▼───────────────────────────────────┐
│ BSP 驱动层                                                     │
│   Code/BSP/Driver/UART/drv_uart.*                              │
│   管理对象表 / DMA IDLE 接收 / 回调分发 / 接收重启              │
└───────────────────────────┬───────────────────────────────────┘
                            │ HAL API
┌───────────────────────────▼───────────────────────────────────┐
│ HAL + CMSIS                                                    │
│   stm32f4xx_hal_uart.c / stm32f4xx_hal_dma.c / core_cm4.h      │
└───────────────────────────────────────────────────────────────┘
]]

依赖方向自上而下，`dvc_ops]] 不知道底盘、PID、电机的存在；底盘也不知道帧格式，只使用 `Get_Telemetry_Data()]] 等接口。这种拆分让"换串口/换波特率"只需要改接线与初始化，"换协议版本"只需要改一个文件。

### 1.4 六个关键设计决定

| 设计 | 代码证据 | 带来的效果 | 代价 |
| --- | --- | --- | --- |
| 不配置硬件，只绑定驱动管理对象 | `dvc_ops.cpp:71]] | 串口可复用、可在任意已注册 UART 上工作 | `Init()]] 必须依赖外部先调用 `UART_Init()]] |
| 逐字节推入 + 线性重同步 | `dvc_ops.cpp:97-104]]、`107-164]] | 抗噪、抗拆包、单次突发可含多帧 | 最坏 O(n²) 次 `memmove]]（n ≤ 263） |
| 中断内解析，任务读快照 | `dvc_ops.cpp:172-211]]、`81-89]] | 不排队、无动态内存、延迟低 | 快照有"最后一次成功帧"语义，不保证新鲜 |
| 单缓冲覆盖，不保留历史 | `dvc_ops.h:98-99]] | RAM 固定 32 B + 8 B | 上层两次读取之间可能跨帧，需要一次取整帧 |
| 命令发送返回 HAL 状态，ACK 异步 | `dvc_ops.cpp:233-274]] | 不阻塞发送任务 | 执行结果要上层自己匹配 ACK |
| 无 RTOS 依赖、无堆分配、可重入读写分离 | `dvc_ops.cpp:58-66]] | 可在中断和任务上下文安全使用 | 依赖 PRIMASK 关中断，临界区不能过长 |

---

## 2 系统架构

### 2.1 分层与调用方向

模块在运行时的调用方向只有三条：

1. **接收方向**：DMA 中断 → `HAL_UARTEx_RxEventCallback]] → 驱动回调函数指针 → `Class_OPS::UART_RxCpltCallback]] → 解析 → 写快照。
2. **发送方向**：任务 → `Class_OPS::Send_Command]] → `UART_Send_Data]] → `HAL_UART_Transmit_DMA]] → DMA 异步发送。
3. **周期方向**：任务/定时器 → `Class_OPS::TIM_100ms_Alive_PeriodElapsedCallback]] → 比较序号 → 置在线/离线。

### 2.2 对象生命周期

```text
定义（全局/静态对象）
   │  成员默认初始化：Data_Telemetry{} / Data_ACK{} / OPS_Status=DISABLE
   ▼
Init(&huart)                      ← 只绑定 UART 管理对象、清状态，不启动接收
   │
UART_Init(&huart, 回调, 512)      ← 外部启动 DMA + IDLE 接收，从此开始进数据
   │
循环运行：中断解析 / 任务读快照 / 任务发命令 / 100 ms 检查
   │
（本模块无析构、无停止接口；对象必须与程序同生命周期）
]]

约束来源是头文件注释（`dvc_ops.h:64-65]]）：本对象需持续存活并独占绑定串口；发送接口由同一任务调用；`Init]] 应在通信启动前调用。

### 2.3 运行上下文

| 上下文 | 进入点 | 执行内容 | 关键约束 |
| --- | --- | --- | --- |
| DMA/IDLE 中断 | `HAL_UARTEx_RxEventCallback]] → `UART_OPS_Call_Back]] → `UART_RxCpltCallback]] | 逐字节入缓冲、帧同步、CRC、解码、写快照、置在线 | 必须短小；不做阻塞、不调用 RTOS API |
| 定时器中断或任务 | `TIM_100ms_Alive_PeriodElapsedCallback]] | 比较遥测序号，决定在线/离线 | 内部关中断，只做两次比较 |
| 任务 | `Send_Command]] 及其封装 | 组 15 字节帧、启动 DMA | 同一时刻只能有一个发送者 |
| 任务 | `Get_Telemetry_Data]] / `Get_ACK_Data]] | 临界区内复制 32 B / 8 B | 临界区极短，但不能嵌套大段逻辑 |
| 任意 | `Get_Status]] / 各 inline getter | 读 volatile 状态或复制快照 | 单字节状态原子；数据 getter 各自成帧 |

### 2.4 接收数据流

```text
OPS 设备 ──921600/8N1──▶ USART1 RX ──DMA──▶ UART1_Manage_Object.Rx_Buffer[512]
                                                     │
                               IDLE 或传输完成中断 ◀─┘
                                        │
                       HAL_UARTEx_RxEventCallback(huart, Size)
                                        │ uart_object->Callback_Function(Rx_Buffer, Size)
                                        ▼
                       Class_OPS::UART_RxCpltCallback(Buffer, Length)
                                        │ 逐字节
                                        ▼
             Rx_Buffer[263] ──▶ Try_Process_Frame() ──▶ 长度/CRC 检查 ──▶ Data_Process()
                                        │                                   │
                                        │                        ┌──────────┴──────────┐
                                        ▼                        ▼                     ▼
                                 重同步：丢 1 字节          Data_Telemetry        Data_ACK
                                                                  │
                                                    序号前进 → OPS_Status = ENABLE
                                                                  │
                                              Get_Telemetry_Data()（PRIMASK 快照）
                                                                  │
                                                            底盘控制环
]]

### 2.5 发送数据流

```text
任务上下文
  Send_Command(Command, Value)
        │ ① 检查 UART 管理对象、UART_Handler、hdmatx 非空
        │ ② 白名单校验命令码
        │ ③ 检查 huart->gState == HAL_UART_STATE_READY
        │ ④ 组 15 字节帧到成员 Tx_Buffer
        │ ⑤ CRC_16 覆盖 Tx_Buffer[2..11]
        ▼
  UART_Send_Data() ──▶ HAL_UART_Transmit_DMA()
                              │ 立即返回 HAL_OK / HAL_BUSY / HAL_ERROR
                              ▼
                     DMA 异步搬运 Tx_Buffer（期间禁止改写）
                              │ 传输完成中断
                              ▼
                     HAL 将 gState 恢复 READY（下一条命令才允许）
]]

### 2.6 在线状态机

```text
              Init()：OPS_Status = DISABLE
                        │
                        ▼
              ┌───────────────────┐
              │      DISABLE      │
              │ 默认 / 掉线 / 停流 │
              └─────────┬─────────┘
                        │ 收到"序号前进"的遥测帧（中断内）
                        ▼
              ┌───────────────────┐
              │      ENABLE       │
              │ 设备正在持续发帧   │
              └─────────┬─────────┘
                        │ 100 ms 检查：序号与上次相同
                        ▼
                    DISABLE
]]

两个方向的判定依据不同：

- **置 ENABLE**：`Data_Process]] 比较新帧序号与旧快照序号，不同即认为设备在推进（`dvc_ops.cpp:192-197]]）。重复帧、CRC 错帧不会置位。
- **置 DISABLE**：`TIM_100ms_Alive_PeriodElapsedCallback]] 比较快照序号与 `Last_Alive_Sequence]]，一个检查周期内没有变化就判离线（`dvc_ops.cpp:213-231]]）。

检测延迟推导：设最后一次有效帧在 `t0]] 到达，检查周期 100 ms。最坏情况下 `t0]] 紧跟某次检查之后，则 `t0+100 ms]] 的检查仍看到新序号（保持在线），`t0+200 ms]] 的检查才判定离线。因此**离线检测延迟在 100～200 ms 之间**；恢复延迟则是"下一帧到达即恢复"。

### 2.7 缓冲区与所有权

| 缓冲区 | 定义位置 | 容量 | 写入者 | 读取者 | 说明 |
| --- | --- | --- | --- | --- | --- |
| 驱动接收缓冲 | `drv_uart.h:44]]（`UART_BUFFER_SIZE]]） | 512 B | DMA | UART 中断服务 | 一次 IDLE 突发的原始数据 |
| 协议重组缓冲 | `dvc_ops.h:104]] | 263 B | 中断 | 中断 | 未消费字节流；263 = 8 + 255（最大帧） |
| 遥测快照 | `dvc_ops.h:98]] | 32 B | 中断 | 任务 | 最新一帧有效遥测 |
| ACK 快照 | `dvc_ops.h:99]] | 8 B | 中断 | 任务 | 最新一帧有效 ACK |
| 发送缓冲 | `dvc_ops.h:106]] | 15 B | 任务 | DMA | 命令帧；DMA 完成前不可改写 |

所有权规则：

- 驱动缓冲归 `drv_uart]] 所有，回调只借用指针和长度，返回后即可被下一次 DMA 覆盖；因此 OPS 必须在回调内把字节复制走（它正是逐字节复制）。
- 协议重组缓冲只被 UART 中断读写，任务从不访问，所以不需要临界区。
- 两个快照被中断写、任务读，必须通过 PRIMASK 临界区复制。
- 发送缓冲只在任务里写，DMA 在读，用 `gState]] 保证不会在 DMA 进行中改写。

### 2.8 与 `drv_uart]] 的契约

1. **初始化顺序**：先 `OPS.Init(&huart)]]，再 `UART_Init(&huart, 回调, 长度)]]。`OPS.Init]] 只查询管理对象（`drv_uart.cpp:122-129]]），不启动接收；`UART_Init]] 才真正启动 `HAL_UARTEx_ReceiveToIdle_DMA]]（`drv_uart.cpp:138-149]]）。
2. **回调签名**：`void (*)(uint8_t *, uint16_t)]]（`drv_uart.h:35]]）。回调在 `HAL_UARTEx_RxEventCallback]] 里被调用，上下文是中断（`drv_uart.cpp:234-245]]）。
3. **一次回调 = 一次 IDLE 突发**：驱动关闭了 DMA 半传输中断，只处理 IDLE 与传输完成（`drv_uart.cpp:101-111]]）。因此 `Length]] 小于 512 时通常正好是一帧；多帧粘连时一次回调可能包含多帧，OPS 的逐字节循环正是为此设计。
4. **缓冲区长度**：驱动程序不校验 `Rx_Buffer_Length]] 是否超过 `UART_BUFFER_SIZE]]（512），接入时应传 512。
5. **管理对象表**：`UART_Get_Manage_Object]] 按 `huart->Instance]] 查表（`drv_uart.cpp:41-77]]），表内只有 USART1/2/3、UART4/5、USART6；UART7/UART10 被注释掉（`drv_uart.cpp:31-32]]）。
6. **当前硬件配置**：`usart.c:46-53]] 把 USART1 配成 921600/8N1，`usart.c:120-146]] 与 `usart.c:228-279（中断向量）]] 配好了 DMA2 Stream2/Stream7；`stm32f4xx_it.c:200-209]] 有 USART1_IRQHandler。也就是说 **OPS 的物理通道已经具备，缺的只是软件接线**。

<!-- END -->
