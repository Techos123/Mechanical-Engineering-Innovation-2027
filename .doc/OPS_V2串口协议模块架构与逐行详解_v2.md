# Odom1lite OPS V2 串口协议封装模块：架构与逐行代码详解

> **文件布局（2026-11-23 另存）**：本修订版另存为 `OPS_V2串口协议模块架构与逐行详解_v2.md`，原文档 `OPS_V2串口协议模块架构与逐行详解.md` 保持修订前内容。
> `dvc_ops.*` 源码本次**未改动**；文中与底盘相关的行号（`crt_mw.*`）以新实现 `crt_mw_v2.cpp` / `crt_mw_v2.h` 为准（见《麦克纳姆轮底盘 Mecanum_for_42 模块架构与逐行详解_v2.md》）。

> 讲解对象：`Code/Module/OPS/dvc_ops.h`（168 行）与 `Code/Module/OPS/dvc_ops.cpp`（274 行）。
> 文档日期：2026-11-13；**修订日期：2026-11-23**（同步 `robot.cpp` 已接入 OPS、底盘坐标约定更新）。
> 工程位置：`D:/EI`，STM32F407 + FreeRTOS + HAL 1.8.5。
> 核对方式：只读静态阅读 + 独立脚本复核（CRC 表逐项、CRC 参数、示例帧、解析器等价仿真）+ `Debug` 构建验证。**未上机。**

> **2026-11-23 修订要点**：本模块的代码未改动，但接入状态已变化——`robot.cpp` 已实例化 `Class_OPS` 并绑定 `huart1`（§7.1）。唯一遗留的接线缺口是 **100 ms 存活检测仍未调度**，导致 `OPS_Status` 永远停在初值 `ENABLE`。另外，底盘侧已按实测重做坐标约定：`+X` 指向车后、`+Y` 指向车左、航向俯视顺时针为正，本模块仍按"符号原样输出"设计，不做任何取反（§3.4）。

---

## 目录

- 0 结论摘要
- 1 模块概览
- 2 系统架构（分层、上下文、数据流、状态机、缓冲）
- 3 协议帧格式（由代码反推：帧头/类型/载荷/CRC/示例帧）
- 4 dvc_ops.h 逐行讲解
- 5 dvc_ops.cpp 逐行讲解（CRC、快照、解析、解码、在线检测、发送）
- 6 关键机制专讲（重同步、无锁快照、序号、DMA 所有权、CRC 覆盖）
- 7 集成与接线（当前仓库状态、建议代码、自检清单）
- 8 静态验证与数据（CRC 复核、解析器仿真、带宽、栈）
- 9 风险、限制与改进建议
- 10 附录（速查表、返回值、常量、行号索引、术语）

阅读建议：只想快速上手看第 0、3、7 章；要改代码看第 4、5、9 章；要核对协议看第 3、8 章。

---

## 0 结论摘要

| 维度 | 结论 |
| --- | --- |
| 代码完整性 | 声明与定义一一对应；头文件 168 行包含 4 个枚举、2 个结构体、1 个类接口和 13 个 inline 函数；源文件 274 行实现了 CRC、帧同步、解码、在线检测与组帧 |
| 协议一致性 | 帧格式为 `AA 55 02 TYPE LEN PAYLOAD CRC16(小端) A5`，`LEN` 为载荷长度，整帧 `LEN + 8` 字节；遥测 38 B、ACK 16 B、命令 15 B、状态帧最长 263 B |
| CRC | 256 项查表与 0x1021 生成多项式逐项吻合；CRC 参数等价 CRC-16/CCITT-FALSE，“123456789” 校验值 0x29B1 与标准一致 |
| 解析健壮性 | 帧头/类型/长度/帧尾/CRC 任一不匹配都只丢 1 字节重新同步；仿真覆盖垃圾前缀、拆包、坏 CRC、0xAA 洪水、最长状态帧，未发现越界或死循环 |
| 并发模型 | 接收与解码在 DMA IDLE 中断上下文；任务通过 PRIMASK 临界区复制整帧快照；发送在任务上下文组帧后交 DMA，用 HAL 的 `gState` 作为发送互斥 |
| 接入状态 | **已接入 `robot.cpp`**：实例化、`huart1` 绑定、底盘与两个任务均已接线；**仍缺 100 ms 存活检测调度**，所以"掉线"不会被识别（§7.1） |
| 主要风险 | `Get_Status()` 与三次 getter 之间可能混帧；`Send_Command()` 依赖"同一任务调用"；ACK 只保留最后一帧；100 ms 存活窗口与设备发送周期强耦合；接收缓冲区没有显式容量断言 |

**一句话总结**：这是一个职责清晰的"协议适配层"——不碰硬件配置、不动态分配内存、不依赖 RTOS，把 OPS V2 的字节流收敛成"一帧遥测快照 + 一帧 ACK 快照 + 在线状态 + 命令发送"四件事。

---

## 1 模块概览

### 1.1 一句话定位

`Class_OPS` 把 Odom1lite OPS V2 里程计的串口字节流，转换为上层可直接使用的**世界坐标位置、航向、车体系速度/加速度**，并提供在线检测和四条配置命令。

它不负责：串口初始化、波特率/引脚配置、DMA 配置、FreeRTOS 任务创建、控制算法。这些分别属于 `drv_uart`、STM32CubeMX 生成的 `usart.c` 和 `crt_mw` 底盘类。

### 1.2 两个文件

| 文件 | 行数 | 职责 |
| --- | --- | --- |
| `dvc_ops.h` | 168 | 协议常量（类型码、命令码、ACK 状态码）、两个数据快照结构体、`Class_OPS` 接口声明、inline getter |
| `dvc_ops.cpp` | 274 | CRC16 查表与计算、中断安全快照模板、帧同步状态机、遥测/ACK 解码、100 ms 在线检测、命令组帧与发送 |

两个文件的包含关系：

```text
dvc_ops.cpp
   └── #include "dvc_ops.h"        (dvc_ops.cpp:1)
          └── #include "drv_uart.h" (dvc_ops.h:8)
                 ├── stm32f4xx_hal.h
                 ├── usart.h
                 └── <string.h>
```

注意：`dvc_ops.h` 不直接包含 HAL 头文件，而是通过 `drv_uart.h` 间接获得 `UART_HandleTypeDef`、`Struct_UART_Manage_Object`、`UART_Send_Data` 和定长整数类型。这使模块的"硬件依赖面"只有驱动层一个入口。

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
```

依赖方向自上而下，`dvc_ops` 不知道底盘、PID、电机的存在；底盘也不知道帧格式，只使用 `Get_Telemetry_Data()` 等接口。这种拆分让"换串口/换波特率"只需要改接线与初始化，"换协议版本"只需要改一个文件。

### 1.4 六个关键设计决定

| 设计 | 代码证据 | 带来的效果 | 代价 |
| --- | --- | --- | --- |
| 不配置硬件，只绑定驱动管理对象 | `dvc_ops.cpp:71` | 串口可复用、可在任意已注册 UART 上工作 | `Init()` 必须依赖外部先调用 `UART_Init()` |
| 逐字节推入 + 线性重同步 | `dvc_ops.cpp:97-104`、`107-164` | 抗噪、抗拆包、单次突发可含多帧 | 最坏 O(n²) 次 `memmove`（n ≤ 263） |
| 中断内解析，任务读快照 | `dvc_ops.cpp:172-211`、`81-89` | 不排队、无动态内存、延迟低 | 快照有"最后一次成功帧"语义，不保证新鲜 |
| 单缓冲覆盖，不保留历史 | `dvc_ops.h:98-99` | RAM 固定 32 B + 8 B | 上层两次读取之间可能跨帧，需要一次取整帧 |
| 命令发送返回 HAL 状态，ACK 异步 | `dvc_ops.cpp:233-274` | 不阻塞发送任务 | 执行结果要上层自己匹配 ACK |
| 无 RTOS 依赖、无堆分配、可重入读写分离 | `dvc_ops.cpp:58-66` | 可在中断和任务上下文安全使用 | 依赖 PRIMASK 关中断，临界区不能过长 |

---

## 2 系统架构

### 2.1 分层与调用方向

模块在运行时的调用方向只有三条：

1. **接收方向**：DMA 中断 → `HAL_UARTEx_RxEventCallback` → 驱动回调函数指针 → `Class_OPS::UART_RxCpltCallback` → 解析 → 写快照。
2. **发送方向**：任务 → `Class_OPS::Send_Command` → `UART_Send_Data` → `HAL_UART_Transmit_DMA` → DMA 异步发送。
3. **周期方向**：任务/定时器 → `Class_OPS::TIM_100ms_Alive_PeriodElapsedCallback` → 比较序号 → 置在线/离线。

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
```

约束来源是头文件注释（`dvc_ops.h:64-65`）：本对象需持续存活并独占绑定串口；发送接口由同一任务调用；`Init` 应在通信启动前调用。

### 2.3 运行上下文

| 上下文 | 进入点 | 执行内容 | 关键约束 |
| --- | --- | --- | --- |
| DMA/IDLE 中断 | `HAL_UARTEx_RxEventCallback` → `UART_OPS_Call_Back` → `UART_RxCpltCallback` | 逐字节入缓冲、帧同步、CRC、解码、写快照、置在线 | 必须短小；不做阻塞、不调用 RTOS API |
| 定时器中断或任务 | `TIM_100ms_Alive_PeriodElapsedCallback` | 比较遥测序号，决定在线/离线 | 内部关中断，只做两次比较 |
| 任务 | `Send_Command` 及其封装 | 组 15 字节帧、启动 DMA | 同一时刻只能有一个发送者 |
| 任务 | `Get_Telemetry_Data` / `Get_ACK_Data` | 临界区内复制 32 B / 8 B | 临界区极短，但不能嵌套大段逻辑 |
| 任意 | `Get_Status` / 各 inline getter | 读 volatile 状态或复制快照 | 单字节状态原子；数据 getter 各自成帧 |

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
```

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
```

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
```

两个方向的判定依据不同：

- **置 ENABLE**：`Data_Process` 比较新帧序号与旧快照序号，不同即认为设备在推进（`dvc_ops.cpp:192-197`）。重复帧、CRC 错帧不会置位。
- **置 DISABLE**：`TIM_100ms_Alive_PeriodElapsedCallback` 比较快照序号与 `Last_Alive_Sequence`，一个检查周期内没有变化就判离线（`dvc_ops.cpp:213-231`）。

检测延迟推导：设最后一次有效帧在 `t0` 到达，检查周期 100 ms。最坏情况下 `t0` 紧跟某次检查之后，则 `t0+100 ms` 的检查仍看到新序号（保持在线），`t0+200 ms` 的检查才判定离线。因此**离线检测延迟在 100～200 ms 之间**；恢复延迟则是"下一帧到达即恢复"。

### 2.7 缓冲区与所有权

| 缓冲区 | 定义位置 | 容量 | 写入者 | 读取者 | 说明 |
| --- | --- | --- | --- | --- | --- |
| 驱动接收缓冲 | `drv_uart.h:44`（`UART_BUFFER_SIZE`） | 512 B | DMA | UART 中断服务 | 一次 IDLE 突发的原始数据 |
| 协议重组缓冲 | `dvc_ops.h:104` | 263 B | 中断 | 中断 | 未消费字节流；263 = 8 + 255（最大帧） |
| 遥测快照 | `dvc_ops.h:98` | 32 B | 中断 | 任务 | 最新一帧有效遥测 |
| ACK 快照 | `dvc_ops.h:99` | 8 B | 中断 | 任务 | 最新一帧有效 ACK |
| 发送缓冲 | `dvc_ops.h:106` | 15 B | 任务 | DMA | 命令帧；DMA 完成前不可改写 |

所有权规则：

- 驱动缓冲归 `drv_uart` 所有，回调只借用指针和长度，返回后即可被下一次 DMA 覆盖；因此 OPS 必须在回调内把字节复制走（它正是逐字节复制）。
- 协议重组缓冲只被 UART 中断读写，任务从不访问，所以不需要临界区。
- 两个快照被中断写、任务读，必须通过 PRIMASK 临界区复制。
- 发送缓冲只在任务里写，DMA 在读，用 `gState` 保证不会在 DMA 进行中改写。

### 2.8 与 `drv_uart` 的契约

1. **初始化顺序**：先 `OPS.Init(&huart)`，再 `UART_Init(&huart, 回调, 长度)`。`OPS.Init` 只查询管理对象（`drv_uart.cpp:122-129`），不启动接收；`UART_Init` 才真正启动 `HAL_UARTEx_ReceiveToIdle_DMA`（`drv_uart.cpp:138-149`）。
2. **回调签名**：`void (*)(uint8_t *, uint16_t)`（`drv_uart.h:35`）。回调在 `HAL_UARTEx_RxEventCallback` 里被调用，上下文是中断（`drv_uart.cpp:234-245`）。
3. **一次回调 = 一次 IDLE 突发**：驱动关闭了 DMA 半传输中断，只处理 IDLE 与传输完成（`drv_uart.cpp:101-111`）。因此 `Length` 小于 512 时通常正好是一帧；多帧粘连时一次回调可能包含多帧，OPS 的逐字节循环正是为此设计。
4. **缓冲区长度**：驱动程序不校验 `Rx_Buffer_Length` 是否超过 `UART_BUFFER_SIZE`（512），接入时应传 512。
5. **管理对象表**：`UART_Get_Manage_Object` 按 `huart->Instance` 查表（`drv_uart.cpp:41-77`），表内只有 USART1/2/3、UART4/5、USART6；UART7/UART10 被注释掉（`drv_uart.cpp:31-32`）。
6. **当前硬件配置**：`usart.c:46-53` 把 USART1 配成 921600/8N1；MSP 中 `usart.c:117-152` 配置了 USART1 的 RX/TX DMA（DMA2 Stream2 / Stream7，普通模式），`usart.c:155` 把 USART1 中断优先级设为 5；`stm32f4xx_it.c:200-209` 有 `USART1_IRQHandler`，`stm32f4xx_it.c:242-251`、`270-279` 有对应 DMA 中断。也就是说 **OPS 的物理通道已经具备，缺的只是软件接线**。

---

## 3 协议帧格式（由代码反推）

> 仓库内没有 OPS V2 协议手册。本章的帧结构、字段偏移和缩放系数**全部由 `dvc_ops` 的校验与组帧代码反推**，并用同一张 CRC 表复算验证。与厂家手册逐条核对时以手册为准；但"代码实际接受/发出的字节"就是下面这些。

### 3.1 通用帧结构

| 偏移 | 长度 | 字段 | 取值 | 说明 |
| --- | --- | --- | --- | --- |
| 0 | 1 | Header1 | 0xAA | 帧同步字节 1 |
| 1 | 1 | Header2 | 0x55 | 帧同步字节 2 |
| 2 | 1 | Version | 0x02 | 代码固定校验（`dvc_ops.cpp:115`） |
| 3 | 1 | Type | 0x01/0x10/0x11/0x12 | 数据类型，见 3.3 |
| 4 | 1 | Length | 0..255 | **载荷字节数**，不含帧头、CRC、帧尾 |
| 5 | Length | Payload | - | 见 3.4～3.7 |
| 5 + Length | 2 | CRC16 | 小端 | 覆盖 Version、Type、Length、Payload |
| 7 + Length | 1 | Tail | 0xA5 | 帧尾 |
| **合计** | **8 + Length** | | | |

整帧长度在代码中出现两处，含义相同：

- 接收侧：`const uint16_t Frame_Length = Payload_Length + 8U;`（`dvc_ops.cpp:147`）。
- 发送侧：固定 `Length = 7`，帧长 `sizeof(Tx_Buffer) = 15`（`dvc_ops.cpp:260`、`dvc_ops.h:106`）。

### 3.2 端序、对齐与结构体

- **多字节整数一律小端**：序号、7 个 int32 测量值、ACK 的 Value、CRC 都是低字节在前。代码用 `memcpy` 直接拷贝（`dvc_ops.cpp:153`、`182`、`203`、`206`、`261`、`263`、`265`），没有逐字节移位，因此**隐含要求目标机是小端**（STM32F4 满足）。
- **载荷不要求对齐**：载荷起点是 `&Rx_Buffer[5]`（`dvc_ops.cpp:174`），对 int32 是不对齐地址，所以代码先 `memcpy` 到对齐的局部 `int32_t Raw[7]` 再换算（`dvc_ops.cpp:181-182`），避免未对齐访问和严格别名问题。
- **结构体只在本机内存使用**：`Data_Telemetry` / `Data_ACK` 不直接强转到接收缓冲上，因此结构体内填充不影响协议解析。

### 3.3 类型、长度与帧长

| Type | 名称 | 方向 | LEN | 帧长 | 代码处理 |
| --- | --- | --- | --- | --- | --- |
| 0x01 | Telemetry 遥测 | 设备 → 主机 | 30 | 38 B | 完整解码 |
| 0x10 | Command 命令 | 主机 → 设备 | 7 | 15 B | 仅发送；接收解析器**不识别**该类型 |
| 0x11 | ACK 应答 | 设备 → 主机 | 8 | 16 B | 完整解码 |
| 0x12 | Status 状态 | 设备 → 主机 | 可变 0..255 | 8..263 B | 只校验长度/CRC，整帧跳过 |

遥测 `LEN = 30` 的构成是 `2 + 7 × 4 = 30`；ACK `LEN = 8` 是 `2 + 1 + 1 + 4 = 8`；命令 `LEN = 7` 是 `2 + 1 + 4 = 7`。

> 注意接收解析器没有 `0x10` 分支（`dvc_ops.cpp:126-141`）。设备正常不会主动发命令帧；如果设备回显命令帧，会被当作未知类型逐字节丢弃，不影响后续帧同步。

### 3.4 遥测载荷（LEN = 30）

| 载荷偏移 | 类型 | 字段 | 换算 | 单位 | 说明 |
| --- | --- | --- | --- | --- | --- |
| 0..1 | uint16 | Sequence | 原值 | 计数 | 设备每发一帧递增 1，16 位循环 |
| 2..5 | int32 | Global_X | ÷100 | mm | 世界系 X |
| 6..9 | int32 | Global_Y | ÷100 | mm | 世界系 Y |
| 10..13 | int32 | Yaw | ÷1000 | ° | 0.001° 分辨率 |
| 14..17 | int32 | Velocity_X | ÷1000 | mm/s | 车体系 X |
| 18..21 | int32 | Velocity_Y | ÷1000 | mm/s | 车体系 Y |
| 22..25 | int32 | Acceleration_X | ÷1000 | mm/s² | 车体系 X |
| 26..29 | int32 | Acceleration_Y | ÷1000 | mm/s² | 车体系 Y |

几点容易忽略的细节：

- **换算发生在 int32 → float 之后**：`static_cast<float>(Raw[i]) / 100.0f`（`dvc_ops.cpp:184-190`）。float 的 24 位尾数可以精确表示 |raw| ≤ 2²⁴ = 16,777,216 的整数，因此 X/Y 在 ±167.77 m 内保持 0.01 mm 分辨率，Yaw 在 ±16,777.216° 内保持 0.001° 分辨率；超出后低位被舍入，不会溢出。
- **Yaw 不做回绕**：模块原样输出设备值，没有折叠到 `[-180, 180)`。回绕处理在底盘侧（`crt_mw.cpp:91-103` 的 `Get_Shortest_Yaw_Error`）。
- **符号直接来自 int32**：没有额外取反或坐标旋转；**轴向与手性由上层（底盘）负责**。当前底盘实测约定为：车体前进使 `Global_X` 减小、车体左移使 `Global_Y` 增大，航向俯视顺时针为正（默认）。这些约定全部在 `crt_mw.cpp` 的两个常量里，不在本模块（详见《麦克纳姆轮底盘 Mecanum_for_42 模块架构与逐行详解》§3.1–§3.4）。
- **7 次除法**：M4F 单精度除法约 14 周期，100 Hz 下约 700 次/秒，开销可以忽略。

### 3.5 ACK 载荷（LEN = 8）

| 载荷偏移 | 类型 | 字段 | 说明 |
| --- | --- | --- | --- |
| 0..1 | uint16 | Sequence | 与对应命令帧的序号一致 |
| 2 | uint8 | Command | 被应答的命令码，转成 `Enum_OPS_Command` |
| 3 | uint8 | Status | `Enum_OPS_ACK_Status`，见下表 |
| 4..7 | uint32 | Value | 命令相关返回值；本模块不解释 |

| ACK Status | 值 | 含义 |
| --- | --- | --- |
| `OPS_ACK_Status_OK` | 0x00 | 成功 |
| `OPS_ACK_Status_Invalid_Parameter` | 0x01 | 参数非法 |
| `OPS_ACK_Status_Unsupported` | 0x02 | 不支持该命令 |
| `OPS_ACK_Status_Execution_Failed` | 0x03 | 执行失败 |

ACK 的 `Sequence` 是上层把"发送"与"执行结果"对应起来的唯一线索。模块只保留**最后一帧** ACK，见第 9 章风险 R3。

### 3.6 命令载荷（LEN = 7）与命令码

| 载荷偏移 | 类型 | 字段 | 说明 |
| --- | --- | --- | --- |
| 0..1 | uint16 | Sequence | 模块自动分配，从 0 开始，仅在 HAL_OK 后递增 |
| 2 | uint8 | Command | 见下表 |
| 3..6 | uint32 | Value | 参数；无参数命令填 0 |

| 命令码 | 枚举 | Value 含义 | 便捷封装 | 说明 |
| --- | --- | --- | --- | --- |
| 0x03 | `OPS_Command_Send_Period` | 上报周期，ms | `Set_Send_Period(uint32_t)` | `dvc_ops.h:151-154` |
| 0x09 | `OPS_Command_Reboot` | 忽略 | `Reboot()` | 重启设备 |
| 0x0E | `OPS_Command_Clear_Position` | 忽略 | `Clear_Position()` | 位置/航向清零 |
| 0x0F | `OPS_Command_Wheel_Diameter` | 轮径，mm | `Set_Wheel_Diameter(uint16_t)` | 参数按 uint16 传入，帧内仍占 4 字节 |

`Send_Command` 对命令码做白名单校验（`dvc_ops.cpp:240-249`），不在表内的值直接返回 `HAL_ERROR`，防止把非法枚举写进总线。

### 3.7 状态帧（Type = 0x12）

- 长度由第 5 字节 `LEN` 自行声明，解析器只要求 `Rx_Buffer[4] == Payload_Length` 且帧尾/CRC 正确（`dvc_ops.cpp:134-137`、`142-159`）。
- 校验通过后 `Data_Process` 的 switch 没有 `0x12` 分支，因此**整帧被跳过**，不改变任何状态。
- 这样做的目的写在 `dvc_ops.h:103`：用一个字节的 LEN 缓存"最大通用帧"，遇到未定义载荷的状态帧时可以按长度整帧跳过，而不是把载荷误当帧头。
- 代价：目前没有 API 能读到设备状态字节。如果以后需要温度/电压/错误码，需要在 `Struct_OPS_*` 中加结构体并补 `Data_Process` 分支。

### 3.8 CRC16 参数与覆盖范围

| 参数 | 值 | 说明 |
| --- | --- | --- |
| 标准名 | CRC-16/CCITT-FALSE | 与代码行为一致 |
| 宽度 | 16 | |
| 多项式 | 0x1021 | x¹⁶ + x¹² + x⁵ + 1，**非反射** |
| 初值 | 0xFFFF | `dvc_ops.cpp:46` |
| 输入/输出反射 | 否 / 否 | 表按 MSB-first 生成 |
| 结果异或 | 0x0000 | 直接返回 |
| 校验值（"123456789"） | **0x29B1** | 本文复算，与标准一致 |
| 覆盖范围 | Version + Type + Length + Payload | `dvc_ops.cpp:155` 的 `CRC_16(&Rx_Buffer[2], Frame_Length - 5U)` |
| 不覆盖 | AA 55、CRC 自身、A5 | 帧头/帧尾只做同步和定界 |
| 存放字节序 | 小端 | 低字节在 `Frame_Length-3`，高字节在 `Frame_Length-2` |
| 查表成本 | 256 × 2 B = 512 B Flash | `dvc_ops.cpp:8-41` |

查表法的更新公式（`dvc_ops.cpp:49-50`）：

```text
index = (crc >> 8) XOR byte
crc   = ((crc << 8) AND 0xFFFF) XOR table[index]
```

它的含义是：把当前 CRC 的高字节与输入字节异或得到表索引，左移 8 位后与表项异或，等价于"逐位 MSB-first 移位 + 多项式约简"的 8 次迭代。初值 0xFFFF、无反射、无输出异或，正好是 CCITT-FALSE 的定义。本文用 0x1021 重新生成 256 项表，与源码逐项比对，**256 项全部一致**；对 `"123456789"` 计算得到 `0x29B1`。

CRC 覆盖 Version/Type/Length 的意义：长度字段一旦被噪声改写，解析器会按错误长度等待或跳帧，仅靠帧尾无法发现；把这三个控制字段纳入 CRC，可以在长度错误时尽早丢弃并重新同步。

### 3.9 示例帧（按源码同一算法生成并复核）

#### 3.9.1 遥测帧（38 B）

```text
AA 55 02 01 1E 34 12 39 30 00 00 7B E5 FF FF 90 5F 01 00 DC 05 00 00 30 F8 FF FF 64 00 00 00 CE FF FF FF 8F E2 A5
```

| 字节 | 字段 | 原始值 | 换算 | 结果 |
| --- | --- | --- | --- | --- |
| `34 12` | Sequence | 0x1234 | - | 4660 |
| `39 30 00 00` | Global_X | 12345 | ÷100 | 123.45 mm |
| `7B E5 FF FF` | Global_Y | -6789 | ÷100 | -67.89 mm |
| `90 5F 01 00` | Yaw | 90000 | ÷1000 | 90.000° |
| `DC 05 00 00` | Velocity_X | 1500 | ÷1000 | 1.5 mm/s |
| `30 F8 FF FF` | Velocity_Y | -2000 | ÷1000 | -2.0 mm/s |
| `64 00 00 00` | Acceleration_X | 100 | ÷1000 | 0.1 mm/s² |
| `CE FF FF FF` | Acceleration_Y | -50 | ÷1000 | -0.05 mm/s² |
| `8F E2` | CRC16 | 0xE28F | 小端存放 | 覆盖 33 字节 |
| `A5` | Tail | - | - | 帧尾 |

#### 3.9.2 ACK 帧（16 B）

```text
AA 55 02 11 08 34 12 0E 00 00 00 00 00 1A 38 A5
```

`34 12` = Sequence 0x1234；`0E` = Clear_Position；`00` = OK；`00 00 00 00` = Value 0；`1A 38` = CRC16 0x381A。

#### 3.9.3 命令帧（15 B）

```text
Clear_Position, seq=0 : AA 55 02 10 07 00 00 0E 00 00 00 00 FD 64 A5
Wheel_Diameter=65,seq=1: AA 55 02 10 07 01 00 0F 41 00 00 00 E5 6E A5
```

`Clear_Position` 帧的 CRC 为 0x64FD；`Wheel_Diameter=65` 帧的 CRC 为 0x6EE5。命令帧的 LEN 固定为 `07`，Value 虽然只用到低 16 位，仍占满 4 字节。

### 3.10 协议元素 → 代码位置

| 协议元素 | 代码位置 |
| --- | --- |
| 帧头 AA 55、版本 02 | `dvc_ops.cpp:113-119` |
| 类型分派与 LEN 约定 | `dvc_ops.cpp:125-141` |
| LEN 一致性检查 | `dvc_ops.cpp:142-146` |
| 整帧长度 = LEN + 8 | `dvc_ops.cpp:147` |
| 帧尾 A5 与 CRC 校验 | `dvc_ops.cpp:152-159` |
| 遥测解码与换算 | `dvc_ops.cpp:177-199` |
| ACK 解码 | `dvc_ops.cpp:200-209` |
| 状态帧整帧跳过 | `dvc_ops.cpp:134-137` 与 `172-211` 无分支 |
| 命令组帧与 CRC | `dvc_ops.cpp:256-266` |
| 在线状态置位 | `dvc_ops.cpp:192-197` |
| 在线状态清除 | `dvc_ops.cpp:213-231` |

---

## 4 dvc_ops.h 逐行讲解

头文件的组织顺序是：**文件说明 → 守卫与依赖 → 四个枚举 → 两个数据结构 → 类声明（public / protected / 内部方法）→ inline 实现**。下面按行号顺序拆解。

### 4.1 文件说明、包含守卫与依赖（第 1–8 行）

```cpp
1 | /**
2 |  * @file dvc_ops.h
3 |  * @brief Odom1lite OPS V2 串口协议封装
4 |  */
5 | #ifndef DVC_OPS_H
6 | #define DVC_OPS_H
7 | 
8 | #include "drv_uart.h"
```

- **第 1–4 行**：Doxygen 文件头。第 3 行把模块定位为"Odom1lite OPS V2 串口协议封装"，这是判断协议版本、查找手册的唯一线索。
- **第 5–6 行**：标准包含守卫。工程里没有使用 `#pragma once`，与其他模块风格一致。
- **第 8 行**：唯一的依赖 `drv_uart.h`。它把 `UART_HandleTypeDef`、`Struct_UART_Manage_Object`、`UART_Send_Data`、`UART_Get_Manage_Object` 以及 HAL 头文件带进来；也正因如此，头文件里可以直接使用 `uint8_t` / `uint16_t` / `uint32_t`，但没有显式 `#include <stdint.h>`。如果以后要把本模块移植到没有 HAL 的环境，需要补上显式定长整数头文件。

### 4.2 在线状态枚举（第 10–14 行）

```cpp
10 | enum Enum_OPS_Status
11 | {
12 |   OPS_Status_DISABLE = 0,
13 |   OPS_Status_ENABLE,
14 | };
```

- **第 10 行**：`enum Enum_OPS_Status` 没有指定底层类型，按 C++ 规则底层类型是实现定义的整数类型（本工程为 `int`，4 字节）。
- **第 12 行**：`OPS_Status_DISABLE = 0`。语义不是"设备断电"，而是"**当前没有观察到遥测序号在推进**"：上电未收到帧、掉线、设备停发都会落在这里。
- **第 13 行**：`OPS_Status_ENABLE`。收到序号前进的遥测帧后立即置位。
- 该枚举被 `volatile Enum_OPS_Status OPS_Status` 使用（第 100 行）。4 字节对齐的读写在 Cortex-M4 上是单条 `LDR`/`STR`，不会撕裂；`volatile` 只保证每次访问都真正读写内存，不保证复合操作原子。本模块只做单次读或单次写，因此不需要额外临界区。

### 4.3 数据类型枚举（第 16–22 行）

```cpp
16 | enum Enum_OPS_Data_Type : uint8_t
17 | {
18 |   OPS_Data_Type_Telemetry = 0x01,
19 |   OPS_Data_Type_Command = 0x10,
20 |   OPS_Data_Type_ACK = 0x11,
21 |   OPS_Data_Type_Status = 0x12,
22 | };
```

- **第 16 行**：显式指定 `: uint8_t`，与协议"类型占 1 字节"一致，也避免默认 `int` 带来的 4 字节成员膨胀。
- **第 18 行**：`0x01` 遥测，设备 → 主机，LEN 固定 30。
- **第 19 行**：`0x10` 命令，主机 → 设备，LEN 固定 7。接收解析器的 switch 里**没有这一项**，因为设备不应主动发命令；若收到会走 `default` 丢弃。
- **第 20 行**：`0x11` ACK，设备 → 主机，LEN 固定 8。
- **第 21 行**：`0x12` 状态，设备 → 主机，长度由载荷首字节声明，本模块只校验后整帧跳过。
- 解析时直接 `switch (Rx_Buffer[3])`（第 126 行），`uint8_t` 会整型提升为 `int` 参与 switch，但枚举常量仍按 `uint8_t` 值比较，不会出现符号扩展问题。

### 4.4 命令码枚举（第 24–30 行）

```cpp
24 | enum Enum_OPS_Command : uint8_t
25 | {
26 |   OPS_Command_Send_Period = 0x03,
27 |   OPS_Command_Reboot = 0x09,
28 |   OPS_Command_Clear_Position = 0x0e,
29 |   OPS_Command_Wheel_Diameter = 0x0f,
30 | };
```

- **第 24 行**：命令码也显式 1 字节，和发送帧第 8 字节对应。
- **第 26 行**：`0x03` 设置上报周期，参数是毫秒数，对应 `Set_Send_Period()`。
- **第 27 行**：`0x09` 重启设备，无参数，对应 `Reboot()`。
- **第 28 行**：`0x0E` 位置清零，无参数，对应 `Clear_Position()`。
- **第 29 行**：`0x0F` 设置轮径，参数为毫米，对应 `Set_Wheel_Diameter()`（形参 uint16，帧内 uint32）。
- 这四个值是 `Send_Command()` 白名单的全部内容（第 240–249 行）。白名单与枚举重复书写，是有意的防御：调用方若把任意整数强转成 `Enum_OPS_Command`，白名单会拦住。

### 4.5 ACK 状态枚举（第 32–38 行）

```cpp
32 | enum Enum_OPS_ACK_Status : uint8_t
33 | {
34 |   OPS_ACK_Status_OK = 0x00,
35 |   OPS_ACK_Status_Invalid_Parameter = 0x01,
36 |   OPS_ACK_Status_Unsupported = 0x02,
37 |   OPS_ACK_Status_Execution_Failed = 0x03,
38 | };
```

- **第 32 行**：同样是 1 字节宽，对应 ACK 载荷第 4 个字节。
- **第 34 行**：`0x00` 成功。
- **第 35 行**：`0x01` 参数非法（例如轮径超范围）。
- **第 36 行**：`0x02` 命令不支持。
- **第 37 行**：`0x03` 执行失败。
- 本模块只把它原样存进 `Struct_OPS_ACK_Data::Status`，不做任何分支判断；判定逻辑留给上层。

### 4.6 遥测数据结构（第 40–51 行）

```cpp
40 | /** @brief 最近一帧遥测。位置 mm，航向 deg，速度 mm/s，加速度 mm/s^2。 */
41 | struct Struct_OPS_Telemetry_Data
42 | {
43 |   uint16_t Sequence = 0;        // 设备发送的遥测帧递增序号，16 位循环计数
44 |   float Global_X = 0.0f;        // 世界坐标系 X 轴位置，单位 mm，协议原始值 / 100
45 |   float Global_Y = 0.0f;        // 世界坐标系 Y 轴位置，单位 mm，协议原始值 / 100
46 |   float Yaw = 0.0f;             // 航向角，单位 deg，协议原始值 / 1000，保留设备输出范围
47 |   float Velocity_X = 0.0f;      // 机体坐标系 X 轴速度，单位 mm/s，协议原始值 / 1000
48 |   float Velocity_Y = 0.0f;      // 机体坐标系 Y 轴速度，单位 mm/s，协议原始值 / 1000
49 |   float Acceleration_X = 0.0f;  // 机体坐标系 X 轴加速度，单位 mm/s^2，协议原始值 / 1000
50 |   float Acceleration_Y = 0.0f;  // 机体坐标系 Y 轴加速度，单位 mm/s^2，协议原始值 / 1000
51 | };
```

| 行号 | 字段 | 类型 | 含义 | 单位与换算 |
| --- | --- | --- | --- | --- |
| 43 | `Sequence` | uint16_t | 设备遥测帧序号 | 每帧 +1，16 位循环 |
| 44 | `Global_X` | float | 世界系 X 位置 | mm，原始值 ÷100 |
| 45 | `Global_Y` | float | 世界系 Y 位置 | mm，原始值 ÷100 |
| 46 | `Yaw` | float | 航向角 | °，原始值 ÷1000，保留设备输出范围 |
| 47 | `Velocity_X` | float | 车体系 X 速度 | mm/s，原始值 ÷1000 |
| 48 | `Velocity_Y` | float | 车体系 Y 速度 | mm/s，原始值 ÷1000 |
| 49 | `Acceleration_X` | float | 车体系 X 加速度 | mm/s²，原始值 ÷1000 |
| 50 | `Acceleration_Y` | float | 车体系 Y 加速度 | mm/s²，原始值 ÷1000 |

- **第 41 行**：`struct Struct_OPS_Telemetry_Data`。它是**本机解码后的物理量**，不是线上布局：线上是 2 字节序号 + 7 个 int32，本结构是 2 字节序号（后跟 2 字节对齐填充）+ 7 个 float，共 32 字节。
- **第 42–50 行**：每个字段都用默认成员初始化器写成 0，使 `Data_Telemetry{}` 和赋值语句都有确定的初值；这也是 `Init()` 里 `Data_Telemetry = {};` 能工作的前提。
- **第 43 行**：`Sequence` 既用于上层诊断丢帧，也用于模块内部的在线判断。
- **第 44–45 行**：位置单位 mm，保留两位小数（原始值 0.01 mm）。
- **第 46 行**：航向单位度，0.001° 分辨率。注释强调"保留设备输出范围"，即模块不做 ±180° 折叠。
- **第 47–50 行**：速度、加速度都用 0.001 的原始分辨率，输出为 mm/s、mm/s²，而不是 m/s；单位转换由上层负责（底盘文档里明确使用 mm 与 mm/s）。

> 结构体没有 `#pragma pack`，也没有直接映射到接收缓冲；解析时先 `memcpy` 到局部 `int32_t Raw[7`] 再赋值，所以填充与对齐不会影响协议正确性。

### 4.7 ACK 数据结构（第 53–60 行）

```cpp
53 | /** @brief 最近一帧命令应答，Sequence 用于匹配发送命令。 */
54 | struct Struct_OPS_ACK_Data
55 | {
56 |   uint16_t Sequence = 0;
57 |   Enum_OPS_Command Command = static_cast<Enum_OPS_Command>(0);
58 |   Enum_OPS_ACK_Status Status = OPS_ACK_Status_OK;
59 |   uint32_t Value = 0;
60 | };
```

- **第 53 行**：注释说明 `Sequence` 用于匹配发送的命令。
- **第 56 行**：`Sequence` 2 字节。
- **第 57 行**：`Command` 是 `Enum_OPS_Command`，底层 1 字节；用 `static_cast<Enum_OPS_Command>(0)` 初始化。0 并不是合法命令，只是"尚未收到 ACK"的占位值，读之前应结合 `Sequence` 判断有效性。
- **第 58 行**：`Status` 默认 `OPS_ACK_Status_OK`，同样是占位；未收到 ACK 时读到的 0 不能当作"成功"。
- **第 59 行**：`Value` 为 32 位原样返回，模块不解释。
- 结构体实际大小 8 字节（2 + 1 + 1 + 4），与 ACK 载荷 8 字节数值相同，但**语义不同**：载荷是线格式，结构体是本机格式；当前两者恰好一致，将来若加字段需要重新确认。

### 4.8 类注释与类声明（第 62–67 行）

```cpp
62 | /**
63 |  * @brief OPS V2 里程计，使用外部已配置的921600/8N1串口。
64 |  * @note 本对象需持续存活并独占绑定串口；发送接口由同一任务调用。
65 |  *       Init 应在通信启动前调用，不配置串口、不发送命令。
66 |  */
67 | class Class_OPS
```

- **第 62–66 行**：类级注释给出四条硬约束：
  1. 使用**外部已配置**的 921600/8N1 串口——模块不碰 `HAL_UART_Init` 与 GPIO；
  2. 对象必须**持续存活并独占绑定**串口——因为 `UART_Manage_Object` 是裸指针，且 DMA 可能引用成员 `Tx_Buffer`；
  3. 发送接口由**同一任务**调用——`Send_Command()` 没有互斥，靠调用约定保证。
  4. `Init` 应在通信启动前调用，不配置串口、不发送命令。
- **第 67 行**：`class Class_OPS`。没有基类、没有虚函数、没有用户声明的构造函数（默认构造由编译器生成）——是一个"纯数据 + 成员函数"的轻量对象，可放在全局区（BSS），不产生堆分配。

### 4.9 公有接口（第 69–94 行）

```cpp
69 | public:
70 |   void Init(UART_HandleTypeDef *huart);
71 |   inline Enum_OPS_Status Get_Status() const;
72 |   inline float Get_Global_X() const;
73 |   inline float Get_Global_Y() const;
74 |   inline float Get_Angle_Yaw() const;
75 |   inline float Get_Velocity_X() const;
76 |   inline float Get_Velocity_Y() const;
77 |   inline float Get_Accelerate_X() const;
78 |   inline float Get_Accelerate_Y() const;
79 | 
80 |   // 按值读取完整帧，临界区只复制数据；遥测在线状态由 Get_Status() 判断。
81 |   Struct_OPS_Telemetry_Data Get_Telemetry_Data() const;
82 |   Struct_OPS_ACK_Data Get_ACK_Data() const;
83 |   void UART_RxCpltCallback(uint8_t *Rx_Data, uint16_t Length);
84 |   // 由外部每 100 ms 调用；遥测序号一个周期未变化即判离线。
85 |   void TIM_100ms_Alive_PeriodElapsedCallback();
86 | 
87 |   // 返回 HAL_OK/HAL_BUSY/HAL_ERROR；HAL_OK 仅表示已提交发送，执行结果见 ACK。
88 |   uint8_t Send_Command(Enum_OPS_Command Command, uint32_t Value = 0U);
89 |   inline uint8_t Set_Send_Period(uint32_t Period_ms);
90 |   inline uint8_t Reboot();
91 |   inline uint8_t Clear_Position();
92 |   inline uint8_t Set_Wheel_Diameter(uint16_t Diameter_mm);
93 | 
94 |   inline uint16_t Get_Last_Command_Sequence() const;
```

按用途分成五组：

**（1）初始化**

- **第 70 行**：`Init(UART_HandleTypeDef *huart)`。只做三件事：查管理对象、清快照、清状态（实现见 5.5）。它**不启动 DMA、不发送任何命令**，所以调用它之前串口时钟/GPIO/DMA 必须已经由 CubeMX 代码配好。

**（2）八个 inline getter（声明）**

- **第 71–78 行**：`Get_Status`、`Get_Global_X`、`Get_Global_Y`、`Get_Angle_Yaw`、`Get_Velocity_X`、`Get_Velocity_Y`、`Get_Accelerate_X`、`Get_Accelerate_Y`。
- 前 7 个是物理量访问器，第 71 行的 `Get_Status` 是在线状态访问器。
- 它们在头文件末尾定义（第 115–146 行）。注意每个物理量 getter 内部都会调用 `Get_Telemetry_Data()`，也就是**每次读一个量都复制整帧并关一次中断**；连续读多个量时应改用整帧快照。

**（3）整帧快照**

- **第 80 行**：注释点明设计：按值返回完整帧，临界区只做复制；遥测在线状态由 `Get_Status()` 单独判断。
- **第 81 行**：`Get_Telemetry_Data()`，返回 32 字节结构体副本。
- **第 82 行**：`Get_ACK_Data()`，返回 8 字节结构体副本。
- 返回值而非引用/指针，避免调用方持有内部缓冲；代价是一次结构体拷贝。

**（4）中断与周期入口**

- **第 83 行**：`UART_RxCpltCallback(uint8_t *Rx_Data, uint16_t Length)`。名字沿用驱动回调命名；实际由 `drv_uart` 的回调函数指针在 **DMA IDLE 中断**里调用。参数是驱动缓冲指针和本次突发长度。
- **第 84–85 行**：`TIM_100ms_Alive_PeriodElapsedCallback()`，注释要求"由外部每 100 ms 调用；遥测序号一个周期未变化即判离线"。模块自己不创建定时器，调度责任在应用层。

**（5）命令发送**

- **第 87 行**：注释说明返回值语义——`HAL_OK` 只表示**已提交 DMA 发送**，执行结果要看 ACK。
- **第 88 行**：`Send_Command(Enum_OPS_Command Command, uint32_t Value = 0U)`，默认参数 0 让无参命令可以直接调用。
- **第 89–92 行**：四个便捷封装，都是 inline 一行转调 `Send_Command`。
- **第 94 行**：`Get_Last_Command_Sequence()`，返回最近一次**成功提交**的命令序号，供上层匹配 ACK。

### 4.10 保护成员与内部方法（第 96–113 行）

```cpp
 96 | protected:
 97 |   Struct_UART_Manage_Object *UART_Manage_Object = nullptr;
 98 |   Struct_OPS_Telemetry_Data Data_Telemetry{};
 99 |   Struct_OPS_ACK_Data Data_ACK{};
100 |   volatile Enum_OPS_Status OPS_Status = OPS_Status_DISABLE;
101 |   // 上次存活检查看到的遥测序号。
102 |   uint16_t Last_Alive_Sequence = 0;
103 |   // LEN 为一个字节，缓存最大通用帧，以便整帧跳过未定义载荷的状态帧。
104 |   uint8_t Rx_Buffer[255U + 8U]{};
105 |   uint16_t Rx_Length = 0;
106 |   uint8_t Tx_Buffer[15]{};
107 |   uint16_t Next_Command_Sequence = 0;
108 |   uint16_t Last_Command_Sequence = 0;
109 | 
110 |   bool Try_Process_Frame();
111 |   void Discard_Stream_Prefix(uint16_t Length);
112 |   void Data_Process();
113 | };
```

| 行号 | 成员 | 初始值 | 作用 |
| --- | --- | --- | --- |
| 97 | `UART_Manage_Object` | nullptr | 绑定后的驱动管理对象；`Init` 通过 `UART_Get_Manage_Object(huart)` 取得 |
| 98 | `Data_Telemetry` | {} | 最新一帧遥测快照，中断写、任务读 |
| 99 | `Data_ACK` | {} | 最新一帧 ACK 快照，中断写、任务读 |
| 100 | `OPS_Status` | DISABLE | 在线状态；`volatile`，中断写、任意上下文读 |
| 102 | `Last_Alive_Sequence` | 0 | 上次 100 ms 检查看到的遥测序号，只在检查函数中使用 |
| 104 | `Rx_Buffer` | {} | 协议重组缓冲，263 字节 |
| 105 | `Rx_Length` | 0 | 当前未消费字节数，只在中断上下文修改 |
| 106 | `Tx_Buffer` | {} | 命令发送缓冲，15 字节，DMA 引用，任务写 |
| 107 | `Next_Command_Sequence` | 0 | 下一条命令的序号，成功发送后自增 |
| 108 | `Last_Command_Sequence` | 0 | 最近一次成功发送的序号，供 ACK 匹配 |

- **第 97 行**：裸指针不做所有权管理；它指向 `drv_uart.cpp` 里的静态管理对象，生命周期比 `Class_OPS` 更长。`Init` 之前为 `nullptr`，`Send_Command` 会检查。
- **第 100 行**：只有状态是 `volatile`；两个快照本身不是 `volatile`，因为任务读取时用临界区建立"读-写"顺序，而中断写入不需要通过 `volatile` 与任务通信。
- **第 102 行**：`Last_Alive_Sequence` 不是 `volatile`，因为它只在 100 ms 回调内部读写；该回调自己关中断。
- **第 104 行**：263 = `255 + 8`。注释解释得很清楚：LEN 只有 1 字节，最大 255，因此最大帧 263；缓冲做成恰好一帧，既够用又不浪费 RAM。
- **第 106 行**：15 = 命令帧固定长度；用成员而不是局部数组，是因为 DMA 异步发送期间缓冲区必须保持有效。
- **第 107–108 行**：两个 16 位序号自然回绕。只有 `HAL_OK` 时才会执行 `Last_Command_Sequence = Next_Command_Sequence++;`（第 271 行），失败不会消耗序号。
- **第 110–112 行**：三个内部函数。`Try_Process_Frame` 返回 `bool`——true 表示"有进展（消费了一帧或丢了一字节）"，false 表示"数据不够，需要等待"。这个返回值语义决定了接收循环的写法。

用 `protected` 而非 `private` 是项目统一风格，当前没有派生类；如果希望彻底封闭，可以改为 `private`，但不影响行为。

### 4.11 inline 实现（第 115–166 行）

```cpp
115 | inline Enum_OPS_Status Class_OPS::Get_Status() const
116 | {
117 |   return OPS_Status;
118 | }
119 | inline float Class_OPS::Get_Global_X() const
120 | {
121 |   return Get_Telemetry_Data().Global_X;
122 | }
123 | inline float Class_OPS::Get_Global_Y() const
124 | {
125 |   return Get_Telemetry_Data().Global_Y;
126 | }
127 | inline float Class_OPS::Get_Angle_Yaw() const
128 | {
129 |   return Get_Telemetry_Data().Yaw;
130 | }
131 | inline float Class_OPS::Get_Velocity_X() const
132 | {
133 |   return Get_Telemetry_Data().Velocity_X;
134 | }
135 | inline float Class_OPS::Get_Velocity_Y() const
136 | {
137 |   return Get_Telemetry_Data().Velocity_Y;
138 | }
139 | inline float Class_OPS::Get_Accelerate_X() const
140 | {
141 |   return Get_Telemetry_Data().Acceleration_X;
142 | }
143 | inline float Class_OPS::Get_Accelerate_Y() const
144 | {
145 |   return Get_Telemetry_Data().Acceleration_Y;
146 | }
147 | inline uint16_t Class_OPS::Get_Last_Command_Sequence() const
148 | {
149 |   return Last_Command_Sequence;
150 | }
```

- **第 115–118 行**：`Get_Status` 直接返回 `OPS_Status`。因为成员是 `volatile`，每次调用都会重新读内存；这是唯一一个**不加临界区**的 getter，也是唯一一个只读单字节的 getter。
- **第 119–122 行**：`Get_Global_X` → `Get_Telemetry_Data().Global_X`。
- **第 123–126 行**：`Get_Global_Y`。
- **第 127–130 行**：`Get_Angle_Yaw` → `.Yaw`。
- **第 131–134 行**：`Get_Velocity_X`。
- **第 135–138 行**：`Get_Velocity_Y`。
- **第 139–142 行**：`Get_Accelerate_X` → `.Acceleration_X`。
- **第 143–146 行**：`Get_Accelerate_Y` → `.Acceleration_Y`。
- 这 7 个 getter 的**共同代价**：每次调用都走一遍 `Get_Telemetry_Data()`，即关中断 + 复制 32 字节 + 恢复中断。单独调用一次可以接受；若在 2 ms 控制周期里连续取 3 个量，就是 3 次临界区，而且三次读取之间可能插入新的遥测帧，得到"X 来自第 N 帧、Y 来自第 N+1 帧"的混帧组合。控制环应改为一次取整帧（见第 9 章 R1）。

```cpp
147 | inline uint16_t Class_OPS::Get_Last_Command_Sequence() const
148 | {
149 |   return Last_Command_Sequence;
150 | }
151 | inline uint8_t Class_OPS::Set_Send_Period(uint32_t Period_ms)
152 | {
153 |   return Send_Command(OPS_Command_Send_Period, Period_ms);
154 | }
155 | inline uint8_t Class_OPS::Reboot()
156 | {
157 |   return Send_Command(OPS_Command_Reboot);
158 | }
159 | inline uint8_t Class_OPS::Clear_Position()
160 | {
161 |   return Send_Command(OPS_Command_Clear_Position);
162 | }
163 | inline uint8_t Class_OPS::Set_Wheel_Diameter(uint16_t Diameter_mm)
164 | {
165 |   return Send_Command(OPS_Command_Wheel_Diameter, Diameter_mm);
166 | }
```

- **第 147–150 行**：`Get_Last_Command_Sequence` 返回最近成功提交的命令序号。它不判断 ACK 是否到达，也不清除；上层需要自己记录"发命令前"的序号或命令码。
- **第 151–154 行**：`Set_Send_Period(Period_ms)` → `Send_Command(OPS_Command_Send_Period, Period_ms)`。
- **第 155–158 行**：`Reboot()` → 默认参数 0。
- **第 159–162 行**：`Clear_Position()`。
- **第 163–166 行**：`Set_Wheel_Diameter(Diameter_mm)`。形参 uint16，传进 `Send_Command` 时提升为 uint32；帧内固定 4 字节小端。
- 这些封装都**不检查返回值**以外的逻辑，也不等待 ACK——与第 87 行注释一致。

### 4.12 头文件设计小结

| 方面 | 现状 | 评价 |
| --- | --- | --- |
| 封装边界 | 只暴露 getter / 快照 / 命令 / 两个回调入口 | 清晰；协议细节全部在 .cpp |
| 数据所有权 | 值返回快照，不暴露内部指针 | 安全，代价是一次拷贝 |
| 内存 | 固定数组，无堆、无 STL | 适合 MCU |
| 可拷贝性 | 编译器默认生成拷贝构造/赋值 | **隐患**：误拷贝会连同 263 B 缓冲一起复制，且两个对象绑定同一串口会冲突，建议显式 delete（见第 9 章 R9） |
| 依赖 | 仅 `drv_uart.h` | 换总线时需重写驱动适配层 |
| 常量一致性 | 枚举与帧长分散在 .h/.cpp | 可接受；若增加类型建议集中定义 |

---

## 5 dvc_ops.cpp 逐行讲解

源文件按职责分成四块：**匿名命名空间（CRC 与快照工具）→ 初始化与读取 → 接收解析 → 周期检测与发送**。下面逐函数拆解。

### 5.1 包含（第 1–2 行）

```cpp
1 | #include "dvc_ops.h"
2 | #include <string.h>
```

- **第 1 行**：包含自身头文件，保证声明与定义一致，同时获得 HAL 与驱动类型。
- **第 2 行**：`<string.h>` 提供 `memcpy` / `memmove`。这两个函数在中断里使用，属于编译器内建/库函数，不会阻塞；长度都是编译期可知的小常量或 ≤263 的运行时值。

### 5.2 匿名命名空间与 CRC 表（第 5–41 行）

```cpp
 5 | namespace
 6 | {
 7 | // 0x1021 多项式的字节查表，常量表占用 512 字节 Flash。
 8 | constexpr uint16_t CRC_16_Table[256] = {
 9 |   0x0000U, 0x1021U, 0x2042U, 0x3063U, 0x4084U, 0x50a5U, 0x60c6U, 0x70e7U,
10 |   0x8108U, 0x9129U, 0xa14aU, 0xb16bU, 0xc18cU, 0xd1adU, 0xe1ceU, 0xf1efU,
11 |   0x1231U, 0x0210U, 0x3273U, 0x2252U, 0x52b5U, 0x4294U, 0x72f7U, 0x62d6U,
12 |   0x9339U, 0x8318U, 0xb37bU, 0xa35aU, 0xd3bdU, 0xc39cU, 0xf3ffU, 0xe3deU,
```

- **第 5 行**：`namespace {`。匿名命名空间给内部符号**内部链接**，CRC 表与 `CRC_16`、`Read_Snapshot` 不会污染全局符号，也让编译器可以做跨函数优化。
- **第 7 行**：注释说明多项式 0x1021、表占 512 字节 Flash。
- **第 8 行**：`constexpr uint16_t CRC_16_Table[256`]。`constexpr` 保证编译期初始化，表通常落在 `.rodata`；在 STM32 上从 Flash 读取，不占 RAM（除非开启复制到 RAM 的启动代码）。
- **第 9–40 行**：256 项表值。**这不是手写常量，而是由 0x1021 按 MSB-first 生成的查表**：第 i 项等于"把 i 放在高字节、左移 8 次并条件异或 0x1021"的结果。本文用脚本重新生成并逐项比对，256 项全部一致，因此不需要逐行解释每个数值。

```cpp
38 |   0x7c26U, 0x6c07U, 0x5c64U, 0x4c45U, 0x3ca2U, 0x2c83U, 0x1ce0U, 0x0cc1U,
39 |   0xef1fU, 0xff3eU, 0xcf5dU, 0xdf7cU, 0xaf9bU, 0xbfbaU, 0x8fd9U, 0x9ff8U,
40 |   0x6e17U, 0x7e36U, 0x4e55U, 0x5e74U, 0x2e93U, 0x3eb2U, 0x0ed1U, 0x1ef0U,
41 | };
```

- **第 41 行**：表结束。总大小 256 × 2 = 512 B，与第 7 行注释一致。

### 5.3 CRC_16 计算（第 43–53 行）

```cpp
43 | // CCITT-FALSE，覆盖 VERSION、TYPE、LEN 和载荷，不包含帧头、CRC与帧尾。
44 | uint16_t CRC_16(const uint8_t *Data, uint16_t Length)
45 | {
46 |   uint16_t Checksum = 0xffffU;
47 |   for (uint16_t i = 0; i < Length; ++i)
48 |   {
49 |     const uint8_t Index = static_cast<uint8_t>((Checksum >> 8U) ^ Data[i]);
50 |     Checksum = static_cast<uint16_t>((Checksum << 8U) ^ CRC_16_Table[Index]);
51 |   }
52 |   return Checksum;
53 | }
```

- **第 43 行**：注释明确算法是 CCITT-FALSE，覆盖 Version、Type、LEN 与载荷，不含帧头、CRC 与帧尾。
- **第 44 行**：`uint16_t CRC_16(const uint8_t *Data, uint16_t Length)`。参数是字节指针 + 长度，不对长度做上限检查；调用方保证范围。
- **第 46 行**：`uint16_t Checksum = 0xffffU;`。CCITT-FALSE 的初值。
- **第 47 行**：按字节循环。
- **第 49 行**：`const uint8_t Index = static_cast<uint8_t>((Checksum >> 8U) ^ Data[i]);`。取当前 CRC 高字节与输入字节异或，作为表索引；`static_cast<uint8_t>` 显式截断，避免隐式转换告警。
- **第 50 行**：`Checksum = static_cast<uint16_t>((Checksum << 8U) ^ CRC_16_Table[Index]);`。`Checksum << 8` 在 `int` 中计算后可能超过 16 位，`static_cast<uint16_t>` 截断回 16 位，等价于 `(Checksum << 8) & 0xFFFF`。
- **第 52 行**：返回结果，不做输出异或、不反射。
- **第 53 行**：函数结束。

正确性证据：对 `"123456789"` 计算得 `0x29B1`，与 CRC-16/CCITT-FALSE 标准校验值一致；256 项表与多项式生成结果一致。因此可以确认它不是 CRC-16/IBM（反射）或 CRC-16/XMODEM（初值 0x0000）。

### 5.4 中断安全快照模板（第 55–66 行）

```cpp
55 | template <typename T>
56 | T Read_Snapshot(const T &Data)
57 | {
58 |   const uint32_t Primask = __get_PRIMASK();
59 |   __disable_irq();
60 |   const T Snapshot = Data;
61 |   if (Primask == 0U)
62 |   {
63 |     __enable_irq();
64 |   }
65 |   return Snapshot;
66 | }
67 | } // namespace
```

- **第 55–56 行**：函数模板 `Read_Snapshot(const T &Data)`，按值返回 `T`。模板放在 .cpp 的匿名命名空间，只在本文件实例化，不会造成头文件膨胀。
- **第 58 行**：`const uint32_t Primask = __get_PRIMASK();` 保存当前中断屏蔽状态。
- **第 59 行**：`__disable_irq();` 关全局可屏蔽中断，防止复制过程中被 UART 中断改写。
- **第 60 行**：`const T Snapshot = Data;` 在临界区内完成整帧复制。对遥测是 32 字节，对 ACK 是 8 字节，通常编译成若干条 `LDR`/`STR`，耗时在几十个周期量级。
- **第 61–64 行**：只在"进入前中断是开的"（`Primask == 0`）时才重新开中断。这个条件恢复是嵌套安全的：如果调用者本来就在临界区里，函数不会提前打开中断。
- **第 65 行**：返回副本。
- **第 67 行**：结束匿名命名空间。

### 5.5 初始化（第 69–79 行）

```cpp
69 | void Class_OPS::Init(UART_HandleTypeDef *huart)
70 | {
71 |   UART_Manage_Object = UART_Get_Manage_Object(huart);
72 |   Data_Telemetry = {};
73 |   Data_ACK = {};
74 |   OPS_Status = OPS_Status_DISABLE;
75 |   Last_Alive_Sequence = 0;
76 |   Rx_Length = 0;
77 |   Next_Command_Sequence = 0;
78 |   Last_Command_Sequence = 0;
79 | }
```

- **第 69 行**：`Init(UART_HandleTypeDef *huart)`。
- **第 71 行**：`UART_Manage_Object = UART_Get_Manage_Object(huart);`。按 `huart->Instance` 查驱动静态表（`drv_uart.cpp:122-129`），查到返回管理对象地址，查不到返回 `nullptr`（例如 UART7/UART10 未登记）。这里**没有对返回值判空**：遥测接收不依赖它，但发送会因空指针返回 `HAL_ERROR`。
- **第 72–73 行**：清空两个快照，避免上电残留。
- **第 74 行**：状态置 DISABLE，表示"还没有观察到遥测"。
- **第 75 行**：`Last_Alive_Sequence = 0`，重置存活检测基准。
- **第 76 行**：`Rx_Length = 0`，丢弃残留字节；不清 `Rx_Buffer` 内容，因为长度归零已足够。
- **第 77–78 行**：命令序号从 0 开始，最后一条记录也清零。
- **第 79 行**：结束。
- 该函数**没有**：调用 `HAL_UART_Init`、配置波特率/GPIO/DMA、启动接收、发送命令。这些都在外部完成（`robot.cpp` 的初始化序列）。

### 5.6 整帧快照读取（第 81–89 行）

```cpp
81 | Struct_OPS_Telemetry_Data Class_OPS::Get_Telemetry_Data() const
82 | {
83 |   return Read_Snapshot(Data_Telemetry);
84 | }
85 | 
86 | Struct_OPS_ACK_Data Class_OPS::Get_ACK_Data() const
87 | {
88 |   return Read_Snapshot(Data_ACK);
89 | }
```

- **第 81 行**：`Get_Telemetry_Data() const`，`const` 成员函数，不修改对象状态；内部通过模板关中断复制。
- **第 82 行**：`return Read_Snapshot(Data_Telemetry);`，返回 32 字节副本。
- **第 86 行**：`Get_ACK_Data() const`，同理返回 8 字节副本。
- **第 88 行**：结束。
- 两个函数都**不检查在线状态**：离线后仍返回最后一帧历史数据。调用方必须结合 `Get_Status()` 判断数据是否可用于控制。

### 5.7 接收回调（第 91–105 行）

```cpp
 91 | void Class_OPS::UART_RxCpltCallback(uint8_t *Rx_Data, uint16_t Length)
 92 | {
 93 |   if (Rx_Data == nullptr)
 94 |   {
 95 |     return;
 96 |   }
 97 |   for (uint16_t i = 0; i < Length; ++i)
 98 |   {
 99 |     // 每字节尝试解析，完整帧立即消费，单次大输入也不会被截断。
100 |     Rx_Buffer[Rx_Length++] = Rx_Data[i];
101 |     while (Try_Process_Frame())
102 |     {
103 |     }
104 |   }
105 | }
```

- **第 91 行**：`UART_RxCpltCallback(uint8_t *Rx_Data, uint16_t Length)`。由 `drv_uart` 在 `HAL_UARTEx_RxEventCallback` 中调用，运行在中断上下文。
- **第 93–96 行**：空指针保护。正常路径驱动不会传空，但这是公开接口，防御一次成本很低。
- **第 97 行**：逐字节循环。**不能整段 `memcpy`**，因为协议重组缓冲只有 263 字节，而驱动一次突发可能有 512 字节；逐字节可以边收边解析、边丢弃，保证不会越界，也能处理"一次突发含多帧"。
- **第 100 行**：`Rx_Buffer[Rx_Length++] = Rx_Data[i];`。把新字节追加到未消费字节末尾。这里**没有显式容量检查**：它的安全性来自"最大帧 = 263 = 缓冲区大小"，只要 `Try_Process_Frame` 在缓冲满之前一定消费或丢弃，就不会溢出（第 8 章用仿真验证了这一点）。
- **第 101–103 行**：`while (Try_Process_Frame()) {}`。循环体为空，含义是"只要还有进展就继续"：解析出一帧返回 true，继续尝试下一帧；发现坏字节丢 1 字节后返回 true，继续；数据不足凑一帧返回 false，退出循环等待下一批字节。
- **第 104–105 行**：循环与函数结束。
- **性能**：单帧 38 B 时，正常路径每字节只做几次比较，整帧解析一次 CRC；异常路径最坏要移动 262 字节、重复 O(n²) 次，但 n ≤ 263，且只发生在持续噪声时。

### 5.8 帧解析状态机（第 107–164 行）

```cpp
107 | bool Class_OPS::Try_Process_Frame()
108 | {
109 |   if (Rx_Length == 0U)
110 |   {
111 |     return false;
112 |   }
113 |   if (Rx_Buffer[0] != 0xaaU ||
114 |       (Rx_Length >= 2U && Rx_Buffer[1] != 0x55U) ||
115 |       (Rx_Length >= 3U && Rx_Buffer[2] != 0x02U))
116 |   {
117 |     Discard_Stream_Prefix(1U);
118 |     return true;
119 |   }
120 |   if (Rx_Length < 5U)
121 |   {
122 |     return false;
123 |   }
124 | 
125 |   uint8_t Payload_Length;
126 |   switch (Rx_Buffer[3])
127 |   {
128 |     case OPS_Data_Type_Telemetry:
129 |       Payload_Length = 30U;
130 |       break;
131 |     case OPS_Data_Type_ACK:
132 |       Payload_Length = 8U;
133 |       break;
134 |     case OPS_Data_Type_Status:
135 |       // 说明书只定义类型，校验后整帧跳过，不解释状态载荷。
136 |       Payload_Length = Rx_Buffer[4];
137 |       break;
138 |     default:
139 |       Discard_Stream_Prefix(1U);
140 |       return true;
141 |   }
142 |   if (Rx_Buffer[4] != Payload_Length)
143 |   {
144 |     Discard_Stream_Prefix(1U);
145 |     return true;
146 |   }
147 |   const uint16_t Frame_Length = Payload_Length + 8U;
148 |   if (Rx_Length < Frame_Length)
149 |   {
150 |     return false;
151 |   }
152 |   uint16_t Received_CRC;
153 |   memcpy(&Received_CRC, &Rx_Buffer[Frame_Length - 3U], sizeof(Received_CRC));
154 |   if (Rx_Buffer[Frame_Length - 1U] != 0xa5U ||
155 |       Received_CRC != CRC_16(&Rx_Buffer[2], Frame_Length - 5U))
156 |   {
157 |     Discard_Stream_Prefix(1U);
158 |     return true;
159 |   }
160 | 
161 |   Data_Process();
162 |   Discard_Stream_Prefix(Frame_Length);
163 |   return true;
164 | }
```

这是整个模块最核心的函数。它**没有显式状态变量**，状态就是 `Rx_Buffer` 前 `Rx_Length` 个字节的内容；每次调用都尝试从头部识别一个帧，识别失败就丢 1 字节，识别成功就整帧消费。

逐行说明：

- **第 107 行**：返回 `bool`，true = 本次调用有进展，false = 需要更多数据。
- **第 109–112 行**：空缓冲直接返回 false，避免读越界。
- **第 113–115 行**：帧头/版本校验，三个条件用逻辑或连接：`Rx_Buffer[0] != 0xaaU` 表示第 1 字节不对；`Rx_Length >= 2U && Rx_Buffer[1] != 0x55U` 在有第 2 字节时检查它；`Rx_Length >= 3U && Rx_Buffer[2] != 0x02U` 在有第 3 字节时检查版本。后两个条件带长度保护，避免只收到 1 字节时就访问 `Rx_Buffer[1`]。
- **第 116–119 行**：任一头字节不匹配 → `Discard_Stream_Prefix(1U)` 丢 1 字节并返回 true。**这是抗噪的关键**：不整段清空，而是滑动一个字节重新找帧头，坏帧内部若藏着真帧头仍能被找到。
- **第 120–123 行**：头部 3 字节齐全但不足 5 字节（缺类型/长度）→ 返回 false 等下一批。
- **第 125 行**：声明 `uint8_t Payload_Length`。它在 `switch` 之前未初始化，但所有分支要么赋值要么直接 return，不存在未定义读取。
- **第 126 行**：`switch (Rx_Buffer[3])` 按类型确定期望长度。
- **第 127–130 行**：遥测固定 30。
- **第 131–133 行**：ACK 固定 8。
- **第 134–137 行**：状态帧用第 5 字节 `Rx_Buffer[4`] 作为长度，注释说明"校验后整帧跳过"。
- **第 138–141 行**：未知类型 → 丢 1 字节重新同步。
- **第 142–146 行**：**长度一致性检查**。对遥测/ACK，它保证声明的 LEN 等于协议固定值；对状态帧，`Payload_Length` 本来就取自 `Rx_Buffer[4`]，这个比较恒为真，属于无害的冗余。不一致时丢 1 字节。
- **第 147 行**：`Frame_Length = Payload_Length + 8U`。用 `uint16_t` 接收，最大 263，不会溢出。
- **第 148–151 行**：帧还没收全 → 返回 false 等待。这里可能等待的最大字节数就是 263，因此缓冲刚好够。
- **第 152–153 行**：从 `Frame_Length - 3` 处 `memcpy` 出 2 字节 CRC，按小端解释。目标机小端假设在此体现。
- **第 154–159 行**：先查帧尾 `0xA5`（一次比较，快），再算 CRC（33 次表查询，慢）。逻辑或的短路顺序让坏帧尾的帧不用算 CRC。任一不符 → 丢 1 字节重新同步。
- **第 161 行**：校验通过，调用 `Data_Process()` 解码。**必须先解码再丢弃**，因为 `Data_Process` 直接读 `Rx_Buffer`。
- **第 162 行**：整帧消费，把剩余字节前移。
- **第 163 行**：返回 true，让调用方继续尝试下一帧。

用伪代码描述判据：

```text
while (有字节):
    如果 头部不是 AA 55 02:            丢 1 字节, 继续
    如果 不足 5 字节:                  等待
    按类型取期望 LEN:
        0x01 -> 30; 0x11 -> 8; 0x12 -> 声明的 LEN; 其他 -> 丢 1 字节
    如果 字节4 != 期望 LEN:            丢 1 字节, 继续
    如果 不足 (LEN+8) 字节:            等待
    如果 帧尾 != A5 或 CRC 不符:       丢 1 字节, 继续
    解码; 丢弃整帧; 继续
```

补充两点：

- **为什么先判类型再判长度**：类型决定"长度应该是多少"，先判类型才能知道该不该信任第 5 字节；否则噪声里的随机长度可能让解析器等待一个很长的"帧"。
- **为什么 CRC 失败只丢 1 字节而不是整帧**：如果按当前头声明的长度整段丢弃，而真实帧头就在这段数据内部（例如前一次错位），会连带丢掉好帧；逐字节滑动保证不漏。

### 5.9 丢弃前缀（第 166–170 行）

```cpp
166 | void Class_OPS::Discard_Stream_Prefix(uint16_t Length)
167 | {
168 |   Rx_Length -= Length;
169 |   memmove(Rx_Buffer, &Rx_Buffer[Length], Rx_Length);
170 | }
```

- **第 166 行**：`Discard_Stream_Prefix(uint16_t Length)`，参数只会是 1 或整帧长度。
- **第 168 行**：`Rx_Length -= Length;`。前提是 `Length <= Rx_Length`；两个调用点都满足。若被误用传入更大值，会下溢成很大的 `uint16_t`，这是**内部函数的隐含契约**。
- **第 169 行**：`memmove(Rx_Buffer, &Rx_Buffer[Length], Rx_Length);`。`memmove` 允许源/目的重叠，把剩余字节搬到开头。不把尾部清零，因为 `Rx_Length` 才是有效长度。
- **第 170 行**：结束。
- 复杂度：每次丢 1 字节最坏搬 262 字节；噪声持续时是 O(n²)，但 n 很小，921600 波特率下也不会成为瓶颈。改用环形缓冲可以避免搬移，但会显著增加解析复杂度，当前不值得。

### 5.10 解码（第 172–211 行）

```cpp
172 | void Class_OPS::Data_Process()
173 | {
174 |   const uint8_t *Payload = &Rx_Buffer[5];
175 |   switch (Rx_Buffer[3])
176 |   {
177 |     case OPS_Data_Type_Telemetry:
178 |     {
179 |       Struct_OPS_Telemetry_Data Data{};
180 |       // 序号后连续排列 7 个有符号测量值，复制到对齐的局部数组后换算。
181 |       int32_t Raw[7];
182 |       memcpy(Raw, &Payload[2], sizeof(Raw));
183 |       memcpy(&Data.Sequence, Payload, sizeof(Data.Sequence));
184 |       Data.Global_X = static_cast<float>(Raw[0]) / 100.0f;
185 |       Data.Global_Y = static_cast<float>(Raw[1]) / 100.0f;
186 |       Data.Yaw = static_cast<float>(Raw[2]) / 1000.0f;
187 |       Data.Velocity_X = static_cast<float>(Raw[3]) / 1000.0f;
188 |       Data.Velocity_Y = static_cast<float>(Raw[4]) / 1000.0f;
189 |       Data.Acceleration_X = static_cast<float>(Raw[5]) / 1000.0f;
190 |       Data.Acceleration_Y = static_cast<float>(Raw[6]) / 1000.0f;
191 |       // 序号前进才说明收到设备新帧；重复帧不刷新在线状态，交给存活检查判离线。
192 |       const bool Sequence_Advanced = (Data.Sequence != Data_Telemetry.Sequence);
193 |       Data_Telemetry = Data;
194 |       if (Sequence_Advanced)
195 |       {
196 |         OPS_Status = OPS_Status_ENABLE;
197 |       }
198 |       break;
199 |     }
200 |     case OPS_Data_Type_ACK:
201 |     {
202 |       Struct_OPS_ACK_Data Data{};
203 |       memcpy(&Data.Sequence, Payload, sizeof(Data.Sequence));
204 |       Data.Command = static_cast<Enum_OPS_Command>(Payload[2]);
205 |       Data.Status = static_cast<Enum_OPS_ACK_Status>(Payload[3]);
206 |       memcpy(&Data.Value, &Payload[4], sizeof(Data.Value));
207 |       Data_ACK = Data;
208 |       break;
209 |     }
210 |   }
211 | }
```

- **第 172 行**：`Data_Process()`，在中断上下文执行，调用前已确保整帧 CRC 正确。
- **第 174 行**：`const uint8_t *Payload = &Rx_Buffer[5];`。载荷起点，未对齐。
- **第 175 行**：再次 `switch (Rx_Buffer[3])`；这里没有 `Command` 分支，理由同前。
- **第 177–199 行：遥测分支**
  - **第 179 行**：`Struct_OPS_Telemetry_Data Data{};` 局部零初始化，未赋值字段保持 0，避免把上一帧残值带进来。
  - **第 181 行**：`int32_t Raw[7];` 对齐的临时数组。为什么需要它：载荷从偏移 5 开始，直接 `reinterpret_cast<const int32_t*>` 可能未对齐且违反严格别名规则。
  - **第 182 行**：`memcpy(Raw, &Payload[2], sizeof(Raw));` 一次复制 28 字节，等价于 7 个 int32 小端读取。编译器在优化下通常内联成 `LDM` 序列。
  - **第 183 行**：`memcpy(&Data.Sequence, Payload, sizeof(Data.Sequence));` 读 2 字节序号。
  - **第 184–190 行**：7 个换算，逐行对应 X、Y、Yaw、VX、VY、AX、AY；除数分别是 100、100、1000、1000、1000、1000、1000。
  - **第 192 行**：`const bool Sequence_Advanced = (Data.Sequence != Data_Telemetry.Sequence);`。**先比较旧值，再覆盖**；比较的是"新序号 ≠ 旧快照序号"，不是"新序号 > 旧序号"，因此 16 位回绕（65535 → 0）也能正确判定为前进。
  - **第 193 行**：`Data_Telemetry = Data;` 覆盖快照。
  - **第 194–197 行**：只有序号变化才置 `ENABLE`。重复帧（设备重发同一序号）不会刷新在线状态，这是有意的：在线判定看的是"设备在推进"，不是"总线上有字节"。
- **第 200–209 行：ACK 分支**
  - **第 202 行**：局部 `Struct_OPS_ACK_Data Data{}`。
  - **第 203 行**：读序号。
  - **第 204 行**：`Data.Command = static_cast<Enum_OPS_Command>(Payload[2]);` 原样强转，不校验命令码是否合法——ACK 是对已发命令的回应，合法性由发送侧保证。
  - **第 205 行**：`Data.Status = static_cast<Enum_OPS_ACK_Status>(Payload[3]);` 同样原样保存。
  - **第 206 行**：`memcpy(&Data.Value, &Payload[4], sizeof(Data.Value));` 4 字节小端。
  - **第 207 行**：`Data_ACK = Data;` 覆盖快照。**没有序号匹配检查**：任何合法 ACK 都会覆盖，因此只保留最后一帧。
- **第 210–211 行**：switch 与函数结束。状态帧走到这里什么都不做。

### 5.11 100 ms 存活检测（第 213–231 行）

```cpp
213 | void Class_OPS::TIM_100ms_Alive_PeriodElapsedCallback()
214 | {
215 |   const uint32_t Primask = __get_PRIMASK();
216 |   __disable_irq();
217 |   // 设备每发送一帧遥测，Sequence 递增 1（16 位循环），用不等比较即可判断是否前进。
218 |   // 每 100 ms 检查一次，序号一个周期未变化即判定离线。
219 |   if (Data_Telemetry.Sequence != Last_Alive_Sequence)
220 |   {
221 |     Last_Alive_Sequence = Data_Telemetry.Sequence;
222 |   }
223 |   else
224 |   {
225 |     OPS_Status = OPS_Status_DISABLE;
226 |   }
227 |   if (Primask == 0U)
228 |   {
229 |     __enable_irq();
230 |   }
231 | }
```

- **第 213 行**：`TIM_100ms_Alive_PeriodElapsedCallback()`。模块不注册定时器，由应用按 100 ms 调用。
- **第 215–216 行**：保存 `PRIMASK` 并关中断。原因：本函数读 `Data_Telemetry.Sequence` 并写 `OPS_Status`，需要与 UART 中断里的快照更新互斥，避免"刚判断完序号、中断又更新"的竞争。
- **第 219–222 行**：序号与 `Last_Alive_Sequence` 不同 → 更新基准，保持/进入在线。注意它只更新基准，**不在这里置 ENABLE**；ENABLE 由中断里的 `Data_Process` 置位。
- **第 223–226 行**：序号相同 → 一个检查周期没有新帧 → 置 DISABLE。
- **第 227–230 行**：条件恢复中断。
- **语义边界**：
  - 设备发送周期必须**明显小于** 100 ms，否则正常数据也会被判离线。建议 10–20 ms；若设备必须 100 ms 发送，应把检查周期改为 200–300 ms。
  - 只检测遥测，不检测 ACK。设备只回 ACK 不发遥测时，状态会一直是 DISABLE。
  - 离线只改状态，不清空 `Data_Telemetry`；上层不能把"最后一批数据"当实时值使用。
  - 若应用忘记调用本函数，状态会永远停在最后一次 ENABLE/DISABLE，不会自动掉线。

### 5.12 命令发送（第 233–274 行）

```cpp
233 | uint8_t Class_OPS::Send_Command(Enum_OPS_Command Command, uint32_t Value)
234 | {
235 |   if (UART_Manage_Object == nullptr || UART_Manage_Object->UART_Handler == nullptr ||
236 |       UART_Manage_Object->UART_Handler->hdmatx == nullptr)
237 |   {
238 |     return HAL_ERROR;
239 |   }
240 |   switch (Command)
241 |   {
242 |     case OPS_Command_Send_Period:
243 |     case OPS_Command_Reboot:
244 |     case OPS_Command_Clear_Position:
245 |     case OPS_Command_Wheel_Diameter:
246 |       break;
247 |     default:
248 |       return HAL_ERROR;
249 |   }
250 |   UART_HandleTypeDef *huart = UART_Manage_Object->UART_Handler;
251 |   // DMA引用对象缓冲区，检查忙状态后才可写入下一条命令。
252 |   if (huart->gState != HAL_UART_STATE_READY)
253 |   {
254 |     return HAL_BUSY;
255 |   }
256 |   Tx_Buffer[0] = 0xaaU;
257 |   Tx_Buffer[1] = 0x55U;
258 |   Tx_Buffer[2] = 0x02U;
259 |   Tx_Buffer[3] = OPS_Data_Type_Command;
260 |   Tx_Buffer[4] = 7U;
261 |   memcpy(&Tx_Buffer[5], &Next_Command_Sequence, sizeof(Next_Command_Sequence));
262 |   Tx_Buffer[7] = Command;
263 |   memcpy(&Tx_Buffer[8], &Value, sizeof(Value));
264 |   const uint16_t Checksum = CRC_16(&Tx_Buffer[2], 10U);
265 |   memcpy(&Tx_Buffer[12], &Checksum, sizeof(Checksum));
266 |   Tx_Buffer[14] = 0xa5U;
267 | 
268 |   const uint8_t Result = UART_Send_Data(huart, Tx_Buffer, sizeof(Tx_Buffer));
269 |   if (Result == HAL_OK)
270 |   {
271 |     Last_Command_Sequence = Next_Command_Sequence++;
272 |   }
273 |   return Result;
274 | }
```

- **第 233 行**：`uint8_t Send_Command(Enum_OPS_Command Command, uint32_t Value)`。返回 HAL 状态码（0/1/2），不是协议 ACK 状态。
- **第 235–239 行**：三重空指针保护：`UART_Manage_Object == nullptr` 表示 `Init` 绑定的串口未注册或未初始化；`UART_Handler == nullptr` 表示管理对象存在但没绑定句柄（`UART_Init` 未调用）；`hdmatx == nullptr` 表示该串口没有配置 TX DMA，而 `UART_Send_Data` 走的是 DMA 版本。任一为空返回 `HAL_ERROR`。
- **第 240–249 行**：命令码白名单。四个合法值放行，其余（包括强转产生的非法值）返回 `HAL_ERROR`。这样 `Tx_Buffer[7`] 永远不会写入未定义命令。
- **第 250 行**：从管理对象取出 `huart` 局部指针，后续都用它。
- **第 252–255 行**：`huart->gState != HAL_UART_STATE_READY` → 返回 `HAL_BUSY`。这是**发送缓冲区的互斥**：DMA 正在读 `Tx_Buffer` 时不能改写它。HAL 的 UART 发送状态用 `gState` 表示（接收用 `RxState`），因此发送忙不影响接收。预检查与 `HAL_UART_Transmit_DMA` 内部的检查一致，但预检查放在组帧之前，避免白写一遍缓冲。
- **第 256–266 行：组帧**
  - 256–258：帧头 `AA 55 02`；
  - 259：类型 `0x10`；
  - 260：LEN = 7；
  - 261：序号 2 字节小端（`memcpy`，主机会序即小端）；
  - 262：命令码；
  - 263：Value 4 字节小端；
  - 264：`CRC_16(&Tx_Buffer[2], 10U)`，覆盖 Version、Type、LEN、7 字节载荷；
  - 265：CRC 2 字节小端；
  - 266：帧尾 `0xA5`。
  缓冲区是 15 字节，正好写完，没有越界。
- **第 268 行**：`UART_Send_Data(huart, Tx_Buffer, sizeof(Tx_Buffer))`，内部是 `HAL_UART_Transmit_DMA`，**非阻塞**，立即返回。成功后 DMA 会在后台搬运 `Tx_Buffer`。
- **第 269–272 行**：只有 `HAL_OK` 才记录 `Last_Command_Sequence` 并自增 `Next_Command_Sequence`。`HAL_BUSY`/`HAL_ERROR` 不消耗序号，调用方可以原序号重试。
- **第 273 行**：原样返回 HAL 状态。
- **并发限制**：从第 252 行检查到第 268 行调用之间没有关中断/加锁。如果两个任务同时调用，或任务与中断同时调用，可能都通过 `gState` 检查，后一个覆盖前一个的 `Tx_Buffer`。头文件注释（第 64 行）明确要求"发送接口由同一任务调用"，这是**使用契约**而非代码保证。
- **返回值语义**：`HAL_OK` 只代表"已交给 DMA"，不代表设备收到、更不代表执行成功；执行结果必须看 ACK（第 87 行注释）。

### 5.13 函数调用关系与栈占用

```text
UART DMA IDLE 中断
  └─ UART_RxCpltCallback            (24 B 栈)
       └─ Try_Process_Frame          (32 B 栈)
            ├─ CRC_16                (16 B 栈)
            ├─ Data_Process          (16 B 栈)
            └─ Discard_Stream_Prefix ( 8 B 栈)

100 ms 周期（任务或定时器）
  └─ TIM_100ms_Alive_PeriodElapsedCallback (0 B 附加栈)

任务
  ├─ Get_Telemetry_Data / Get_ACK_Data (16 B / 0 B 栈)
  │    └─ Read_Snapshot（模板，内联）
  └─ Send_Command                    (32 B 栈)
       └─ UART_Send_Data → HAL_UART_Transmit_DMA
```

上表括号内数字来自仓库已有的构建产物 `build/Debug/CMakeFiles/EI.dir/Code/Module/OPS/dvc_ops.cpp.su`（`-fstack-usage` 静态栈统计），可作量级参考；它是上次构建的产物，重新编译后可能略有变化。结论是：**中断路径最大约 32 字节栈**，对 FreeRTOS 任务栈和中断栈都很宽松。

---

## 6 关键机制专讲

前面按行拆完了代码，这一章把几个"设计意图"单独讲透，便于修改时判断哪些约束不能破坏。

### 6.1 流式重同步：为什么"丢 1 字节"

接收侧面对的是**无边界字节流**：可能从帧中间开始、可能丢字节、可能混入噪声、可能一次收到半帧。模块的同步策略是：

1. 缓冲区前 `Rx_Length` 字节始终是"尚未确认"的候选流。
2. 从第 0 字节尝试匹配 `AA 55 02 TYPE LEN`。
3. 任何一个字节不符，**只丢 1 字节**，让下一字节成为新的候选起点。
4. 长度不足就等待，绝不提前消费。

"丢 1 字节"而不是"丢整帧/清空"的收益：当坏帧内部恰好包含真正的帧头（例如上一次 CRC 错、设备已开始发下一帧），逐字节滑动仍能重新锁定，不会因为一次误判丢掉后续所有正常帧。代价是重同步期间每字节一次 `memmove`，最坏 O(n²)，但 n ≤ 263，且只在异常时发生。

### 6.2 无锁快照：为什么用 PRIMASK 而不是队列/双缓冲

数据结构上只有一个 `Data_Telemetry` 和一个 `Data_ACK`，没有队列。写者在中断里执行 `Data_Telemetry = Data;`，读者在任务里执行 `Read_Snapshot`。问题在于：32 字节赋值不是原子操作，任务可能读到"序号已更新、坐标还是旧帧"的半新半旧组合。

解决方案是最小临界区：

```text
任务                                  UART 中断
  │                                      │
  ├─ 保存 PRIMASK                        │
  ├─ 关中断  ────────────────────────────┤ 被屏蔽
  ├─ 复制 32 字节                        │
  ├─ 条件恢复中断                        │
  └─ 返回副本                            │ 继续写快照
                                       （下一次写入不会与复制交叠）
```

为什么不用双缓冲 + 序号：双缓冲需要额外的"发布"同步，在 Cortex-M4 上仍然要靠关中断或原子指令；而单缓冲 + 短临界区已经足够，且 RAM 占用最小。为什么不用 RTOS 队列：模块刻意不依赖 FreeRTOS，才能同时在裸机中断、任务和调度器启动前使用。

注意两个边界：

- 临界区只保护"复制"，不保护"数据新鲜度"。复制完成后数据可能立刻过期，这是快照语义的固有属性。
- `Get_Status()` 不关中断，因为它是单字节读；但"读状态"和"读数据"是两次独立操作，二者之间状态可能变化。控制逻辑应先读状态，再读整帧，并在使用前确认状态仍为 ENABLE（或接受一个控制周期内的状态抖动）。

### 6.3 三套序号：遥测、命令、ACK

| 序号 | 产生者 | 存储 | 用途 | 注意 |
| --- | --- | --- | --- | --- |
| 遥测 Sequence | 设备 | `Data_Telemetry.Sequence` | 判断设备是否在推进；上层可算丢帧 | 16 位循环；模块只比较"是否变化" |
| 命令 Sequence | `Class_OPS` | `Next_Command_Sequence` / `Last_Command_Sequence` | 让 ACK 能对应到具体命令 | 仅 `HAL_OK` 后自增；失败不消耗 |
| ACK Sequence | 设备 | `Data_ACK.Sequence` | 与命令序号匹配 | 模块不校验匹配，只保存 |

丢帧估算：若上层连续读到序号 `a` 和 `b`，丢失帧数约为 `(b - a - 1) & 0xFFFF`。模块没有提供统计接口，需要时可在应用层做。

命令/ACK 匹配的坑：`Data_ACK` 只保留最后一帧，如果连续发两条命令，第一条的 ACK 可能被第二条覆盖；如果设备回 ACK 较慢，还可能拿到上一条命令的 ACK。稳妥做法是**一次只允许一条在途命令**，记录发出时的序号，收到相同序号再发下一条。

### 6.4 DMA 缓冲区所有权与 `gState` 互斥

发送路径的关键事实：`HAL_UART_Transmit_DMA` **不会复制数据**，它把 `Tx_Buffer` 的地址交给 DMA 控制器。函数返回时数据还在 RAM 里等着被搬运。因此：

1. `Tx_Buffer` 必须是成员（生命周期覆盖整个发送过程），不能是局部数组。
2. DMA 完成前改写 `Tx_Buffer` 会把帧写坏，所以 `Send_Command` 在组帧前检查 `huart->gState == HAL_UART_STATE_READY`。
3. 检查通过后，`HAL_UART_Transmit_DMA` 把 `gState` 置为 `HAL_UART_STATE_BUSY_TX`；DMA 传输完成中断里 HAL 再把它恢复为 READY（HAL 1.8.5 的实现见 `stm32f4xx_hal_uart.c:1379-1435` 及 DMA 完成回调）。
4. 接收使用独立的 `RxState`，所以"发送忙"不影响接收；这也是为什么可以用同一个 UART 同时收发而不会互相阻塞。

这个互斥只对"同一时刻只有一个发送者"有效。它**不是锁**：两个任务可能都读到 READY 后同时继续。要支持多发送者，必须加临界区或 RTOS 互斥量，并把"检查 + 组帧 + 启动 DMA"整体保护起来。

### 6.5 CRC 覆盖范围与查表实现

为什么 CRC 从 Version 开始，而不是从帧头开始：

- `AA 55` 是同步字节，本身用于找帧边界，不携带信息；
- `A5` 是帧尾定界符；
- Version/Type/Len 决定**如何解释后续字节**，是最不能出错的部分；
- 载荷是业务数据，必须校验。

如果只校验载荷，长度字段被改成 255 时，解析器会一直等到 263 字节，期间正常帧全部被堵住——这正是要把 LEN 纳入 CRC 的原因。

为什么用软件查表而不是 STM32 的硬件 CRC：F4 的 CRC 外设是 32 位 CRC，多项式/初值/字节序与协议不一致，配置成本高且会引入外设依赖；256 项表只占 512 B Flash，33 字节一帧的查表开销可以忽略。

### 6.6 状态帧与"最大通用帧"

`Rx_Buffer` 取 263 字节（`dvc_ops.h:104`）是一个**精确设计**，不是随手取大：

- 协议最大帧 = 帧头 2 + 版本 1 + 类型 1 + 长度 1 + 载荷 255 + CRC 2 + 帧尾 1 = 263；
- 状态帧是唯一长度可变的类型，必须能整帧缓存后跳过；
- 若缓冲小于 263，遇到长状态帧会越界或被迫提前丢弃；若大于 263，则浪费 RAM。

因此"263"同时是**协议上限**和**缓冲区边界**。第 8 章的仿真专门构造了 263 字节状态帧，验证缓冲恰好容纳且不溢出。也正因为这个等式依赖"LEN 是 1 字节"，如果未来协议改成 2 字节长度，缓冲区和解析逻辑都必须同步修改。

---

## 7 集成与接线（当前仓库状态）

### 7.1 已完成的接线与缺失项

| 项目 | 状态 | 证据 |
| --- | --- | --- |
| 源文件加入构建 | 已完成 | `CMakeLists.txt:62` |
| 头文件搜索路径 | 已完成 | `CMakeLists.txt:77` |
| 编译产物存在 | 是 | `build/Debug/CMakeFiles/EI.dir/Code/Module/OPS/dvc_ops.cpp.obj` |
| 底盘类声明持有 OPS 指针 | 已完成 | `crt_mw.h:6`、`crt_mw.h:62` |
| 底盘初始化绑定 OPS | 已完成 | `crt_mw.cpp:41-47`（`OPS = __OPS`，随后读一次航向） |
| `Class_OPS` 实例 | **已创建** | `robot.cpp:19`（`Class_OPS ops;`） |
| OPS 接收回调绑定 | **已完成** | `robot.cpp:119-122` + `robot.cpp:135`（`UART_Init(&huart1, UART_OPS_Call_Back, 264)`） |
| 100 ms 存活检查调度 | **仍未调度** | 全工程只有函数定义，没有调用点 |
| 底盘 `Class_Chassis_MW` 实例与 Init | **已完成** | `robot.cpp:20`、`robot.cpp:137` |
| 控制环读取 OPS | **已生效** | `crt_mw.cpp:108-132`（`Resolve_PID` 每 2 ms 取一帧快照） |

**结论**：`dvc_ops` 已经接入业务并在持续收帧。**唯一遗留缺口是 100 ms 存活检测**：`OPS_Status` 的初值是 `OPS_Status_ENABLE`，而唯一的离线判定入口 `TIM_100ms_Alive_PeriodElapsedCallback()` 没有任何调用点，所以即使拔掉串口，底盘仍会认为 OPS 在线，用最后一帧（或全 0）位姿继续闭环。补法见 §7.2 末尾。

### 7.2 当前接入代码（`robot.cpp` 实际实现）

```cpp
// robot.cpp:19-20
Class_OPS ops;
Class_Chassis_MW Chassis;

// robot.cpp:119-122
void UART_OPS_Call_Back(uint8_t *Buffer, uint16_t Length)
{
  ops.UART_RxCpltCallback(Buffer, Length);
}

// robot.cpp:134-138
ops.Init(&huart1);
UART_Init(&huart1, UART_OPS_Call_Back, 264);   // 缓冲需覆盖 263 B 状态帧
Chassis.Init(&ops);
```

解算任务（`robot.cpp:209-220`）每 2 ms 取数，`Resolve_PID` 内部再取整帧快照。当前**没有** 100 ms 调度。

**建议补上 100 ms 存活检测**（放在解算任务里按 50 次分频即可，无需新任务）：

```cpp
void StartChassis_ResolutionTASK(void *argument)
{
  uint8_t div_100ms = 0;
  uint32_t tick = osKernelGetTickCount();
  for (;;)
  {
    Chassis.Set_Target_Global_X(Target_Global_X);
    Chassis.Set_Target_Global_Y(Target_Global_Y);
    Chassis.Set_Target_Angle(Target_Yaw);
    Chassis.TIM_2ms_Resolution_PeriodElapsedCallback();

    if (++div_100ms >= 50)                       // 2 ms × 50 = 100 ms
    {
      div_100ms = 0;
      ops.TIM_100ms_Alive_PeriodElapsedCallback();   // 漏掉这行，OPS 永不掉线
    }

    tick += 2;
    osDelayUntil(tick);
  }
}
```

也可以新建低优先级任务（若不想动解算任务）：

```cpp
void StartOPSTASK(void *argument)
{
  (void)argument;
  for (;;)
  {
    ops.TIM_100ms_Alive_PeriodElapsedCallback();
    osDelay(100);
  }
}
```

控制侧读取方式（一次取整帧，避免混帧；`Resolve_PID` 已按此实现）：

```cpp
if (ops.Get_Status() == OPS_Status_ENABLE)
{
  const Struct_OPS_Telemetry_Data pose = ops.Get_Telemetry_Data();
  // 后续 PID/逆解全部使用 pose 中的同一帧数据
}
else
{
  // 离线：清目标、复位积分、停车
}
```

如果设备默认周期不是 10 ms，可在首次 ENABLE 后设置一次（注意 ACK 处理）：

```cpp
static bool period_configured = false;
if (!period_configured && OPS.Get_Status() == OPS_Status_ENABLE)
{
  if (OPS.Set_Send_Period(10U) == HAL_OK)
  {
    period_configured = true;
  }
}
```

### 7.3 接入后的时序关系

```text
上电
  main(): HAL_Init / 时钟 / GPIO / DMA / TIM / CAN / USART1 / USART6
     │
  Robot_Init(): 关中断
     ├─ ops.Init(&huart1)             绑定管理对象
     ├─ UART_Init(&huart1, cb, 264)   启动 DMA，接收就绪
     ├─ Chassis.Init(&ops)            读初始航向（此时可能还是 0）
     └─ 开中断
     │
  调度器启动
     ├─ Chassis_ResolutionTask 每 2 ms：取整帧 → PID/逆解
     │    └─ 每 50 次（100 ms）：ops.TIM_100ms_Alive_PeriodElapsedCallback()  ← 当前缺失
     ├─ Chassis_ControlTask 16–24 ms：Start_Motor → Output_To_Motor
     └─ SynexTask 每 2 ms：读 ops 的 X/Y/Yaw 上报
```

注意：`Chassis.Init` 在 `crt_mw.cpp:46` 里调用 `Get_Angle_Yaw()` 捕获初始航向。如果此时 OPS 还没收到第一帧，读到的是 0，底盘会把 0 当作目标航向。**更稳妥的顺序**是等 OPS 首次 ENABLE 后再设置 `Target_Angle`，或把初始化航向显式传给底盘。当前 `Class_Chassis_MW` 没有提供这种延迟设置接口；一个折中做法是在解算任务第一次看到 `Get_Status() == ENABLE` 时调用一次 `Chassis.Set_Target_Angle(ops.Get_Angle_Yaw())`。

### 7.4 接入自检清单

- [x] `ops` 与 `Chassis` 是全局/静态对象，不是局部变量。
- [x] 初始化顺序为 `ops.Init` → `UART_Init` → `Chassis.Init`。
- [x] 回调函数签名与 `UART_Call_Back` 一致，并且只绑定到 `huart1`。
- [x] `huart1` 没有被其他模块（Synex、调试输出）占用。
- [x] `UART_Init` 的长度参数 264，覆盖 263 B 最长状态帧。
- [ ] **100 ms 检查已调度**（当前未做，见 §7.2）。
- [x] 控制环一次读取整帧（`Resolve_PID`）。
- [ ] 控制前检查 `Get_Status()`，离线时停车并清 PID（底盘侧由状态机兜底，但需 R5 补上才有意义）。
- [ ] 命令发送只在单一任务中调用，且处理 `HAL_BUSY`（当前未使用命令接口）。
- [ ] ACK 匹配策略明确（当前未使用命令接口）。
- [ ] 用逻辑分析仪/串口助手确认设备实际帧格式与第 3 章一致。

---

## 8 静态验证与数据

本章记录撰写文档时做的独立复核。**全部是静态/等价模型验证，不等于硬件联调**：本模块已随 `Debug` 构建编译通过，但没有烧录、没有示波器抓包。

### 8.1 CRC 表与参数复核

| 检查项 | 方法 | 结果 |
| --- | --- | --- |
| 表项完整性 | 从源码提取 256 个 `0xXXXXU` 常量 | 256 项 |
| 表项正确性 | 用 0x1021、MSB-first 重新生成 256 项逐项比对 | **256/256 一致** |
| 参数等价性 | 按源码算法对 `"123456789"` 计算 | **0x29B1**，等于 CRC-16/CCITT-FALSE 标准校验值 |
| 覆盖范围 | 阅读 `CRC_16(&Rx_Buffer[2], Frame_Length - 5U)` | Version(1) + Type(1) + LEN(1) + Payload(LEN)，共 LEN+3 字节 |
| 示例帧 CRC | 用源码表复算 4 个示例帧 | 与手工组帧结果一致（见 3.9） |

### 8.2 解析器等价仿真

用 JavaScript 按 `dvc_ops.cpp:91-170` 的逻辑逐语句复刻（相同的 263 字节缓冲、相同的丢 1 字节策略、相同的长度/CRC 判据），输入合成字节流。结果如下：

| 用例 | 输入 | 解出帧 | 缓冲最大占用 | 结论 |
| --- | --- | --- | --- | --- |
| T1 多帧粘连 | 遥测 38 + ACK 16 + 遥测 38 + 命令 15 | 3（命令帧被跳过） | 38 B | 一次回调含多帧可全部消费；0x10 不解析 |
| T2 垃圾前缀 + 拆包 | 11 B 垃圾 + 遥测分 7/31 两次送入 + ACK | 2（遥测、ACK） | 38 B | 重同步与跨突发重组正常 |
| T3 坏 CRC 后跟好帧 | 遥测 CRC 改坏 + ACK | 1（ACK） | 38 B | 坏帧逐字节丢弃后恢复，后续帧不受影响 |
| T4 0xAA 洪水 | 1000 × 0xAA | 0 | 2 B | 不会把连续 0xAA 误判成长帧，缓冲几乎不增长 |
| T5 最长状态帧 | Type=0x12、LEN=255 | 1（跳过） | **263 B** | 缓冲恰好容纳最大帧，无溢出 |
| T6 状态帧 + 遥测 | 263 B 状态帧 + 38 B 遥测 | 2（状态跳过、遥测解出） | 263 B | 长帧之后仍能正常解析 |
| T7 错误 LEN + 好帧 | 遥测 LEN 字节改为 31 + ACK | 1（ACK） | 16 B | 长度不一致立即丢 1 字节，不等待 |
| T8 随机噪声 | 5000 个随机字节 | 0 | 2 B | 无假帧；随机流不会撑大缓冲 |

补充观察：

- T1 中命令帧没有被解出，是因为接收解析器的 `switch` 没有 `0x10` 分支；这是**有意的不对称**，不是 bug。设备正常不会向主机发命令帧。
- T4/T8 中缓冲最大占用只有 2 B，说明"随机字节几乎不可能凑出 AA 55 02"的直觉成立；即使凑出，也会在长度/CRC 处被丢弃，不会长期占住 263 B。
- T5 的 263 B 占用正好等于 `sizeof(Rx_Buffer)`，验证了"缓冲大小 = 最大帧"的设计；若以后 LEN 变宽，必须同步扩大缓冲。

### 8.3 边界与不变量

| 不变量 | 说明 | 验证 |
| --- | --- | --- |
| `Rx_Length <= 263` | 最大帧不超过缓冲 | T5 恰好 263，其他用例更小 |
| 每次 `Try_Process_Frame` 返回 true 必消费 ≥1 字节 | 否则循环可能不终止 | 解析成功消费整帧；失败丢 1 字节；无其他 true 分支 |
| 返回 false 时数据不足一帧 | 不会丢数据 | 第 109、120、148 行三个提前返回 |
| CRC 校验前不消费 | 坏帧不会被解码 | 第 154–159 行先校验，第 161 行才解码 |
| 临界区内只做复制 | 关中断时间可控 | `Read_Snapshot` 仅一次结构体拷贝 |

### 8.4 带宽与时间估算

| 项目 | 数值 | 说明 |
| --- | --- | --- |
| 921600 8N1 有效字节率 | 92,160 B/s | 每字节 10 bit（1 起始 + 8 数据 + 1 停止） |
| 单帧遥测传输时间 | 约 412 µs | 38 B × 10.85 µs |
| 100 Hz 遥测占用 | 3.8 kB/s，约 4.1% | 38 B × 100 |
| 50 Hz 遥测占用 | 1.9 kB/s，约 2.1% | 38 B × 50 |
| 单帧解析 CRC | 33 次查表，约百周期量级 | 168 MHz 下远小于 10 µs |
| 100 Hz 下解析占 CPU | < 0.1% | 按 10 µs/帧估算 |
| 命令帧 | 15 B，偶发 | 不构成带宽压力 |

结论：在 921600 波特率下，这个协议和解析规模对 STM32F407 的压力可以忽略；真正的风险在"中断里做重活"和"临界区过长"，而本模块两者都控制得很好。

### 8.5 构建产物中的静态栈证据

仓库里已有上一次构建生成的 `.su` 文件（`build/Debug/CMakeFiles/EI.dir/Code/Module/OPS/dvc_ops.cpp.su`），记录了每个函数的静态栈用量：

| 函数 | 源文件行 | 静态栈（字节） |
| --- | --- | --- |
| `Init` | 69 | 16 |
| `Get_Telemetry_Data` | 81 | 16 |
| `Get_ACK_Data` | 86 | 0 |
| `UART_RxCpltCallback` | 91 | 24 |
| `Try_Process_Frame` | 107 | 32 |
| `Discard_Stream_Prefix` | 166 | 8 |
| `CRC_16` | 44 | 16 |
| `Data_Process` | 172 | 16 |
| `TIM_100ms_Alive_PeriodElapsedCallback` | 213 | 0 |
| `Send_Command` | 233 | 32 |

注意这是 `-fstack-usage` 的静态估算，不含被调函数与中断嵌套；实际最坏路径约 32 + 16 + 16 字节量级，对 FreeRTOS 任务栈（通常 1–4 KB）和中断栈都非常宽松。

---

## 9 风险、限制与改进建议

### 9.1 风险清单

| 编号 | 级别 | 位置 | 问题 | 建议 |
| --- | --- | --- | --- | --- |
| R1 | ~~高~~ **已修复** | `crt_mw.cpp:110` | 旧版控制环三次 getter 各自复制整帧且不检查在线状态，可能混帧 | 已改为一次 `Get_Telemetry_Data()` 快照（见 §9.2） |
| R2 | ~~高~~ **已修复** | `robot.cpp` | 旧版 OPS 未实例化、未绑回调 | 已接入（§7.1） |
| R3 | 中 | `dvc_ops.cpp:200-208` | ACK 快照只保留最后一帧，且不校验序号；多条在途命令会互相覆盖 | 一次只发一条命令；或扩展 ACK 环形队列 |
| R4 | 中 | `dvc_ops.cpp:252-268` | 发送互斥依赖调用约定，多任务/中断并发会覆盖 Tx_Buffer | 遵守单任务约定；需要时加互斥量或临界区 |
| R5 | **高** | `dvc_ops.cpp:213-231` | 100 ms 存活检测**仍未被调度**；`OPS_Status` 停在初值 `ENABLE`，掉线不可见 | 在解算任务里每 50 次调用一次（§7.2） |
| R6 | 中 | `dvc_ops.cpp:100` | 接收缓冲没有显式容量断言，安全性依赖"最大帧 = 263"这一隐含前提 | 加 static_assert 与防御性检查（见 9.3） |
| R7 | 低 | `dvc_ops.cpp:126-141` | 接收解析器不支持命令帧类型 0x10，设备回显时会被丢弃 | 正常不会发生；若设备会回显，补 RX 分支 |
| R8 | 低 | `dvc_ops.cpp:134-137` | 状态帧载荷未解析，无法读取设备温度/电压/错误码 | 需要时新增结构体与解码分支 |
| R9 | 低 | `dvc_ops.h:67` | 类可拷贝，误拷贝会复制 263 B 缓冲并可能重复绑定串口 | 显式删除拷贝构造与拷贝赋值 |
| R10 | 低 | `dvc_ops.cpp:153` 等 | 依赖目标机小端，代码没有注释说明 | 加注释或编译期断言 |
| R11 | 低 | `drv_uart.cpp:142-149` | UART_Init 对未注册的 UART 不判空，会解引用 nullptr | 接入时确认使用已登记实例 |
| R12 | 低 | `dvc_ops.cpp:233-274` | 返回值是 HAL 状态而非执行结果，容易被误解 | 已在头文件注释说明；上层按 ACK 判定 |

### 9.2 三个最需要处理的问题

**R1：混帧与在线状态（已修复）**

旧版 `crt_mw.cpp` 的写法是"三次 getter 分别读"：

```cpp
// 旧代码（已删除）
float yaw_error = Get_Shortest_Yaw_Error(Target_Angle, OPS->Get_Angle_Yaw());
...
PID_Global_X.Set_Now(OPS->Get_Global_X());
...
PID_Global_Y.Set_Now(OPS->Get_Global_Y());
```

三次调用之间可能插入新的遥测帧，得到"Yaw 来自第 N 帧、X 来自第 N+1 帧、Y 来自第 N+2 帧"的组合。现在 `Resolve_PID`（`crt_mw.cpp:108-132`）已改为一次快照：

```cpp
const auto pose = OPS->Get_Telemetry_Data();
Angle_Yaw = pose.Yaw;
const float yaw_error =
    OPS_Yaw_Direction * Get_Shortest_Yaw_Error(Target_Angle, Angle_Yaw);
...
PID_Global_X.Set_Now(pose.Global_X);
PID_Global_Y.Set_Now(pose.Global_Y);
```

这解决了混帧，但**没有**解决"离线时仍用最后一帧"的问题——那由 100 ms 存活检测（R5）与底盘状态机负责。

**R3：ACK 覆盖**

设备回 ACK 的时刻不确定，连续两条命令的 ACK 可能只看到后一条。若业务需要确认每条命令，应：

1. 一次只发一条，收到匹配序号的 ACK 或超时后再发下一条；
2. 或在模块内加 4 深度环形队列，保存序号、命令、状态和值，由上层按序号取。

**R5：离线误判**

设备若被配置成 100 ms 或更慢上报，而检查周期也是 100 ms，则每次检查都可能恰好看到"序号未变"，状态在 ENABLE/DISABLE 之间抖动。两种修法：

- 应用层保证设备周期 ≤ 50 ms（推荐 10–20 ms）；
- 或把检查函数改为"连续 N 次未变化才离线"，N 可配置（例如 3 次，即 300 ms）。

### 9.3 可选改进代码

**（1）编译期容量断言**（放在 `Try_Process_Frame` 开头即可）：

```cpp
static_assert(8U + 255U == sizeof(Rx_Buffer),
              "Rx_Buffer must hold the maximum OPS frame (8 + 255)");
```

**（2）防御性容量检查**（即使断言成立也建议加，防止未来改协议时忘改缓冲）：

```cpp
// 在 UART_RxCpltCallback 的追加处
if (Rx_Length >= sizeof(Rx_Buffer))
{
  Discard_Stream_Prefix(1U);   // 丢弃最旧字节，保证不会越界
}
Rx_Buffer[Rx_Length++] = Rx_Data[i];
```

**（3）禁止拷贝**（加在 `Class_OPS` 的 public 区）：

```cpp
Class_OPS(const Class_OPS &) = delete;
Class_OPS &operator=(const Class_OPS &) = delete;
```

**（4）ACK 队列骨架**（如需支持多条在途命令）：

```cpp
// dvc_ops.h
static constexpr uint8_t ACK_QUEUE_SIZE = 4;
Struct_OPS_ACK_Data ACK_Queue[ACK_QUEUE_SIZE];
volatile uint8_t ACK_Write_Index = 0;
volatile uint8_t ACK_Read_Index = 0;

// Data_Process 的 ACK 分支追加：
ACK_Queue[ACK_Write_Index] = Data;
ACK_Write_Index = (ACK_Write_Index + 1U) % ACK_QUEUE_SIZE;
if (ACK_Write_Index == ACK_Read_Index)
{
  ACK_Read_Index = (ACK_Read_Index + 1U) % ACK_QUEUE_SIZE; // 覆盖最旧
}
```

并新增 `bool Pop_ACK(Struct_OPS_ACK_Data &Out)` 供任务读取。注意队列读写跨中断/任务，仍需临界区，或严格遵守单生产者/单消费者并使用 `volatile` 索引。

**（5）错误回调时重置解析状态**（需要 `drv_uart` 配合）：在 `HAL_UART_ErrorCallback` 重启接收前调用 `OPS.Reset_Rx_State()`，把 `Rx_Length` 清零，避免半帧跨错误残留。当前没有该接口，属于可选增强。

### 9.4 不建议改动的部分

- **不要移除逐字节解析**：改成"整段 memcpy"会破坏 263 字节上限和一次多帧的处理。
- **不要把 263 改成 512**：看似更安全，实际会让"最大帧"约束失效，且与状态帧长度校验的推断脱节。
- **不要在中断里加日志/延时**：当前中断路径只有比较、CRC 和 32 字节赋值，已经接近最简。
- **不要把 `OPS_Status` 改成非 volatile**：编译优化可能把它缓存在寄存器里，导致任务永远读到旧值。

---

## 10 附录

### 10.1 命令码与 ACK 状态速查

| 命令码 | 名称 | 参数 | 封装 |
| --- | --- | --- | --- |
| 0x03 | 设置上报周期 | 周期 (ms) | `Set_Send_Period(uint32_t)` |
| 0x09 | 重启 | 0 | `Reboot()` |
| 0x0E | 位置清零 | 0 | `Clear_Position()` |
| 0x0F | 设置轮径 | 轮径 (mm) | `Set_Wheel_Diameter(uint16_t)` |

| ACK 状态 | 值 | 含义 |
| --- | --- | --- |
| OK | 0x00 | 成功 |
| Invalid_Parameter | 0x01 | 参数非法 |
| Unsupported | 0x02 | 命令不支持 |
| Execution_Failed | 0x03 | 执行失败 |

### 10.2 返回值语义

| 返回值 | 数值 | `Send_Command` 中的含义 | 调用方应做什么 |
| --- | --- | --- | --- |
| `HAL_OK` | 0 | 已提交 DMA 发送 | 等待 ACK 或超时；不要立刻发下一条 |
| `HAL_ERROR` | 1 | 管理对象/句柄/DMA 为空，或命令码非法，或 DMA 启动失败 | 检查初始化与命令码；不要原样重试 |
| `HAL_BUSY` | 2 | 上一条命令的 DMA 仍在发送 | 稍后重试；不要忙等 |

注意：返回值不反映设备是否执行成功，执行结果只能看 ACK 的 `Status` 与 `Sequence`。

### 10.3 关键常量与大小

| 项目 | 值 | 来源 |
| --- | --- | --- |
| 帧头 | 0xAA 0x55 | `dvc_ops.cpp:113-114`、`256-257` |
| 协议版本 | 0x02 | `dvc_ops.cpp:115`、`258` |
| 帧尾 | 0xA5 | `dvc_ops.cpp:154`、`266` |
| 遥测载荷 / 帧长 | 30 / 38 B | `dvc_ops.cpp:129` |
| ACK 载荷 / 帧长 | 8 / 16 B | `dvc_ops.cpp:132` |
| 命令载荷 / 帧长 | 7 / 15 B | `dvc_ops.cpp:260` |
| 状态帧最大帧长 | 263 B | `dvc_ops.h:104` |
| `Struct_OPS_Telemetry_Data` | 32 B | 2 + 2 填充 + 7×4 |
| `Struct_OPS_ACK_Data` | 8 B | 2 + 1 + 1 + 4 |
| `Rx_Buffer` | 263 B | `dvc_ops.h:104` |
| `Tx_Buffer` | 15 B | `dvc_ops.h:106` |
| CRC 表 | 512 B Flash | `dvc_ops.cpp:8-41` |
| 驱动接收缓冲 | 512 B | `drv_uart.h:27`、`drv_uart.h:44` |
| USART1 波特率 | 921600 / 8N1 | `usart.c:46-53` |

### 10.4 函数与行号索引

| 内容 | dvc_ops.h | dvc_ops.cpp |
| --- | --- | --- |
| CRC 表 | - | 8–41 |
| `CRC_16` | - | 43–53 |
| `Read_Snapshot` | - | 55–66 |
| `Init` | 70 | 69–79 |
| `Get_Telemetry_Data` | 81 | 81–84 |
| `Get_ACK_Data` | 82 | 86–89 |
| `Get_Status` | 71 | 115–118 |
| `Get_Global_X` | 72 | 119–122 |
| `Get_Global_Y` | 73 | 123–126 |
| `Get_Angle_Yaw` | 74 | 127–130 |
| `Get_Velocity_X` | 75 | 131–134 |
| `Get_Velocity_Y` | 76 | 135–138 |
| `Get_Accelerate_X` | 77 | 139–142 |
| `Get_Accelerate_Y` | 78 | 143–146 |
| `UART_RxCpltCallback` | 83 | 91–105 |
| `Try_Process_Frame` | 110 | 107–164 |
| `Discard_Stream_Prefix` | 111 | 166–170 |
| `Data_Process` | 112 | 172–211 |
| `TIM_100ms_Alive_PeriodElapsedCallback` | 84–85 | 213–231 |
| `Send_Command` | 87–88 | 233–274 |
| `Set_Send_Period` | 89 | 151–154 |
| `Reboot` | 90 | 155–158 |
| `Clear_Position` | 91 | 159–162 |
| `Set_Wheel_Diameter` | 92 | 163–166 |
| `Get_Last_Command_Sequence` | 94 | 147–150 |
| 遥测结构体 | 41–51 | - |
| ACK 结构体 | 54–60 | - |

### 10.5 术语表

| 术语 | 含义 |
| --- | --- |
| OPS | 本项目中 Odom1lite OPS V2 里程计模块的简称 |
| 遥测（Telemetry） | 设备主动上报的位姿/速度/加速度帧，Type=0x01 |
| ACK | 设备对命令的应答帧，Type=0x11 |
| 帧同步 | 从连续字节流中识别帧边界的过程 |
| 重同步 | 失步后逐字节滑动重新寻找帧头 |
| 快照（Snapshot） | 在临界区内复制的一份完整帧数据，供任务无锁读取 |
| PRIMASK | Cortex-M 的中断屏蔽寄存器；置 1 关闭可屏蔽中断 |
| DMA IDLE | UART 空闲线检测触发的 DMA 接收完成事件 |
| CCITT-FALSE | CRC-16 的一种参数组合：poly 0x1021、init 0xFFFF、非反射 |
| 在途命令 | 已发送但尚未收到对应 ACK 的命令 |

### 10.6 复核方法、局限与后续步骤

**本文做了什么**

- 只读阅读 `dvc_ops.h` / `dvc_ops.cpp`，以及 `drv_uart`、`crt_mw`、`robot.cpp`、`usart.c`、`stm32f4xx_it.c` 等相关文件。
- 用脚本提取源码 CRC 表，按 0x1021 重新生成并逐项比对。
- 用脚本按源码算法复算 4 个示例帧的 CRC 与完整十六进制。
- 用等价模型复刻解析器，构造 8 组输入（多帧、垃圾、拆包、坏 CRC、AA 洪水、最长状态帧、错误长度、随机噪声）。
- 阅读仓库中已有的 `.su` 构建产物获取静态栈数据。

**本文没有做什么**

- 没有烧录、上机运行；没有用示波器/逻辑分析仪抓取真实设备帧。
- 没有核对 OPS 厂家手册（仓库中未提供），第 3 章的协议格式是由代码反推的。

**建议的后续步骤**

1. **硬件抓包**：用逻辑分析仪或 USB 转串口在 921600 下抓取设备上电后的前几百帧，确认帧头、LEN、CRC 与第 3 章一致。
2. **补 100 ms 存活调度**（§7.2），并确认拔掉串口后 100–200 ms 内 `Get_Status()` 变为 `DISABLE`。
3. **单元测试**：把 `Try_Process_Frame` 的逻辑抽到主机侧测试（可复用第 8 章的 8 组用例），覆盖 263 字节边界。
4. **联调**：按第 7 章接入后，先观察 `Get_Status()` 是否稳定 ENABLE，再按底盘文档 §3.7 验证位置/航向单位与符号。
5. **参数确认**：确认设备实际上报周期，必要时用 `Set_Send_Period` 调整并验证 ACK。

---

> 文档结束。本文对应源码：`dvc_ops.h`（168 行）、`dvc_ops.cpp`（274 行），文档生成日期 2026-11-13。
