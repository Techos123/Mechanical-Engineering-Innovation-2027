# PD42S1 闭环步进电机 CAN 驱动模块：架构与逐行代码详解

> 讲解对象：[`dvc_motor_pd42s1.h`](../Code/Module/Device/Motor/Motor_PD42S1/dvc_motor_pd42s1.h)（74 行）与 [`dvc_motor_pd42s1.cpp`](../Code/Module/Device/Motor/Motor_PD42S1/dvc_motor_pd42s1.cpp)（198 行）。
> 文档日期：2026-11-15。
> 工程位置：`D:/EI`，STM32F407 + FreeRTOS（1 kHz 节拍）+ STM32 HAL，经典 bxCAN。
> 核对方式：只读静态阅读 + PD42S1 用户手册 V1.2 指定章节逐条核对 + 独立 Python 脚本复核（全部命令帧字节、校验和、单位换算、边界值）+ HAL 源码核对。该驱动已在 2026-11-15 通过仓库 Debug 构建（`scripts/build.ps1`，exit 0，FLASH 32400 B / RAM 28432 B）和 clang-format 校验。**仍未上机，本次文档同步未修改任何源码。**
> 文档定位：既讲"这个模块怎么用"，也讲"这 272 行代码每一行在做什么、为什么这样做、哪里可能出问题"。

---

## 目录

- [0 结论摘要](#0-结论摘要)
- [1 模块概览](#1-模块概览)
- [2 系统架构](#2-系统架构)
- [3 协议帧格式（代码与手册对照）](#3-协议帧格式代码与手册对照)
- [4 dvc_motor_pd42s1.h 逐行讲解](#4-dvc_motor_pd42s1h-逐行讲解)
- [5 dvc_motor_pd42s1.cpp 逐行讲解](#5-dvc_motor_pd42s1cpp-逐行讲解)
- [6 关键机制专讲](#6-关键机制专讲)
- [7 集成与调用现状](#7-集成与调用现状)
- [8 静态验证与数据](#8-静态验证与数据)
- [9 风险、限制与改进建议](#9-风险限制与改进建议)
- [10 附录](#10-附录)

阅读建议：想快速上手看第 1、3、7 章；要改代码看第 4、5、9 章；要核对协议字节看第 3、8 章。

---

## 0 结论摘要

| 维度 | 结论 |
| --- | --- |
| 代码规模 | 头文件 74 行（1 个类、10 个普通公有方法 + 1 个 inline getter、1 个保护方法、9 个数据字段）；源文件 198 行（2 个初始化、2 个运动指令、4 个状态指令、1 个无状态查询、1 个接收解析） |
| 模块定位 | 单类设备驱动：把"输出轴角速度 / 电机轴编码器计数 / 状态命令"翻译成 PD42S1 自定义协议的 CAN 扩展帧，并把 `0x30` 到位应答收敛成一个 `bool` |
| 协议形态 | 所有帧统一为 `C5 / 从机地址 / 功能码 / 数据… / SUM8 / 5C`；`SUM8` 为前面所有字节的 8 位累加和；多字节字段大端；CAN 层用 29 位扩展帧、经典 CAN、1 Mbps |
| 命令集合 | `0xF1` 速度、`0xF2` 绝对位置、`0xFA` 使能/失能、`0xFB` 清状态、`0xFC` 刹车、`0x30` 查询到位 |
| 长度与分帧 | `0xF1` 共 11 B → 8+3 两帧；`0xF2` 共 13 B → 8+5 两帧；状态命令 5/6 B、查询 5 B、应答 7 B 均为单帧 |
| 反馈能力 | **只保留到位标志**（有意删减版）；没有电流、位置、速度反馈，没有反馈时间戳与有效性标志 |
| 并发模型 | 发送、查询、使能全部在 RTOS 任务上下文；接收解析在 CAN RX FIFO0 中断上下文；跨上下文共享的可变状态只有一个 `volatile bool`；驱动内已无临界区 |
| 接入状态 | 已编译进工程（2026-11-15 Debug 构建通过）；机械臂（CAN2，绝对位置模式）已实例化并在 ArmTask 中运行；底盘速度模式代码（CAN1）已编译但**没有任何实例**；`Set_Status_ENABLE`、`Set_Status_DISABLE`、`Clear_State`、`Brake`、`Get_Position_Reached` 在整个仓库中**没有调用者** |
| 主要限制 | 发送统一为"尽力而为"，失败静默（明确的设计取舍）；位置命令无邮箱预检，极端情况下可能只发出半帧；状态命令与查询失败不可见；`Init_Absolute_Position_Mode` 不设置 `Gearbox_Rate`，旧值可残留；到位标志无新鲜度，应用层每个循环（约 7~11 ms）重发绝对位置命令会不断清除它；`0xF1` 的 0 速度不在手册 0.1~6000 RPM 范围内；NaN 无防护 |
| 一句话总结 | 一个"够用就好"的精简驱动：只做速度与绝对位置两种运动、只回收到位一个反馈，把协议细节、单位换算与分帧压在类内部，查询帧则完全无状态、交给应用层调度；上层看到的是 `rad/s`、编码器计数和一个 `bool`。 |

---

## 1 模块概览

### 1.1 一句话定位

`Class_Motor_PD42S1` 是 PD42S1 闭环步进驱动器的**协议适配层**：它不配置 CAN 外设、不创建任务、不分配堆内存，只负责

1. 保存一份"从机地址 + 减速比 + 加减速 + 速度/限位"配置；
2. 把上层物理量按协议换算、组帧、算校验、拆成两帧 CAN 报文发出；
3. 用一次组帧、一次发送的**无状态**方式发出 `0x30` 到位查询；
4. 在 CAN 接收回调中按字节模板 + 校验和 + 从机地址识别应答，刷新到位标志。

它不负责：CAN 波特率/过滤器/引脚（`Core/Src/can.c` + `drv_can.cpp`）、任务创建与调度（`robot.cpp`）、角度↔计数换算策略（`crt_decare.cpp`）、轮速解算（`crt_mw.cpp`），也**不记录自己处于速度模式还是位置模式**。

### 1.2 两个文件

| 文件 | 行数 | 职责 |
| --- | --- | --- |
| [`dvc_motor_pd42s1.h`](../Code/Module/Device/Motor/Motor_PD42S1/dvc_motor_pd42s1.h) | 74 | 类接口、全部配置与运行状态字段、inline getter、include guard |
| [`dvc_motor_pd42s1.cpp`](../Code/Module/Device/Motor/Motor_PD42S1/dvc_motor_pd42s1.cpp) | 198 | 初始化、速度/位置组帧发送、状态命令、无状态查询、接收解析、匿名命名空间常量 |

包含关系：

```text
dvc_motor_pd42s1.cpp
   ├── #include "dvc_motor_pd42s1.h"     (cpp:6)
   │      └── #include "drv_can.h"       (h:9)
   │             ├── "sys_timestamp.h"   → 时间戳（本模块未使用）
   │             ├── "can.h"             → CAN_HandleTypeDef / hcan1 / hcan2
   │             └── <string.h>
   ├── #include "alg_basic.h"            (cpp:8)
   │      ├── "arm_math.h"
   │      └── <float.h>
   ├── #include <cmath>                  (cpp:10)
   └── #include <cstdint>                (cpp:11)
```

值得注意：头文件**只**依赖 `drv_can.h`，而 `drv_can.h` 再引入 `can.h`，所以 `CAN_HandleTypeDef`、`CAN_RxHeaderTypeDef` 都是间接获得的。模块对硬件的"依赖面"只有 `drv_can.h` + `alg_basic.h` + 两个标准库头文件，移植到别的 CAN 外设时改动面很小。

### 1.3 依赖与分层边界

```text
┌──────────────────────────────────────────────────────────────────────────┐
│ 应用层                                                                   │
│   Code/App/robot.cpp（组合根、CAN2 回调、ArmTask）                       │
│   Code/App/Arm/crt_decare.*（3 关节机械臂，绝对位置模式）                │
│   Code/App/Chassis/Mecanum_for_42/crt_mw.*（速度模式，未实例化）         │
└─────────────────────────────┬────────────────────────────────────────────┘
                              │ 公开 API：Init / Set_Target_* / 状态命令 / 查询
┌─────────────────────────────▼────────────────────────────────────────────┐
│ 设备协议层                                                               │
│   Code/Module/Device/Motor/Motor_PD42S1/dvc_motor_pd42s1.*               │
│   单位换算 / 组帧 / 校验 / 分帧 / 无状态查询 / 应答解析                  │
└─────────────────────────────┬────────────────────────────────────────────┘
                              │ 只依赖 drv_can.h + alg_basic.h
┌─────────────────────────────▼────────────────────────────────────────────┐
│ BSP 驱动层                                                               │
│   Code/BSP/Driver/CAN/drv_can.*                                          │
│   过滤器 / RX FIFO0 中断 / 回调分发 / CAN_Transmit_Data                  │
└─────────────────────────────┬────────────────────────────────────────────┘
                              │ HAL_CAN_* / HAL CAN 句柄
┌─────────────────────────────▼────────────────────────────────────────────┐
│ HAL + bxCAN 外设（hcan1 / hcan2，1 Mbps，扩展帧）                        │
└──────────────────────────────────────────────────────────────────────────┘
```

依赖方向严格自上而下：`dvc_motor_pd42s1` 不知道机械臂、底盘、PID 的存在；底盘和机械臂也只通过公有方法使用电机，不碰帧格式。这带来一个直接好处——"换总线/换波特率"只改 `can.c` 和 `CAN_Init` 的调用，"换电机型号"只换一个 `Class_Motor_*` 成员。

### 1.4 六个关键设计决定

| 设计 | 代码证据 | 带来的效果 | 代价 |
| --- | --- | --- | --- |
| 两种初始化用两个 `Init_*`，但**不记录模式** | h:15-23、cpp:20-43 | 每种初始化只写该模式有意义的参数；类里没有 `Enum_Control_Mode` / `Control_Mode`，两个 Init 之后对象不会声称自己"处于"哪种模式 | 模式变成调用方的约定；两个 Init 字段集合不同，混用时会产生残留配置（见 9.2）；发送函数不检查"当前模式" |
| 只保留一个反馈量 | h:46-47、cpp:196-197 | 接收解析极短、RAM 只有 1 字节有效状态、无分帧缓存 | 上层无法知道实际位置/速度/电流，也无法判断反馈新鲜度 |
| 命令帧"8 + 剩余"硬拆两帧 | cpp:70-77、cpp:118-120 | 绕开经典 CAN 单帧 8 字节上限 | 一个逻辑命令被拆到两个邮箱；`0xF1` 有"至少 2 个空邮箱"预检，`0xF2` 没有，极端情况下可能只发出半帧 |
| 查询用"无状态 + 周期调用"而不是定时器/状态机 | cpp:162-173 | 代码只有组帧和一次发送；不占中断、不依赖定时器、不维护在途状态 | 查询节奏完全由应用层决定；与运动指令共用总线，但没有统一节流，需要调用方自律（见 9.5） |
| 接收只做"模板匹配 + 和校验" | cpp:178-197 | 无需状态机、不会因为噪声卡死，最坏只是丢弃 | 只认一种 7 字节应答；`0x30` 以外的一切反馈都被丢弃 |
| 用 `volatile bool` 跨中断传标志 | h:66、cpp:197、h:69-72 | 无锁、无临界区、无队列 | 只有"最后一次值"，没有序号/时间戳，旧应答可能被当成新结果 |

---

## 2 系统架构

### 2.1 分层与调用方向

运行时只有三条调用链：

1. **控制下行（任务上下文）**

   ```text
   StartARMTASK（当前唯一实际运行） / 底盘 2 ms 回调（代码路径，未实例化）
     → Class_Arm_Decare::Set_Pose / Class_Chassis_MW::Output_To_Motor
       → Class_Motor_PD42S1::Set_Target_Position / Set_Target_Omega
         → CAN_Transmit_Data（drv_can）
           → HAL_CAN_AddTxMessage
             → bxCAN 邮箱 → 总线
   ```

2. **查询下行 + 反馈上行（任务发起、中断接收）**

   ```text
   StartARMTASK → Class_Arm_Decare::Process_Position_Query（轮询 3 个关节之一）
     → Class_Motor_PD42S1::Process_Position_Query → 组 5 字节帧 → 发 0x30 查询
   驱动器应答 → CAN2 RX FIFO0 中断
     → HAL_CAN_RxFifo0MsgPendingCallback（drv_can.cpp:246）
       → CAN2_PD42S1_Rx_Callback（robot.cpp:20）
         → Class_Arm_Decare::CAN_RxCpltCallback（遍历 3 个关节）
           → Class_Motor_PD42S1::CAN_RxCpltCallback（按从机地址筛出自己）
             → Position_Reached = (rx[4] == 0x01)
   ```

   注意：查询链在驱动内部**没有**"提交—确认"的第二拍，也没有在途/超时状态；调用一次就发一帧。

3. **状态下行（任务上下文，当前无调用者）**

   ```text
   Set_Status_ENABLE / Set_Status_DISABLE / Clear_State / Brake
     → Send_Simple_Command → 单帧 CAN
   ```

### 2.2 对象模型

```text
Class_Arm_Decare（已实例化）             Class_Chassis_MW（已编译，未实例化）
├── Class_Motor_PD42S1 Motor_Joint[3]    ├── Class_Motor_PD42S1 Motor_Wheel[4]
│     ├── CAN_Handler = &hcan2           │     ├── CAN_Handler = &hcan1
│     ├── Slave_Address = 0x05/06/07     │     ├── Slave_Address = 0x01..0x04
│     └── 位置参数（速度/加速度/限位）    │     └── 速度参数（减速比/加速度）
└── Class_Motor_Servo Motor_Gripper      └── PID ×3 + Class_OPS*
```

- 组合关系，**没有继承、没有虚函数、没有动态内存**：当前固件里实际存在的只有 3 个 `Class_Motor_PD42S1` 对象（机械臂关节），静态分配在 `.bss`。
- 每个对象独立持有一份配置和到位状态，互不共享静态变量；因此同一个类可以安全地实例化任意多个（只要从机地址不同）。
- `CAN_Tx_ID` 是保护成员且**没有**初始化接口，全部实例都使用默认 `0x1001`，靠载荷里的从机地址区分设备。
- 类里没有"当前处于哪种模式"的字段；一个对象是否被当作速度对象或位置对象使用，完全取决于调用方调用了哪些方法。

### 2.3 运行时上下文与共享数据

| 数据 | 写入者 | 读取者 | 保护手段 |
| --- | --- | --- | --- |
| `Position_Reached` | CAN RX 中断（cpp:197） | 任务（getter h:69-72） | `volatile`；单字节对齐写，天然原子 |
| `CAN_Handler` / `Slave_Address` / `Gearbox_Rate` / `Acceleration_*` / `Absolute_Position_Speed_RPM` / `Max/Min_Encoder` | 任务（Init，仅一次） | 任务；中断回调只读 `Slave_Address` | 约定"构造 → 启动任务前完成外设初始化 → Init 早于任何发送"；`CAN_Handler` 只在任务侧使用，回调不使用它 |

结论：真正跨上下文且会被改写的只有 `Position_Reached`；`Slave_Address` 会被中断回调读取，但初始化后不再变化，其余字段都是"单任务初始化、之后只读"语义。查询状态机与 `Tx_Transaction_Busy` 在重构中整体删除后，模块里已经**没有任何临界区**。这也解释了为什么发送侧默认**同一 CAN 上的发送由同一任务串行调度**，这一点在 `crt_decare.h:45-46` 里被写成调用约定。

### 2.4 驱动不再记录控制模式

```text
                    ┌──────────────────────────────────────┐
                    │ 未初始化                             │  CAN_Handler = nullptr
                    │ (构造后默认状态)                     │  Gearbox_Rate = 1.0，CAN_Tx_ID = 0x1001，其余 0
                    └──────────────────┬───────────────────┘
                                       │
          Init_Speed_Mode              │              Init_Absolute_Position_Mode
        ┌──────────────────────────────┴──────────────────────────────┐
        ▼                                                             ▼
┌──────────────────────────┐                             ┌──────────────────────────┐
│ 速度参数就绪             │                             │ 位置参数就绪             │
│ Set_Target_Omega 可用    │                             │ Set_Target_Position 可用 │
│ 查询仍可调用（无模式闸门）│                             │ 查询仍可调用（无模式闸门）│
└──────────────────────────┘                             └──────────────────────────┘
```

与上一版最重要的差别：`Enum_Control_Mode`、`Control_Mode` 成员、两个 `Init_*` 里的模式赋值、以及 `Process_Position_Query` 里的模式判断**全部删除**。类里不再记录"速度模式 / 绝对位置模式"，因此：

- `Init_Absolute_Position_Mode` 与 `Init_Speed_Mode` 仍可在同一对象上先后调用（没有守卫），但不存在"模式被覆盖"这回事，只有字段被部分覆盖；
- `Set_Target_Position` / `Set_Target_Omega` / `Process_Position_Query` 都不检查调用者"应该"在哪种模式下使用；
- 两个 `Init_*` 现在只做两件事：设置本函数相关参数、把 `Position_Reached` 清零。

这是有意的去状态化：模式判断从驱动里拿掉后，驱动的行为只由"本次调用 + 当前字段"决定，少了一个需要同步的隐式状态；代价是**误用不会被驱动发现**（见 9.2）。

### 2.5 查询：无状态发送 + 应用层调度

`Process_Position_Query` 不再是"每次调用推进一步"的状态机，而是一个纯粹的发送函数：

```text
Process_Position_Query()
  ├─ 在栈上组 5 字节：C5 / Slave_Address / 0x30 / SUM / 5C
  ├─ CAN_Transmit_Data(CAN_Handler, CAN_Tx_ID, tx_data, 5)
  └─ (void) 忽略返回值，函数返回
```

它**不保存任何运行状态**：只读取 `CAN_Handler`、`Slave_Address`、`CAN_Tx_ID` 这几个配置，不写任何成员。没有：

- `Query_Tx_Buffer` 在途记录；
- `Query_Tx_Submit_Tick` / `Query_Tx_Finished_Tick` 时间戳；
- `Query_Timer_Initialized` 首次基准；
- 2 ms 节流闸门；
- 10 ms 超时中止；
- PRIMASK 临界区；
- 直接调用裸 `HAL_CAN_AddTxMessage`。

因此"调用一次 = 发一帧"，查询频率、调用时机、以及"是否刚发过运动命令"全部由应用层保证。当前 `ArmTask` 每轮只让一个关节调用一次，这就是当前查询节奏的全部来源（见 2.6、6.3）。

> 历史对比：上一版用 4 个字段实现"提交拍 + 确认拍"的两拍状态机，并在提交段套 PRIMASK。那套实现已随重构删除；相关术语只在 5.8.1、6.3、6.4 的历史对比中出现。

### 2.6 一次控制 + 一次查询的时序（示例）

以机械臂为例（ArmTask 循环，FreeRTOS 节拍 1 kHz）：`osDelay(n)` 的实际延时在 (n−1, n] ms 之间，所以 3 次 `osDelay(3)` 约 6~9 ms，再加 `osDelay(2)` 约 1~2 ms，**一轮约 7~11 ms（典型 9~10 ms）**。每轮调用 3 条位置命令，并且只让一个关节调用一次 `Process_Position_Query`；由于查询现在"一次调用发一帧"，单个关节的到位查询周期就是**3 轮 ≈ 21~33 ms（≈30~48 Hz）**，不再有旧版"两次调用才发一帧"的翻倍。

| 轮次 | 事件 | 关节 1 的查询 | 总线动作 |
| --- | --- | --- | --- |
| 第 1 轮 | 3 条位置命令（约 0/2~3/4~6 ms）→ 查询索引轮到关节 1 | **发 1 帧查询** | 6 帧位置 + 1 帧 `0x30` |
| 第 2 轮 | 查询索引轮到关节 2 | 不查 | 6 帧位置 + 1 帧 `0x30` |
| 第 3 轮 | 查询索引轮到关节 3 | 不查 | 6 帧位置 + 1 帧 `0x30` |
| 第 4 轮（约 21~33 ms 后） | 查询索引再次轮到关节 1 | **再发 1 帧查询** | 6 帧位置 + 1 帧 `0x30` |

驱动器应答通常在查询发出后 1 ms 内到达，并在 RX 中断里更新 `Position_Reached`。但 `Set_Pose` 每轮都会重发 3 条绝对位置命令，每条都会把对应关节的 `Position_Reached` 清 `false`；所以"查询刷新"和"应用层清零"仍在赛跑，标志的可观测窗口依然很短（见 6.5、7.2）。

### 2.7 设计取舍（与旧版驱动的差异）

仓库历史里曾有一版功能完整的 FDCAN 驱动（电流/位置/速度查询、10 字节位置反馈拼接、减速比换算、诊断计数）。当前这版是一次**有意删减**；本次重构又在此基础上删掉了模式记录、查询状态机和发送事务标志：

| 能力 | 旧版 FDCAN 驱动 | 当前版 | 影响 |
| --- | --- | --- | --- |
| 速度模式 | 0xF1 | 0xF1，保留 | — |
| 相对位置 | 0xF3 | 移除 | 上层只能用绝对位置 |
| 绝对位置 | 0xF2（角度制 + 减速比） | 0xF2（编码器计数，无减速比） | 角度换算上移到 `crt_decare.cpp` |
| 电流/位置/速度反馈 | 有 | 移除 | 无法闭环、无法监控 |
| 到位查询 | 有（4 项轮询） | 只保留到位 | 反馈带宽最小化 |
| 控制模式记录 | 有 `Enum_Control_Mode` + `Control_Mode` | 无 | 两套 Init 只填参数；误用无驱动侧检查 |
| 查询节流 | 内部状态机（2 ms / 10 ms） | 无状态，一次调用一帧 | 查询节奏变成应用层职责 |
| 发送事务标志 | 有 `Tx_Transaction_Busy` | 无 | 少一个伪锁；多上下文发送需另做串行化 |
| 反馈分帧缓存 | 8+2 拼接 | 无 | 代码从 400+ 行降到 198 行 |
| 诊断计数/超时计数 | 有 | 移除 | 现场排障只能靠示波器/分析仪 |

这张表很重要：读代码时不要以为"没写就是漏了"，当前版本是显式的功能裁剪。

---

## 3 协议帧格式（代码与手册对照）

> 说明：本章以源码构造顺序为事实来源，并用 PD42S1 用户手册 V1.2 的以下条目交叉核对：§4.3.2（大端序）、§4.3.17（`0x30` 到位查询）、§4.4.2（`0xF1`）、§4.4.3（`0xF2`）、§4.4.11（`0xFA`）、§4.4.12（`0xFB`）、§4.4.13（`0xFC`）。除这些条目外，本文不扩写手册结论。发送 ID `0x1001` 是工程代码约定，不是手册规定。

### 3.1 通用帧结构

| 偏移 | 0 | 1 | 2 | 3 … n-3 | n-2 | n-1 |
| --- | --- | --- | --- | --- | --- | --- |
| 字段 | `0xC5` | 从机地址 | 功能码 | 数据载荷 | `SUM` | `0x5C` |
| 长度 | 1 B | 1 B | 1 B | 0 ~ 8 B | 1 B | 1 B |

- 帧头固定 `0xC5`，帧尾固定 `0x5C`。
- `SUM` = 从 `tx_data[0]` 到 `SUM` 前一字节的 8 位无符号累加（溢出丢弃），由 `Basic_Math_Sum_8` 计算；手册的通用帧结构同样规定 `SUM8` 为前面所有字节的 8 位累加。
- 整个逻辑帧长度 = 数据长度 + 5。
- 多字节字段统一按**大端序**输出；STM32 是小端系统，发送/解析时需要转换（手册 §4.3.2）。本驱动对 float 用 `Basic_Math_Endian_Reverse_32`，对 uint16/uint32 用手工移位。
- CAN 层：29 位扩展帧、数据帧、1 Mbps；发送 ID 固定 `0x1001`（h:56），所有从机共用，设备身份由载荷第 2 字节（从机地址）区分。这是工程约定，手册并未把 `0x1001` 规定为发送 ID。

### 3.2 命令一览

| 功能码 | 语义 | 逻辑长度 | 载荷布局（地址之后） | 分帧 | 代码位置 |
| --- | --- | --- | --- | --- | --- |
| `0xF1` | 速度模式 | 11 B | `dir(1) accel(1) speed_f32_BE(4) SUM 5C` | 8 + 3 | cpp:60-77 |
| `0xF2` | 绝对位置 | 13 B | `dir(1) accel(1) speed_u16_BE(2) pos_u32_BE(4) SUM 5C` | 8 + 5 | cpp:101-120 |
| `0xFA` | 使能/失能 | 6 B | `state(1) SUM 5C`（`0x00` 使能，`0x01` 失能） | 单帧 | cpp:142-150 |
| `0xFB` | 清状态 | 5 B | `SUM 5C` | 单帧 | cpp:152-155 |
| `0xFC` | 刹车 | 5 B | `SUM 5C` | 单帧 | cpp:157-160 |
| `0x30` | 查询到位 | 5 B | `SUM 5C` | 单帧 | cpp:162-173 |

### 3.3 `0xF1` 速度帧逐字节

| 字节 | 内容 | 代码来源 | 说明 |
| --- | --- | --- | --- |
| 0 | `0xC5` | cpp:61 | 帧头 |
| 1 | `Slave_Address` | cpp:62 | 1~255；0 为广播（驱动器不应答，本模块也没利用广播） |
| 2 | `0xF1` | cpp:63 | 速度模式功能码 |
| 3 | 方向 | cpp:64 | `target < 0` 写 1，否则 0；手册 §4.4.2：0 正转 / 1 反转 |
| 4 | 加速度 | cpp:65 | 原样发送配置字节；手册 §4.4.2：0~200，0 表示直接启动 |
| 5..8 | 转速 float32 大端 | cpp:66 | **电机轴** RPM，已按 0.1 RPM 取整；`Basic_Math_Endian_Reverse_32` 完成主机小端→大端（§4.3.2） |
| 9 | `SUM` | cpp:67 | `Basic_Math_Sum_8(tx_data, 9)`，即字节 0..8 |
| 10 | `0x5C` | cpp:68 | 帧尾 |

手册 §4.4.2 给出的速度范围是 **0.1~6000 RPM**，并给出示例：

```text
C5 01 F1 | 00 | 64 | 44 16 00 00 | 75 5C
           │    │    └────┬────┘   └─ SUM + 帧尾
           │    │         └─ 速度 float32 大端：0x44160000 = 600.0f
           │    └─ 加速度 0x64 = 100
           └─ 方向 0 正转
```

代码侧的方向与幅值分离：`tx_data[3]` 只表达符号，`speed_rpm` 取 `fabs` 后写入 5..8，因此不会出现负的 float 字段。`Set_Target_Omega(0)` 会发送速度字段全 0，而 0 不在手册列出的 0.1~6000 RPM 范围内（见 9.7）。

### 3.4 `0xF2` 绝对位置帧逐字节

| 字节 | 内容 | 代码来源 | 说明 |
| --- | --- | --- | --- |
| 0 | `0xC5` | cpp:102 | 帧头 |
| 1 | `Slave_Address` | cpp:103 | 从机地址 |
| 2 | `0xF2` | cpp:104 | 绝对位置功能码 |
| 3 | 方向 | cpp:105 | 目标计数 < 0 写 1；手册 §4.4.3 同样用 Byte1 表达方向 |
| 4 | 加速度 | cpp:106 | 配置字节；手册 §4.4.3 把 Byte2 称为加减速度（未在已核对条目中给出范围） |
| 5..6 | 转速 uint16 大端 | cpp:107-108 | **电机轴** RPM 整数，已限幅到 6000；手册 §4.4.3：0~6000 RPM |
| 7..10 | 位置 uint32 大端 | cpp:109-112 | 目标计数**绝对值**；符号在字节 3；手册 §4.4.3：51200 计数/圈 |
| 11 | `SUM` | cpp:113 | 字节 0..10 的 8 位和 |
| 12 | `0x5C` | cpp:114 | 帧尾 |

手册 §4.4.3 的示例如下：

```text
C5 01 F2 | 00 | 64 | 07 D0 | 00 07 D0 00 | CA 5C
           │    │    └─┬─┘   └─────┬────┘   └─ SUM + 帧尾
           │    │      │           └─ 绝对位置 0x0007D000 = 512000
           │    │      └─ 速度 0x07D0 = 2000 RPM
           │    └─ 加速度 0x64 = 100
           └─ 方向 0 正转
```

手册同时说明：到达目标后重复发送同值不会继续运动。代码的 `Set_Target_Position` 会在发送前把 `Position_Reached` 清 `false`（cpp:117），但不会因为"目标未变化"而跳过发送。

### 3.5 状态命令与查询帧

`Send_Simple_Command(command, has_state, state)` 用一个函数覆盖 `0xFA` / `0xFB` / `0xFC` 三种短命令、5/6 B 两种长度：

| 命令 | `has_state` | 载荷 | 总长 | 校验字节位置 |
| --- | --- | --- | --- | --- |
| `0xFA` 使能 | true，state=`0x00` | `00` | 6 B | 下标 4 |
| `0xFA` 失能 | true，state=`0x01` | `01` | 6 B | 下标 4 |
| `0xFB` 清状态 | false | 无 | 5 B | 下标 3 |
| `0xFC` 刹车 | false | 无 | 5 B | 下标 3 |
| `0x30` 查询 | 单独实现（cpp:162-173） | 无 | 5 B | 下标 3 |

手册语义（已逐字核对）：

- §4.4.11 `0xFA`：Byte1 为 0 使能 / 1 失能；上行 Byte1 为操作结果、Byte2 为状态。
- §4.4.12 `0xFB`：清除状态（堵转/刹车/失能），下行无数据。
- §4.4.13 `0xFC`：立即停止（刹车），刹停后应清状态，下行无数据。
- §4.3.17 `0x30`：下行 `C5 01 30 F6 5C`；上行 `C5 01 30 Byte1 Byte2 SUM 5C`，Byte1 为操作结果、Byte2 为 0 未到位 / 1 到位。

因此 `Set_Status_ENABLE` 发 `0x00`、`Set_Status_DISABLE` 发 `0x01` 不是"反直觉"，而是手册规定；`Clear_State` / `Brake` 都没有数据字节，驱动的 `Send_Simple_Command(..., false, 0U)` 第三个实参只是占位。

### 3.6 `0x30` 应答帧（7 字节）

代码接受的唯一一种反馈：

```text
字节:   0     1        2        3        4        5      6
      C5   Slave  0x30    Byte1    Byte2    SUM    5C
                             │        └─ 0 = 未到位, 1 = 到位
                             └─ 操作结果，代码要求 0x01
SUM = (C5 + Slave + 0x30 + Byte1 + Byte2) & 0xFF
```

`CAN_RxCpltCallback` 的接受条件是（cpp:178-194）：

1. `IDE == CAN_ID_EXT`、`RTR == CAN_RTR_DATA`、`DLC == 7`；
2. `rx[0]==0xC5`、`rx[1]==Slave_Address`、`rx[2]==0x30`、`rx[3]==0x01`、`rx[6]==0x5C`；
3. `Basic_Math_Sum_8(rx, 5) == rx[5]`；
4. 全部通过后 `Position_Reached = (rx[4] == 0x01)`。

手册 §4.3.17 的示例是 `C5 01 30 01 01 F8 5C`：Byte1=`0x01`（操作成功/结果），Byte2=`0x01`（到位）。代码把 `rx[3]` 硬编码要求为 `0x01`，把 `rx[4]` 作为到位标志，与手册字段含义一致；上一版文档里"第 3 字节含义未知、只能记为代码要求恒为 0x01"的说法已不再成立。

### 3.7 示例帧（脚本生成，已交叉复核）

以下均由独立 Python 脚本按 cpp 的构造逻辑重现，并与手算校验和一致。设从机地址 `0x05`；两条 `0xF2` 位置帧按机械臂配置（加速度 25、速度 300 RPM）计算。

| 场景 | 完整逻辑帧（十六进制） | 分帧 |
| --- | --- | --- |
| `Set_Target_Omega(2π rad/s)`（即 60 RPM），减速比 1，加速度 0 | `C5 05 F1 00 00 42 70 00 00 6D 5C` | `8B: C5 05 F1 00 00 42 70 00` + `3B: 00 6D 5C` |
| `Set_Target_Omega(-2π rad/s)`（即反向 60 RPM） | `C5 05 F1 01 00 42 70 00 00 6E 5C` | 同上，方向字节 01，SUM+1 |
| `Set_Target_Omega(0)` | `C5 05 F1 00 00 00 00 00 00 BB 5C` | 速度字段全 0 |
| `Set_Target_Position(12800)`（=90°） | `C5 05 F2 00 19 01 2C 00 00 32 00 34 5C` | `8B: C5 05 F2 00 19 01 2C 00` + `5B: 00 32 00 34 5C` |
| `Set_Target_Position(-12800)` | `C5 05 F2 01 19 01 2C 00 00 32 00 35 5C` | 方向字节 01 |
| `Set_Status_ENABLE()` | `C5 05 FA 00 C4 5C` | 单帧 6 B |
| `Set_Status_DISABLE()` | `C5 05 FA 01 C5 5C` | 单帧 6 B |
| `Clear_State()` | `C5 05 FB C5 5C` | 单帧 5 B |
| `Brake()` | `C5 05 FC C6 5C` | 单帧 5 B |
| `Process_Position_Query()` | `C5 05 30 FA 5C` | 单帧 5 B |
| 应答：到位 | `C5 05 30 01 01 FC 5C` | 接收 7 B |
| 应答：未到位 | `C5 05 30 01 00 FB 5C` | 接收 7 B |

手册示例（已逐字核对，可与上表互证）：

| 手册条目 | 示例帧 | 含义 |
| --- | --- | --- |
| §4.4.2 `0xF1` | `C5 01 F1 00 64 44 16 00 00 75 5C` | 600 RPM |
| §4.4.3 `0xF2` | `C5 01 F2 00 64 07 D0 00 07 D0 00 CA 5C` | 2000 RPM / 位置 512000 |
| §4.3.17 `0x30` | `C5 01 30 01 01 F8 5C` | 操作结果 1、到位 1 |

关键观察：

- 所有多字节字段都是大端；`0xF1` 的 float 字段**跨越了分帧边界**（字节 5、6、7 在第一帧，字节 8 在第二帧），驱动器必须按序拼接。因此"两帧之间不能被别的报文插入"是硬约束。
- `0xF2` 的 13 字节同样在位置字节中间切分（第一帧结尾是位置最高字节 `00`）。
- 校验和看起来会等于某个数据字节（例如 `0xFB` 帧的 SUM 恰好是 `0xC5`），这是正常现象，不是笔误。

---

## 4 dvc_motor_pd42s1.h 逐行讲解

> 行号与文件一致（共 74 行）。为便于阅读，连续的 `}`、空行等不单独成行讲解，但都在表内覆盖。

### 4.1 文件头与包含保护（1-9 行）

| 行 | 代码 | 说明 |
| --- | --- | --- |
| 1-4 | `/** @file … @brief PD42S1 闭环步进电机驱动声明。 */` | Doxygen 文件块，注释为中文，只保留文件用途，不重复协议细节。 |
| 6 | `#ifndef DVC_MOTOR_PD42S1_H` | 头文件保护宏，命名与文件名一致。 |
| 7 | `#define DVC_MOTOR_PD42S1_H` | 定义保护宏。 |
| 9 | `#include "drv_can.h"` | 唯一的外部依赖。它间接提供 `CAN_HandleTypeDef`、`CAN_RxHeaderTypeDef`、`CAN_Transmit_Data`、`uint8_t` 等；也间接引入 `can.h` 里的 `hcan1/hcan2` 外部声明。 |

### 4.2 类声明与公有接口（11-47 行）

| 行 | 代码 | 说明 |
| --- | --- | --- |
| 11 | `class Class_Motor_PD42S1` | 类名遵循工程约定 `Class_<设备>_<型号>`；没有基类、没有虚函数，编译器可完全内联。 |
| 12 | `{` | 类体开始。 |
| 13 | `public:` | 以下为上层可见接口。 |
| 14 | `// 速度模式初始化；加速度为协议中的整数 RPM/s 档位（0～200）。` | 说明加速度参数的口径。手册 §4.4.2 只写"加减速度 0~200（0=直接启动）"，单位口径见 9.6。 |
| 15-17 | `void Init_Speed_Mode(CAN_HandleTypeDef *hcan, uint8_t slave_address, float gearbox_rate, uint8_t acceleration_rpm_per_second = 0U);` | 速度初始化：绑定 CAN 句柄、从机地址、减速比，加速度默认 0（手册语义：0 表示直接启动）。**不发送任何命令，不配置 CAN 外设，也不记录"速度模式"这个状态。** |
| 19 | `// 绝对位置模式初始化；速度单位为电机 RPM，位置限制和目标为有符号编码器计数。` | 明确位置模式的三个单位：速度是**电机轴** RPM，限位和目标都是**有符号编码器计数**。 |
| 20-23 | `void Init_Absolute_Position_Mode(CAN_HandleTypeDef *hcan, uint8_t slave_address, uint8_t acceleration_rpm_per_second, uint16_t speed_rpm, int max_encoder, int min_encoder);` | 绝对位置初始化。**没有减速比参数**——位置量直接以电机轴计数表达，换算责任交给调用方。同样不记录"位置模式"状态。 |
| 25-26 | `// 设置输出轴目标角速度…发送为尽力而为：邮箱不足或发送失败时丢弃本帧，下一次调用会下发新值。` | 对外单位是**输出轴** rad/s；同时写明发送语义：**best effort**，失败不回报。 |
| 27 | `void Set_Target_Omega(float target_omega_rad_s);` | 速度指令，返回 `void`。不再返回 `HAL_StatusTypeDef`，不再用状态串联两帧，也不再保存目标速度成员。 |
| 29 | `// 设置绝对位置目标；电机每转为 51200 个编码器计数，超出配置范围时会被截断。` | 位置指令的两个约定：51200 计数/圈；越界值被**裁剪**而不是报错。 |
| 30 | `void Set_Target_Position(int target_encoder);` | 绝对位置指令，返回 `void`——发送失败无法被上层感知（设计取舍，见 9.1）。 |
| 32 | `void Set_Status_ENABLE();` | 使能驱动器（`0xFA` + `0x00`）。 |
| 34 | `void Set_Status_DISABLE();` | 失能驱动器（`0xFA` + `0x01`）。 |
| 36 | `void Clear_State();` | 清状态（`0xFB`）：手册语义为清堵转/刹车/失能状态，**不是位置清零**。 |
| 38 | `void Brake();` | 刹车（`0xFC`）：立即停止。手册 §4.4.13 说明刹停后应清状态。 |
| 40 | `// 发送一次到位状态查询帧；调用时机与频率由应用层保证。` | 明确定位：这是"发一帧"的函数，不是节流器；驱动内部不再维护查询状态。 |
| 41 | `void Process_Position_Query();` | 查询入口。每次调用组 5 字节帧并发送，无模式判断、无在途记录、无超时。 |
| 43-44 | `void CAN_RxCpltCallback(const CAN_RxHeaderTypeDef &rx_header, const uint8_t *rx_data);` | 接收回调：由上层把 CAN 外设的整帧转交给每个电机对象，对象内部按从机地址过滤。参数是 `const &` / `const *`，表明本函数不修改帧。 |
| 46 | `// 获取最近一次查询得到的到位状态。` | 明示这是唯一反馈量——读代码时不必再找其它 getter。 |
| 47 | `inline bool Get_Position_Reached() const;` | 到位标志 getter，声明为 `inline` 并在 69-72 行给出定义；`const` 表示不修改对象。 |

### 4.3 保护接口（49-51 行）

| 行 | 代码 | 说明 |
| --- | --- | --- |
| 49 | `protected:` | 以下仅子类/自身可见。当前没有派生类，等价于"私有但可测"。 |
| 50-51 | `// 发送不含数据或仅含一个状态字节的通用控制命令。` + `void Send_Simple_Command(uint8_t command, bool has_state, uint8_t state);` | 三种短命令的统一组帧器：`has_state` 决定是否有参数字节，进而决定长度和校验字节下标。 |

上一版 4.3 里还有一个 `Enum_Control_Mode : uint8_t` 模式枚举；本次重构已把它连同 `Control_Mode` 成员、两个 Init 里的赋值、`Process_Position_Query` 里的模式判断一起删除。现在头文件中**不存在任何模式枚举或模式字段**，这也是本章从"保护接口与模式枚举"改名为"保护接口"的原因。

### 4.4 配置与运行状态字段（53-67 行，共 9 个字段）

| 行 | 代码 | 偏移（Cortex-M4） | 说明 |
| --- | --- | --- | --- |
| 54 | `CAN_HandleTypeDef *CAN_Handler = nullptr;` | 0 | 绑定的 HAL CAN 句柄；默认空指针。所有发送路径都会解引用，未 Init 就调用会 HardFault。 |
| 55 | `uint8_t Slave_Address = 0U;` | 4 | 协议从机地址，同时用于发送帧的地址字节和接收过滤。默认 0（广播地址），实际使用必须由 Init 赋值。 |
| 56 | `uint32_t CAN_Tx_ID = 0x1001U;` | 8 | 发送用的 29 位扩展 ID。**硬编码、无接口可改**；同一总线上所有电机实例共用同一个 ID（本工程当前 3 个）。 |
| 59 | `float Gearbox_Rate = 1.0f;` | 12 | 电机轴转速 / 输出轴转速。**只有速度初始化会赋值**；位置初始化不碰它（见 9.2）。 |
| 60 | `uint8_t Acceleration_RPM_Per_Second = 0U;` | 16 | 加减速字段，两种运动命令共用同一个字节。 |
| 61 | `uint16_t Absolute_Position_Speed_RPM = 0U;` | 18 | 绝对位置模式的**电机轴**目标转速，单位 RPM。偏移 18 之前有 1 字节填充。 |
| 62 | `int Max_Encoder = 0;` | 20 | 位置上限（编码器计数），默认 0。 |
| 63 | `int Min_Encoder = 0;` | 24 | 位置下限，默认 0。**默认值意味着"未初始化时只能发 0"**——`Set_Target_Position` 会把任何非零目标裁到 0。 |
| 66 | `volatile bool Position_Reached = false;` | 28 | 唯一跨上下文反馈量。`volatile` 阻止编译器把它缓存到寄存器。 |

字段总数：`CAN_Handler`、`Slave_Address`、`CAN_Tx_ID`、`Gearbox_Rate`、`Acceleration_RPM_Per_Second`、`Absolute_Position_Speed_RPM`、`Max_Encoder`、`Min_Encoder`、`Position_Reached`，共 **9 个**。上一版的 `Query_Tx_Buffer`、`Query_Tx_Finished_Tick`、`Query_Tx_Submit_Tick`、`Query_Timer_Initialized`、`Tx_Transaction_Busy` 已全部删除，因此这里没有查询/事务相关字段。

### 4.5 inline getter 与收尾（69-74 行）

| 行 | 代码 | 说明 |
| --- | --- | --- |
| 69-72 | `inline bool Class_Motor_PD42S1::Get_Position_Reached() const { return Position_Reached; }` | 类外定义，`inline` 保证多编译单元不重复定义。读的是 `volatile bool`，返回副本。 |
| 74 | `#endif` | 结束头文件保护。 |

### 4.6 字段生命周期与内存布局

| 字段 | 构造默认 | `Init_Speed_Mode` | `Init_Absolute_Position_Mode` |
| --- | --- | --- | --- |
| `CAN_Handler` | nullptr | 赋值 | 赋值 |
| `Slave_Address` | 0 | 赋值 | 赋值 |
| `CAN_Tx_ID` | 0x1001 | **不赋值** | **不赋值** |
| `Gearbox_Rate` | 1.0 | 赋值 | **不赋值** |
| `Acceleration_RPM_Per_Second` | 0 | 赋值（可默认） | 赋值 |
| `Absolute_Position_Speed_RPM` | 0 | **不赋值** | 赋值 |
| `Max_Encoder` / `Min_Encoder` | 0 / 0 | **不赋值** | 赋值 |
| `Position_Reached` | false | 清 false | 清 false |

这张表就是 9.2 节"残留配置"风险的直接证据：两个 Init 的字段集合不是同一个超集。注意两个 Init 都**不再**清零查询/事务字段（这些字段已经不存在），也都**不设置模式**。

内存布局（Cortex-M4，Clang record layout 实测）：

| 偏移 | 大小 | 字段 |
| --- | --- | --- |
| 0 | 4 | `CAN_Handler` |
| 4 | 1 | `Slave_Address` |
| 5~7 | 3 | 填充 |
| 8 | 4 | `CAN_Tx_ID` |
| 12 | 4 | `Gearbox_Rate` |
| 16 | 1 | `Acceleration_RPM_Per_Second` |
| 17 | 1 | 填充 |
| 18 | 2 | `Absolute_Position_Speed_RPM` |
| 20 | 4 | `Max_Encoder` |
| 24 | 4 | `Min_Encoder` |
| 28 | 1 | `Position_Reached` |
| 29~31 | 3 | 尾部填充 |
| **合计** | **32 B** | `sizeof(Class_Motor_PD42S1) == 32` |

没有虚表指针、没有基类子对象，字段顺序与声明顺序一致；偏移 5~7 的 3 字节、17 的 1 字节和 29~31 的 3 字节填充都只是为了满足 4 字节对齐。这个大小对"每个关节一个对象"的静态分配可忽略。

---

## 5 dvc_motor_pd42s1.cpp 逐行讲解

> 行号与文件一致（共 198 行）。

### 5.1 包含与匿名命名空间（1-18 行）

| 行 | 代码 | 说明 |
| --- | --- | --- |
| 1-4 | `/** @file … @brief PD42S1 闭环步进电机驱动实现。 */` | 文件注释。 |
| 6 | `#include "dvc_motor_pd42s1.h"` | 自身头文件，保证声明与定义一致。 |
| 8 | `#include "alg_basic.h"` | 提供 `BASIC_MATH_RPM_TO_RADPS`、`Basic_Math_Endian_Reverse_32`、`Basic_Math_Sum_8`。 |
| 10 | `#include <cmath>` | `std::fabs`、`std::round`。 |
| 11 | `#include <cstdint>` | `int64_t`、`uint32_t` 等定长类型（HAL 已间接引入，这里显式声明依赖）。 |
| 13-14 | `namespace {` | 匿名命名空间，内部链接，避免符号外泄。 |
| 15 | `// 驱动器支持的最高转速，以及位置到位状态查询命令码。` | 两个常量的用途注释。 |
| 16 | `constexpr float MOTOR_MAX_SPEED_RPM = 6000.0f;` | 协议速度上限。位置模式用它限幅 uint16 速度字段；速度模式用它限制换算结果。 |
| 17 | `constexpr uint8_t QUERY_POSITION_REACHED = 0x30U;` | 到位查询功能码，发送与接收共用同一个常量。 |
| 18 | `} // namespace` | 匿名命名空间结束。 |

### 5.2 `Init_Speed_Mode`（20-29 行）

| 行 | 代码 | 说明 |
| --- | --- | --- |
| 20-22 | 函数签名 | 对应 h:15-17。带默认参数的定义处**不重复**写默认值（C++ 规定默认实参只能出现一次）。 |
| 24 | `CAN_Handler = hcan;` | 绑定句柄。只保存指针，不调用 `HAL_CAN_Init/Start`。 |
| 25 | `Slave_Address = slave_address;` | 保存从机地址。未做 1~255 合法性校验。 |
| 26 | `Gearbox_Rate = gearbox_rate;` | 保存减速比。速度换算是 `omega × gear / (2π/60)`，即先折算到电机轴。 |
| 27 | `Acceleration_RPM_Per_Second = acceleration_rpm_per_second;` | 保存加速度字节。 |
| 28 | `Position_Reached = false;` | 清到位标志。 |
| 29 | `}` | 结束。**没有模式赋值，也没有查询/事务字段清零**。 |

### 5.3 `Init_Absolute_Position_Mode`（31-43 行）

| 行 | 代码 | 说明 |
| --- | --- | --- |
| 31-34 | 函数签名 | 对应 h:20-23。注意参数顺序：加速度在速度之前，且 **没有 gearbox_rate**。 |
| 36 | `CAN_Handler = hcan;` | 同上。 |
| 37 | `Slave_Address = slave_address;` | 同上。 |
| 38 | `Acceleration_RPM_Per_Second = acceleration_rpm_per_second;` | 位置模式复用同一个加速度字段。 |
| 39 | `Absolute_Position_Speed_RPM = speed_rpm;` | 位置模式专属的最大速度。 |
| 40 | `Max_Encoder = max_encoder;` | 上限。机械臂传入 `INT_MAX`（crt_decare.cpp:19）。 |
| 41 | `Min_Encoder = min_encoder;` | 下限。机械臂传入 `INT_MIN`（crt_decare.cpp:20）。 |
| 42 | `Position_Reached = false;` | 清到位标志。 |
| 43 | `}` | **没有给 `Gearbox_Rate` 赋值**，也没有设置模式——这是残留风险的来源，但不再是"模式覆盖"问题。 |

### 5.4 `Set_Target_Omega`（45-78 行）

这是速度路径的完整实现：**返回 `void`，best effort，不再有 CAN 状态检查、不再有返回值串联、不再保存目标速度成员**。它仍然保留 rad/s→RPM 换算、0.1 RPM 量化、6000 RPM 上限、非零目标最小 0.1 RPM、11 字节帧、8+3 分帧和两次 `CAN_Transmit_Data`。

| 行 | 代码 | 说明 |
| --- | --- | --- |
| 45 | 函数签名 | `void Set_Target_Omega(float target_omega_rad_s)`，参数是输出轴角速度，单位 rad/s。 |
| 47-48 | `float speed_rpm = std::fabs(target_omega_rad_s) * Gearbox_Rate / BASIC_MATH_RPM_TO_RADPS;` | 单位链：`rad/s × (电机/输出) ÷ (rad/s per RPM) = 电机轴 RPM`。`fabs` 取幅值，方向单独用字节表达。 |
| 50 | `speed_rpm = std::round(speed_rpm * 10.0f) / 10.0f;` | 量化到 0.1 RPM。协议本身是 float32，这一步是**主动降低分辨率**，让下发的数更像"整 0.1"。 |
| 51-54 | `if (speed_rpm > MOTOR_MAX_SPEED_RPM) speed_rpm = MOTOR_MAX_SPEED_RPM;` | 上限 6000 RPM。 |
| 55-58 | `if (target_omega_rad_s != 0.0f && speed_rpm < 0.1f) speed_rpm = 0.1f;` | 非零目标经量化后若为 0，抬到 0.1 RPM（手册 §4.4.2 的速度下限）。**零目标不抬**，因此会真的发 0 速度。 |
| 60 | `uint8_t tx_data[11] = {0};` | 11 字节栈缓冲，零初始化保证未写字段为 0。 |
| 61 | `tx_data[0] = 0xC5U;` | 帧头。 |
| 62 | `tx_data[1] = Slave_Address;` | 从机地址。 |
| 63 | `tx_data[2] = 0xF1U;` | 速度功能码。 |
| 64 | `tx_data[3] = (target_omega_rad_s < 0.0f) ? 1U : 0U;` | 方向：负目标写 1，否则 0。 |
| 65 | `tx_data[4] = Acceleration_RPM_Per_Second;` | 加速度字节原样下发。 |
| 66 | `Basic_Math_Endian_Reverse_32(&speed_rpm, &tx_data[5]);` | 把 float32 从 ARM 小端写成大端，落在字节 5..8（手册 §4.3.2）。这是协议里唯一使用 4 字节浮点的字段。 |
| 67 | `tx_data[9] = Basic_Math_Sum_8(tx_data, 9U);` | 对前 9 字节求和。 |
| 68 | `tx_data[10] = 0x5CU;` | 帧尾。 |
| 72-75 | `if (HAL_CAN_GetTxMailboxesFreeLevel(CAN_Handler) < 2U) { return; }` | 两条 CAN 帧需要两个空邮箱；不足则**整条命令都不发**，直接静默返回，避免发出半帧。 |
| 76 | `(void)CAN_Transmit_Data(CAN_Handler, CAN_Tx_ID, tx_data, 8U);` | 第一帧 8 字节。返回值显式丢弃。 |
| 77 | `(void)CAN_Transmit_Data(CAN_Handler, CAN_Tx_ID, &tx_data[8], 3U);` | 第二帧 3 字节（`SUM 5C`）。返回值同样丢弃；不再用第一帧的 status 决定是否发第二帧。 |
| 78 | `}` | 结束。没有任何返回值。 |

补充说明：

- 旧版这里先 `HAL_CAN_GetState` 检查 `HAL_CAN_STATE_LISTENING`，再返回 `HAL_ERROR/HAL_BUSY`，并用 `status` 串联两帧；这些都已删除。现在即使 CAN 未启动，函数也只是尝试发送并丢弃结果。
- 预检与真正发送之间没有加锁。若同一 CAN 上有别的任务/中断也发帧，预检结论可能失效；当前工程中机械臂 3 个电机在同一任务（ArmTask）里串行调用，底盘速度模式代码未实例化，所以成立（见 `crt_decare.h:45-46` 的调用约定）。
- 两次 `CAN_Transmit_Data` 是背靠背调用；如果预检通过后邮箱被别的上下文抢走，第二帧仍可能失败，第一帧则已经排队——这是 best effort 语义下的残余半帧窗口。

### 5.5 `Set_Target_Position`（80-121 行）

| 行 | 代码 | 说明 |
| --- | --- | --- |
| 80 | 函数签名 | 目标为有符号编码器计数，返回 `void`。 |
| 82-89 | `if (target < Min) target = Min; else if (target > Max) target = Max;` | 双端裁剪。机械臂传 `INT_MIN/INT_MAX` 时等价于不限幅。 |
| 92 | `const int64_t signed_position = static_cast<int64_t>(target_encoder);` | 先提升到 64 位，避免后面取绝对值时 `INT_MIN` 溢出。 |
| 93-94 | `const uint32_t position = static_cast<uint32_t>((signed_position < 0) ? -signed_position : signed_position);` | 取幅值转无符号。在 `int64` 上取负再截断到 32 位：`INT_MIN` 的幅值 `2147483648` 正好落在 uint32 范围内。 |
| 95 | `uint16_t speed_rpm = Absolute_Position_Speed_RPM;` | 取配置速度。 |
| 96-99 | `if (speed_rpm > (uint16_t)MOTOR_MAX_SPEED_RPM) speed_rpm = 6000;` | 限幅。`6000` 在 uint16 范围内。配置为 0 时保持 0——手册 §4.4.3 的字段范围是 0~6000，数值在范围内，但"0 速度时电机如何动作"手册未在已核对条目中说明（见 9.7）。 |
| 101 | `uint8_t tx_data[13] = {0};` | 13 字节缓冲。 |
| 102-104 | `tx_data[0]=0xC5; [1]=Slave_Address; [2]=0xF2;` | 帧头、地址、绝对位置功能码。 |
| 105 | `tx_data[3] = (signed_position < 0) ? 1U : 0U;` | 方向取 64 位符号，负数为 1。 |
| 106 | `tx_data[4] = Acceleration_RPM_Per_Second;` | 加速度。 |
| 107-108 | `tx_data[5] = speed >> 8; tx_data[6] = speed;` | uint16 大端。 |
| 109-112 | `tx_data[7..10] = position >> 24/16/8/0;` | uint32 大端。 |
| 113 | `tx_data[11] = Basic_Math_Sum_8(tx_data, 11U);` | 前 11 字节求和。 |
| 114 | `tx_data[12] = 0x5CU;` | 帧尾。 |
| 117 | `Position_Reached = false;` | **发令前**清到位标志，避免把上一段运动的"到位"当成这次的结果。 |
| 119 | `(void)CAN_Transmit_Data(CAN_Handler, CAN_Tx_ID, tx_data, 8U);` | 第一帧，返回值丢弃。 |
| 120 | `(void)CAN_Transmit_Data(CAN_Handler, CAN_Tx_ID, &tx_data[8], 5U);` | 第二帧，返回值丢弃。**没有邮箱预检**：若只剩 1 个邮箱，第一帧进、第二帧失败，驱动器收到半条命令。 |
| 121 | `}` | 无返回值，失败不可见。 |

上一版这里还有 `Tx_Transaction_Busy = true/false`；本次重构已把该成员整体删除，`Set_Target_Position` 只保留"清到位标志 + 两次发送"。

### 5.6 `Send_Simple_Command`（123-140 行）

| 行 | 代码 | 说明 |
| --- | --- | --- |
| 123-124 | 函数签名 | `command` 功能码，`has_state` 是否带参数字节，`state` 参数值。 |
| 126 | `uint8_t tx_data[6] = {0};` | 最长 6 字节（带参数时）。 |
| 127 | `const uint8_t checksum_index = has_state ? 4U : 3U;` | 校验字节的下标随载荷变化。 |
| 128-130 | `tx_data[0]=0xC5; [1]=Slave_Address; [2]=command;` | 固定三字节头。 |
| 131-134 | `if (has_state) tx_data[3] = state;` | 可选参数字节。 |
| 135 | `tx_data[checksum_index] = Basic_Math_Sum_8(tx_data, checksum_index);` | 对校验字节之前的全部字节求和；`0` 初始化的缓冲保证没有脏数据参与。 |
| 136 | `tx_data[checksum_index + 1U] = 0x5CU;` | 帧尾紧跟校验字节。 |
| 138-139 | `(void)CAN_Transmit_Data(..., tx_data, checksum_index + 2U);` | 单帧发送，长度 5 或 6。返回值丢弃，**无邮箱预检**，也没有事务标志。 |
| 140 | `}` | 结束。 |

这个函数是"一个函数三种短命令、两种长度"的紧凑写法：`has_state` 同时决定数据字节、校验下标和总长度，三者由同一个布尔量推导，因此不可能出现"长度和校验位置不一致"的错误。本次重构只删掉了 `Tx_Transaction_Busy` 的置位/清零，组帧逻辑未变。

### 5.7 四个状态命令（142-160 行）

| 行 | 代码 | 说明 |
| --- | --- | --- |
| 142-145 | `Set_Status_ENABLE() { Send_Simple_Command(0xFAU, true, 0x00U); }` | 使能：`0xFA` + 参数 `0x00`（手册 §4.4.11）。 |
| 147-150 | `Set_Status_DISABLE() { Send_Simple_Command(0xFAU, true, 0x01U); }` | 失能：同一功能码，参数 `0x01`（手册 §4.4.11）。 |
| 152-155 | `Clear_State() { Send_Simple_Command(0xFBU, false, 0U); }` | 清状态：无参数；第三个实参被忽略（手册 §4.4.12）。 |
| 157-160 | `Brake() { Send_Simple_Command(0xFCU, false, 0U); }` | 刹车：无参数（手册 §4.4.13）。 |

四个函数的函数体都只有一条语句，是纯粹的语义包装。好处是上层不用记功能码；代价是**无法知道是否发送成功**，也没有"刹车后自动清状态"的联动（手册建议刹停后清状态，但应由业务层安排）。

### 5.8 `Process_Position_Query`（162-173 行）

这是重构后最短的"大函数"：没有模式判断、没有在途记录、没有超时、没有临界区，只剩组帧和一次发送。

| 行 | 代码 | 说明 |
| --- | --- | --- |
| 162 | 函数签名 | 无参数、无返回值；**调用一次发一帧**，节奏由调用方保证。 |
| 164 | `uint8_t tx_data[5] = {0};` | 5 字节单帧缓冲。 |
| 165 | `tx_data[0] = 0xC5U;` | 帧头。 |
| 166 | `tx_data[1] = Slave_Address;` | 从机地址。 |
| 167 | `tx_data[2] = QUERY_POSITION_REACHED;` | 功能码 `0x30`。 |
| 168 | `tx_data[3] = Basic_Math_Sum_8(tx_data, 3U);` | 对前 3 字节求和。 |
| 169 | `tx_data[4] = 0x5CU;` | 帧尾。 |
| 172 | `(void)CAN_Transmit_Data(CAN_Handler, CAN_Tx_ID, tx_data, 5U);` | 走 BSP 封装，DLC=5，单帧；返回值丢弃。 |
| 173 | `}` | 结束。不保存任何"已发送/在途"状态。 |

#### 5.8.1 与旧版查询实现的差异（历史对比）

| 项 | 旧版（已删除） | 当前版 |
| --- | --- | --- |
| 模式判断 | `Control_Mode` 不是绝对位置模式就直接返回 | 无判断，速度/位置对象都可调用 |
| 在途记录 | `Query_Tx_Buffer` 保存邮箱位掩码 | 无 |
| 时间戳 | `Query_Tx_Submit_Tick` / `Query_Tx_Finished_Tick` | 无 |
| 首次基准 | `Query_Timer_Initialized` | 无 |
| 节流 | 2 ms 闸门 | 无，应用层决定 |
| 超时 | 10 ms 后 `HAL_CAN_AbortTxRequest` | 无 |
| 提交方式 | 裸 `HAL_CAN_AddTxMessage` + PRIMASK | `CAN_Transmit_Data`，无临界区 |
| 节奏 | 两拍：提交拍 + 确认拍 | 一拍：每次调用一帧 |

这张表里的旧字段名只用于说明"它们曾经存在"，当前源码中已全部删除。

#### 5.8.2 调用契约

`Process_Position_Query` 把"什么时候发、发多快"完全交给应用层。当前唯一调用者 `Class_Arm_Decare::Process_Position_Query`（crt_decare.cpp:75-79）在 3 个关节之间轮转，每轮只让一个关节发一帧；`StartARMTASK` 每轮调用一次（robot.cpp:120-130）。因此：

- 每次调用都会尝试发一帧 `0x30`；发送失败不回报，`CAN_Handler` 为空时会 HardFault；
- 驱动不保证最小间隔，也不保证"刚发完运动命令后不插查询"；
- 若应用层在一个循环里连续调用多次，就会连续发多帧，总线占用和驱动器处理压力都由应用层承担。

### 5.9 `CAN_RxCpltCallback`（175-198 行）

| 行 | 代码 | 说明 |
| --- | --- | --- |
| 175-176 | 函数签名 | 接收 `CAN_RxHeaderTypeDef` 和 8 字节数据指针。 |
| 178-182 | `if (IDE != EXT \|\| RTR != DATA \|\| DLC != 7) return;` | 三层帧级过滤。`drv_can` 已按配置的帧类型过滤过一次，这里再查 IDE/RTR 是防御性重复；`DLC != 7` 是"只认到位应答"的强约束。 |
| 184-189 | `if (rx[0]!=0xC5 \|\| rx[1]!=Slave_Address \|\| rx[2]!=0x30 \|\| rx[3]!=0x01 \|\| rx[6]!=0x5C) return;` | 字节模板校验。**地址比对是过滤"同一总线多台电机"的关键**：3 个关节共用 CAN2 和回调，每个对象只认自己的地址。 |
| 191-194 | `if (Basic_Math_Sum_8(rx_data, 5U) != rx_data[5]) return;` | 和校验。覆盖字节 0..4（含到位标志本身）。 |
| 197 | `Position_Reached = (rx_data[4] == 0x01U);` | 置位/清零到位标志。直接赋值（而不是只在到位时置位）保证"未到位"也能刷新状态。 |
| 198 | `}` | 结束。 |

特点与代价：

- 解析是**无状态**的：没有分帧缓存、没有序号、没有超时。任何不匹配的帧被静默丢弃，不会破坏后续解析。
- 由于只认 `DLC==7`，位置/速度/电流等反馈即使驱动器发了也会被丢弃——这是"只保留到位"设计的直接结果。
- 回调在中断上下文执行，只做几次比较和一次赋值，执行时间可忽略。
- 函数没有检查 CAN ID：所有扩展 ID 的 7 字节 `0x30` 应答都会被处理，最终靠地址字节区分。如果总线上有第三方设备伪造同地址同格式帧，会被采信（见 9.8）。
- 与上一版相比逻辑未变；只是 `rx[3]` 的含义现在有手册依据（操作结果，见 3.6）。

### 5.10 逐行讲解的行号索引

| 函数 | .h 声明 | .cpp 定义 | 代码行数 |
| --- | --- | --- | --- |
| `Init_Speed_Mode` | 15-17 | 20-29 | 10 |
| `Init_Absolute_Position_Mode` | 20-23 | 31-43 | 13 |
| `Set_Target_Omega` | 27 | 45-78 | 34 |
| `Set_Target_Position` | 30 | 80-121 | 42 |
| `Send_Simple_Command` | 51 | 123-140 | 18 |
| `Set_Status_ENABLE` | 32 | 142-145 | 4 |
| `Set_Status_DISABLE` | 34 | 147-150 | 4 |
| `Clear_State` | 36 | 152-155 | 4 |
| `Brake` | 38 | 157-160 | 4 |
| `Process_Position_Query` | 41 | 162-173 | 12 |
| `CAN_RxCpltCallback` | 43-44 | 175-198 | 24 |
| `Get_Position_Reached` | 47 | h:69-72 | 4 |

> 行数按闭区间计（含函数结尾的 `}` 与空行），与源文件总行数 198 相互独立。

---

## 6 关键机制专讲

### 6.1 单位换算链

模块内只有两套换算，且都集中在发送前一刻完成。

**速度（速度模式）**

```text
上层：输出轴角速度 ω [rad/s]
   │  × Gearbox_Rate（= 电机轴转速 / 输出轴转速）
   ▼
电机轴角速度 [rad/s]
   │  ÷ BASIC_MATH_RPM_TO_RADPS（= 2π/60 ≈ 0.10471976）
   ▼
电机轴转速 [RPM]
   │  round(×10)/10  → 0.1 RPM 量化
   │  clamp 到 [0.1 或 0, 6000]
   ▼
0xF1 的 float32 大端字段（幅值），符号进方向字节
```

数值锚点：

| 物理量 | 数值 |
| --- | --- |
| `BASIC_MATH_RPM_TO_RADPS` | 0.1047197551 rad/s per RPM |
| 1 rad/s | 9.5492965855 RPM |
| 6000 RPM | 628.3185 rad/s |
| 0.1 RPM | 0.01047198 rad/s |
| 60 RPM 的 float32 大端 | `42 70 00 00` |

手册 §4.4.2 规定的速度范围是 0.1~6000 RPM，与本模块的量化/限幅一致；但 `Set_Target_Omega(0)` 会发送 0，这是范围外的边界情况（见 9.7）。

**位置（绝对位置模式）**

```text
上层：有符号编码器计数（电机轴，51200 计数/圈）
   │  clamp 到 [Min_Encoder, Max_Encoder]
   │  取 64 位绝对值 → uint32 幅值
   ▼
0xF2 的 uint32 大端位置字段 + 方向字节
```

数值锚点：

| 物理量 | 数值 |
| --- | --- |
| 每圈计数 | 51200（手册 §4.4.3） |
| 1 计数 | 0.00703125° |
| 90° | 12800 计数 |
| 360° | 51200 计数 |
| `INT_MIN` 的幅值 | 2147483648（落在 uint32 内） |

**关键：位置模式没有减速比参与**。`Init_Absolute_Position_Mode` 不接收也不设置 `Gearbox_Rate`；`crt_decare.cpp:51-52` 直接按 `angle × 51200 / 360` 换算。这等价于假设"电机轴与关节输出轴 1:1"。如果关节带减速箱，这个换算和实际角度会差一个减速比倍数（见 9.3）。

### 6.2 8+3 / 8+5 分帧与邮箱预算

经典 CAN 单帧最多 8 字节，而协议帧是 11 或 13 字节，因此必须拆：

| 逻辑帧 | 第一帧 | 第二帧 | 邮箱预算 |
| --- | --- | --- | --- |
| `0xF1`（11 B） | 字节 0..7（8 B） | 字节 8..10（3 B） | 2 |
| `0xF2`（13 B） | 字节 0..7（8 B） | 字节 8..12（5 B） | 2 |
| `0xFA`（6 B） | 整帧 | — | 1 |
| `0xFB`/`0xFC`（5 B） | 整帧 | — | 1 |
| `0x30` 查询（5 B） | 整帧 | — | 1 |
| `0x30` 应答（7 B） | 整帧 | — | — |

拆帧位置不是字段边界：

- `0xF1` 的 float 速度占字节 5..8，其中字节 8 被切到第二帧；
- `0xF2` 的 uint32 位置占字节 7..10，其中字节 8..10 在第二帧。

所以**"两帧必须连续、按序、不被插入"**是协议隐含的硬约束。`0xF1` 路径依赖三点来满足它：

1. 同一 CAN 上的所有发送都从同一任务串行调用（`crt_decare.h:45-46` 的调用约定）；
2. bxCAN 对同 ID 的报文按邮箱号（即 HAL 选中的最小空闲邮箱，等价于请求顺序）发送；
3. 发送前检查 `HAL_CAN_GetTxMailboxesFreeLevel >= 2`——**只有 `Set_Target_Omega` 做了这一步**（cpp:72-75）。

`0xF2` 路径只有第 1、2 点，没有邮箱预检，因此半帧风险高于 `0xF1`。邮箱预算的实际行为：

- `Set_Target_Omega`：预检 <2 时**整帧丢弃并静默返回**（cpp:72-75）。这避免了"只发第一帧"的常见半帧，但预检不是预留：预检通过后，若另一个上下文抢走邮箱，第二帧仍可能失败，第一帧已经排队。两次发送的返回值都用 `(void)` 丢弃（cpp:76-77），所以失败不可见。旧版这里会先判断第一帧 status 再决定是否发第二帧，并把第二帧状态返回给调用方；新版是"两次都尝试、结果都不看"。
- `Set_Target_Position`：**没有预检**（cpp:119-120）。若只剩 1 个邮箱，第一帧 8 B 进邮箱、第二帧 5 B 失败，驱动器收到半条命令。两次返回值都丢弃。
- `Send_Simple_Command`：单帧，**没有预检**（cpp:138-139）；单帧不存在半帧问题，但失败同样不可见。
- `Process_Position_Query`：单帧，无预检（cpp:172）；失败不可见。

`CAN_Transmit_Data`（drv_can.cpp:205-225）返回类型是 `uint8_t`（HAL 状态），会把不足 8 字节的数据复制到 8 字节零填充暂存区，避免 HAL 固定按 8 字节读造成越界读——所以 DLC=3/5 是安全的。

### 6.3 查询的真实节奏

`Process_Position_Query` 现在就是一个"发一帧"的函数，**没有内部最小间隔，也没有超时**。实际查询频率完全等于调用频率：

| 调用方式 | 实际查询行为 |
| --- | --- |
| 每 1 ms 调用一次 | 约 1000 帧/s；驱动不会拦，需应用层自己限流 |
| ArmTask 每轮 7~11 ms，3 个关节轮转 | 每个关节约 21~33 ms 一帧，整体约 90~140 帧/s |
| 每 100 ms 调用一次 | 10 Hz |

当前机械臂的实际时序：

```text
ArmTask 循环 ≈ 7~11 ms（3 × osDelay(3) + osDelay(2) + 发送耗时）
每个循环只调用一个关节的 Process_Position_Query（索引 0→1→2 轮转）
→ 同一关节每 3 个循环被调用一次 ≈ 21~33 ms
→ 每次调用都发帧 ⇒ 到位标志刷新机会 ≈ 21~33 ms 一次
```

这带来两个推论：

1. 查询帧数和"应用层调用次数"一一对应；不再有"确认拍"消耗一次调用却不发帧的情况。
2. 2 ms 间隔、10 ms 超时这些旧约束已不存在；如果希望限制查询率，必须在应用层做（例如按 tick 分频），而不是期待驱动内部节流。

> 历史对比：旧版是"提交拍 + 确认拍"的两拍状态机，每发一帧需要两次调用，因此旧文档算出 42~66 ms 的查询周期；本次重构删除了确认拍，同一 ArmTask 节奏下缩短为 21~33 ms。

### 6.4 PRIMASK 临界区（已删除，历史对比）

当前 `Process_Position_Query` 里**没有** `__get_PRIMASK()`、`__disable_irq()`、`__enable_irq()`，也没有直接调用 `HAL_CAN_AddTxMessage`。原因是它已经没有任何"提交 + 本地记账"需要原子化：帧缓冲在栈上，发送是一次 `CAN_Transmit_Data`，函数不读写共享的查询状态。

为什么可以删掉：

- 查询不再有 `Query_Tx_Buffer` / `Submit_Tick` / `Finished_Tick` 这类需要与 HAL 提交成对更新的字段；
- 单帧发送由 HAL 内部完成邮箱写入，调用方不需要"先拿邮箱号、再记账"；
- 发送仍约定在单任务上下文串行调用，不存在两个任务同时改查询状态的窗口；
- 跨上下文的 `Position_Reached` 是单字节 `volatile bool`，中断写、任务读，不需要临界区保护。

> 以下为旧实现（已删除），仅用于解释历史文档里的术语：
>
> ```c
> const uint32_t primask = __get_PRIMASK();
> __disable_irq();
> ... HAL_CAN_AddTxMessage(...) ...
> if (primask == 0U) { __enable_irq(); }
> ```
>
> - `__get_PRIMASK()` 保存进入前的中断状态，退出时只在原本开启的情况下恢复，避免把调用者更外层的临界区提前打开。
> - 关中断期间屏蔽的不只是外设中断，还包括 FreeRTOS 的 PendSV/SysTick，因此也会阻止任务切换。
> - 旧版受保护的是"裸 HAL 提交 + 查询字段更新"；2 ms/10 ms 节拍判断仍在临界区外，所以它从来没有让整个状态机变成线程安全。
> - 成本是几百纳秒到几微秒的中断延迟；旧文档提醒不要在这个区间里加延时、日志或浮点运算。

删除临界区**不等于**让驱动变成多上下文安全：如果将来真的有多个任务/中断同时发送，仍需要外部互斥或"单发送者"队列。当前的安全性来自工程约定，而不是驱动内部的锁。

### 6.5 到位标志的语义与生命周期

| 时刻 | 事件 | `Position_Reached` |
| --- | --- | --- |
| 构造 | 对象创建 | `false` |
| 任意 `Init_*` | 初始化 | 清 `false`（cpp:28、cpp:42） |
| `Set_Target_Position` 发送前 | 新运动指令 | 清 `false`（cpp:117） |
| 收到合法 `0x30` 应答，Byte2=1 | 驱动器报告到位 | `true`（cpp:197） |
| 收到合法 `0x30` 应答，Byte2=0 | 驱动器报告未到位 | `false`（cpp:197） |
| 收到非法/其它地址/坏校验帧 | 丢弃 | 不变 |
| 总线断开、驱动器掉电 | 无帧 | **保持旧值** |

语义边界：

- 它回答的是"最近一次有效应答说电机到没到位"，**不是**"我这条命令执行完了"。
- 没有"这条应答对应哪条命令"的关联，也没有时间戳；上层若需要严格语义，应在发令时记录 tick，收到 `true` 时再判断时间窗。
- 应用层当前每个循环（约 7~11 ms）重发一次绝对位置命令，每次都会把标志清 `false`；而查询每约 21~33 ms 才更新一次，所以即使有人读，也只能看到"两次重发之间是否恰好收到过一次到位应答"，可观测窗口很短（见 7.2）。
- 查询现在不再按模式屏蔽，速度对象调用 `Process_Position_Query` 也会发帧；但速度模式下驱动器是否响应 `0x30`，取决于驱动器自身，驱动不做区分。

### 6.6 `Tx_Transaction_Busy`（已删除，历史对比）

上一版的设计意图：命令发送期间置位 `Tx_Transaction_Busy`，让查询函数避让，避免查询帧插进"8+3 / 8+5"两帧之间。

本次重构把它连同 `Set_Target_Position`、`Send_Simple_Command` 里的置位/清零一起删除。原因：

- 所有发送函数都是**同步完成**的（`HAL_CAN_AddTxMessage` 只写邮箱，不等待发送），函数返回前事务窗口就结束了；
- 查询函数在同一任务中调用，不可能在发送函数执行到一半时插入；
- 查询本身已经不再检查这个标志，留着它也不会改变任何行为。

旧标志的局限（也是删除它的理由）：

- 它只影响查询，**不影响**其它发送函数——如果真有两个任务同时发命令，它们不会互相检查这个标志，仍可能交错；
- 它不是锁，只是提示；不能替代"同一 CAN 串行调度"的调用约定；
- 删除后少了一个"看起来像锁、实际不保护任何东西"的成员，代码语义更诚实。

当前对"两帧连续"的保证主要剩下：单任务串行调用 + `Set_Target_Omega` 的 2 邮箱预检。`Set_Target_Position` 没有预检，因此它的半帧风险仍然存在（见 9.1、9.8）。

### 6.7 单 ID + 软件寻址

- 所有实例的发送 ID 都是 `0x1001`（h:56，无 setter）。CAN 仲裁只看 ID，因此同一总线上各电机的报文优先级完全相同，谁先占邮箱谁先发。`0x1001` 是工程约定，手册没有规定它。
- 接收侧 `CAN_Init(&hcan2, Extended, 回调)` 使用零掩码（`drv_can.h` 的 `FilterID1/FilterID2` 默认 0），**接受所有扩展帧**；真正的设备过滤发生在 `CAN_RxCpltCallback` 的 `rx[1] == Slave_Address`。
- 因此同一总线挂多台同型号电机是可行的，但要求：
  1. 从机地址唯一；
  2. 回调必须像 `Class_Arm_Decare::CAN_RxCpltCallback` 那样把帧广播给每个对象（crt_decare.cpp:81-88）；
  3. 不要用广播地址 0 发命令（驱动器不应答，反馈永远不更新）。
- 若两个对象配置了相同地址，它们会同时接受同一应答，且都认为自己是目标——驱动层无法发现这种配置错误。

### 6.8 校验和

- 算法：`SUM8 = (b0 + b1 + ... + bn) & 0xFF`，即 `Basic_Math_Sum_8`。
- 覆盖范围：**校验字节之前的全部字节**（含地址、功能码、参数、载荷）。
- 弱校验：8 位和只能发现单字节错误和部分多字节错误，随机噪声约有 1/256 概率碰巧通过；但 CAN 链路层本身有 15 位 CRC 和自动重发，应用层再加一层和校验主要是防"软件拼帧错误/漏字节"。
- 收发对称：发送端 `SUM` 放在倒数第二字节，接收端用同一函数重算后比对 `rx[5]`。
- 手册通用帧结构同样规定 `SUM8` 为前面所有字节的 8 位累加，与代码一致。

---

## 7 集成与调用现状

### 7.1 初始化顺序

`Robot_Init()`（robot.cpp:76-96）的执行顺序决定了驱动能正常工作的前置条件：

```text
Robot_Init()
 ├── __disable_irq()                          // 初始化期间不响应中断
 ├── SYS_Timestamp.Init(&htim5); Start        // 时间戳（drv_can 接收用）
 ├── CAN_Init(&hcan1, Extended, nullptr)      // CAN1 只发不收
 ├── CAN_Init(&hcan2, Extended, CAN2_PD42S1_Rx_Callback)
 ├── Synex.Init / UART_Init                   // 串口调参
 ├── OSTaskInit()                             // 创建 ArmTask / SynexTask
 └── __enable_irq()
```

`ArmTask` 启动后第一件事是 `arm.Init()`（robot.cpp:122），其中：

```text
Class_Arm_Decare::Init()
 ├── Motor_Joint[0..2].Init_Absolute_Position_Mode(&hcan2, 0x05/0x06/0x07, 25, 300, INT_MAX, INT_MIN)
 ├── Motor_Gripper.Init(&htim1, CH1, ...)
 └── Set_Pose(Arm_Init_Pose)   // 立即发 3 条 0xF2（每条内部 osDelay(3)）
```

关键点：

- 驱动 `Init_*` **不发送使能命令**，也不检查驱动器是否已使能。当前仓库中 `Set_Status_ENABLE()` 没有调用者，因此"上电后电机是否可动"取决于驱动器自身的上电默认状态，而不是这份代码。
- `Init_*` 也不记录模式；上层调用哪个 `Set_Target_*`，驱动就发哪种帧。
- 驱动的接收回调必须在 `CAN_Init` 之前/同时注册（它由 `CAN_Init` 保存到管理对象里），否则收不到应答。
- `CAN_Init` 的帧类型必须是 `Extended`：`CAN_Transmit_Data` 按管理对象里保存的帧类型决定把 ID 放进 `StdId` 还是 `ExtId`（drv_can.cpp:217-219）。若初始化成 `Standard`，`0x1001` 会被塞进只有 11 位的 `StdId`，要么触发 HAL 断言，要么被硬件截断成错误 ID。

### 7.2 机械臂的实际用法

`crt_decare.cpp`：

| 行为 | 代码 | 说明 |
| --- | --- | --- |
| 角度→计数 | `lround(Angle * 51200.0 / 360.0)`（第 51-52 行） | 假设 1:1 直连；负角度得到负计数 |
| 发位置 | `Motor_Joint[i].Set_Target_Position(encoder)`（第 53 行） | 每条命令后 `osDelay(3)`（第 57 行），保证与下一条间隔 ≥ 2 ms |
| 查询 | `Process_Position_Query()`（第 75-79 行） | 轮转 3 个关节，每轮只查一个 |
| 收帧 | `CAN_RxCpltCallback` 遍历 3 个电机（第 81-88 行） | 每个对象按自己的地址过滤 |

`StartARMTASK`（robot.cpp:120-130）每轮：

```text
arm.Set_Pose({jiont1, jiont2, jiont3}, gripper)   // 3 条 0xF2 + 1 条舵机 PWM
arm.Process_Position_Query()                     // 1 个关节的 0x30 查询（每次调用都发帧）
osDelay(2)
```

注意：`Set_Pose` 每轮无条件重发 3 条绝对位置命令，即使目标没有变化。绝对位置命令本身是幂等的（重复发同一目标不会累积误差，手册 §4.4.3 也提到到达后重复同值不会继续运动），但这意味着：

- 总线持续有流量（约 640~1000 帧/s，典型 700~800，见 7.6）；
- 每个关节的 `Position_Reached` 每个循环（约 7~11 ms）被清一次，而查询每约 21~33 ms 才更新一次，标志几乎不可能被稳定观察到 `true`；
- 目前没有任何代码读取 `Get_Position_Reached()`，所以上述问题暂时不影响功能，只影响"将来想用它做到位判断"的可行性。

### 7.3 底盘代码：已编译、未实例化

`crt_mw.cpp` 里有完整的速度模式用法：

```cpp
Motor_Wheel[0..3].Init_Speed_Mode(&hcan1, 0x01..0x04, 1.0f);   // crt_mw.cpp:33-36
Motor_Wheel[i].Set_Target_Omega(Target_Wheel_Omega[i]);        // crt_mw.cpp:170
osDelay(2);                                                    // crt_mw.cpp:171
```

但在整个 `Code/` 树中**没有 `Class_Chassis_MW` 的实例**，`robot.cpp` 也只创建了 `arm` 和 `Synex`。因此：

- CAN1 虽然被 `CAN_Init(..., nullptr)` 启动，但没有任何电机对象绑定它；
- 速度模式路径当前处于"可编译、不可运行"状态；
- `Set_Target_Omega` 在本仓库中实际没有运行时调用者；它返回 `void`，即使调用也无法从返回值判断是否发出。

### 7.4 最小接入示例

```cpp
#include "crt_decare.h"   // 或直接 #include "dvc_motor_pd42s1.h"

Class_Motor_PD42S1 Motor;

// CAN2 的接收回调里把帧转交给对象（robot.cpp 已按此实现）
static void CAN2_Rx(CAN_RxHeaderTypeDef &Header, uint8_t *Buffer)
{
    Motor.CAN_RxCpltCallback(Header, Buffer);
}

void Example_Init()
{
    // 前置：CAN_Init(&hcan2, CAN_Frame_Type::Extended, CAN2_Rx) 已执行
    Motor.Init_Absolute_Position_Mode(&hcan2, 0x05U, 25U, 300U,
                                      /*max=*/200000, /*min=*/-200000);
    Motor.Set_Status_ENABLE();          // 驱动不会自动使能！
}

void Example_Loop()                     // 放在周期任务中；查询频率由本函数决定
{
    const float angle_deg = 30.0f;
    const int counts = static_cast<int>(lround(angle_deg * 51200.0 / 360.0));
    Motor.Set_Target_Position(counts);
    Motor.Process_Position_Query();     // 每调用一次就发一帧 0x30
    if (Motor.Get_Position_Reached()) { /* 到位处理 */ }
}
```

> 注意：`Process_Position_Query` 每次调用都会发一帧，不再有"确认拍"；如果 `Example_Loop` 的频率很高，需要应用层自己分频或限流。`Set_Target_Position` / `Set_Target_Omega` 的发送都是 best effort，调用返回不代表驱动器已收到。

### 7.5 当前"已实现但未接线"的功能

| 接口 | 仓库中的调用者 | 影响 |
| --- | --- | --- |
| `Set_Status_ENABLE` | 无 | 驱动器是否使能取决于其自身默认状态 |
| `Set_Status_DISABLE` | 无 | 无法从软件失能 |
| `Clear_State` | 无 | 堵转/刹车后无法清状态 |
| `Brake` | 无 | 无软件急停 |
| `Get_Position_Reached` | 无 | 到位反馈无人消费 |
| `Set_Target_Omega` | 仅 `crt_mw.cpp`（未实例化） | 速度模式实际未运行 |
| `Init_Speed_Mode` | 仅 `crt_mw.cpp`（未实例化） | 同上 |

结论：**当前真正跑起来的只有"机械臂 3 关节绝对位置 + 到位查询"，且没有使能流程。**

### 7.6 总线与时间预算

| 项目 | 估算 | 说明 |
| --- | --- | --- |
| CAN 位速率 | 1 Mbps | PCLK1 42 MHz / 2 / (1+16+4) = 1 Mbps |
| 单条 `0xF2` | 2 帧（8 B + 5 B） | 约 130 + 110 位（位填充前） |
| ArmTask 每轮 | 3 条位置（6 帧）+ 1 条查询（1 帧） | 约 7~11 ms（典型 9~10 ms） |
| 帧率 | 约 7 帧 / 每轮 ≈ 640~1000 帧/s（典型 700~800） | 查询每轮 1 帧，不再有"确认拍"占位 |
| 总线占用 | 约 8%~13%（典型 9%~10%） | 扩展帧名义约 130 位，加位填充 |
| 每关节查询 | 约 21~33 ms 一次（≈30~48 Hz） | 3 个关节轮转，每次调用发一帧 |
| 位置命令间隔 | ≥ 2 ms | `osDelay(3)` 实际延时 2~3 ms，应用层保证 |
| 查询间隔 | 无驱动约束 | 由应用层决定；当前为每轮 1 帧 |

余量充足，当前瓶颈不在总线，而在"反馈只有到位标志、且应用层没有消费"以及"位置/状态命令的送达没有确认"。

---

## 8 静态验证与数据

### 8.1 帧构造复核

用独立 Python 脚本按 cpp 的构造逻辑重新实现组帧，再与手算比对。位置帧同样按机械臂配置（加速度 25、速度 300 RPM）计算。结果：

| 校验项 | 结果 |
| --- | --- |
| `0xF1` 60 RPM 帧 | `C5 05 F1 00 00 42 70 00 00 6D 5C`，与手算一致 |
| `0xF1` −60 RPM 帧 | 方向字节 `01`，其余不变，SUM 由 `6D` 变 `6E`，符合"和随方向字节 +1" |
| `0xF2` 90° 帧 | `C5 05 F2 00 19 01 2C 00 00 32 00 34 5C`，位置字段 `00 00 32 00` = 12800 |
| `0xFA` 使能/失能 | `C5 05 FA 00 C4 5C` / `C5 05 FA 01 C5 5C`，SUM 随参数字节 +1 |
| `0xFB` / `0xFC` | `C5 05 FB C5 5C` / `C5 05 FC C6 5C` |
| `0x30` 查询 | `C5 05 30 FA 5C` |
| `0x30` 应答（到位/未到位） | `C5 05 30 01 01 FC 5C` / `C5 05 30 01 00 FB 5C` |
| 分帧长度 | 11 = 8+3，13 = 8+5，其余单帧，与代码 `DLC` 参数一致 |

手册示例交叉核对：

| 手册条目 | 手册示例 | 复核结论 |
| --- | --- | --- |
| §4.4.2 `0xF1` 600 RPM | `C5 01 F1 00 64 44 16 00 00 75 5C` | `0x44160000` = 600.0f，大端；SUM 0x75 正确 |
| §4.4.3 `0xF2` 2000 RPM / 512000 | `C5 01 F2 00 64 07 D0 00 07 D0 00 CA 5C` | 速度 0x07D0=2000；位置 0x0007D000=512000；SUM 0xCA 正确 |
| §4.3.17 `0x30` 到位应答 | `C5 01 30 01 01 F8 5C` | Byte1=操作结果 1；Byte2=到位 1；SUM 0xF8 正确 |

### 8.2 数值检查

| 检查 | 值 |
| --- | --- |
| `2π/60` | 0.10471975511965977 |
| 6000 RPM 对应 rad/s | 628.3185307 |
| 360/51200 | 0.00703125°/count |
| 90° 对应计数 | 12800（`lround` 恰好整除） |
| 60.0f 的 IEEE-754 大端字节 | `42 70 00 00` |
| 0.1f 的 IEEE-754 大端字节 | `3D CC CC CD` |
| CAN 位时间 | 42 MHz / 2 = 21 MHz；21 / 21 TQ = 1 Mbps |
| 1 帧 8 字节扩展帧 | 名义约 130 位，加位填充约 130~155 位 |
| `Class_Motor_PD42S1` 大小 | 32 B（9 个字段，偏移见 4.6） |
| 手册 `0xF1` 速度范围 | 0.1~6000 RPM（§4.4.2） |
| 手册 `0xF2` 速度范围 | 0~6000 RPM（§4.4.3） |

### 8.3 边界与异常路径

| 输入/事件 | 代码行为 | 评价 |
| --- | --- | --- |
| `target_omega = 0` | 发 0 速度帧，方向 0 | 手册 §4.4.2 范围是 0.1~6000，0 不在文档范围；实际响应未上机验证 |
| `target_omega` 极小非零（如 0.001 rad/s） | 量化后抬到 0.1 RPM | 避免被驱动器当成 0 |
| `target_omega` 极大 | 限幅 6000 RPM | 安全 |
| `target_omega = NaN` | `fabs/round` 传播 NaN，比较全为 false，NaN 被写进帧 | **无 NaN 防护**，属真实缺陷 |
| `target_omega = ±Inf` | `fabs` 得 Inf，`> 6000` 成立 → 限幅到 6000 RPM，方向按符号 | 不会下发 Inf，等价于满速 |
| `target_encoder < Min` | 裁剪到 `Min_Encoder` | 符合注释"clipped" |
| `target_encoder = INT_MIN` | int64 取绝对值 → 2147483648，正常编码 | 处理正确 |
| `Max_Encoder < Min_Encoder` | 只按先 Min 后 Max 判断，结果取决于具体值 | 配置错误无检查 |
| `Absolute_Position_Speed_RPM = 0` | 发速度 0 的位置帧 | 手册 §4.4.3 字段范围 0~6000，数值在范围内；0 速度的运动响应未在已核对条目中说明 |
| `Absolute_Position_Speed_RPM > 6000` | 限幅 6000 | 安全 |
| 应答地址不匹配 | 丢弃 | 多电机共存的关键 |
| 应答校验和错误 | 丢弃 | — |
| 应答 DLC ≠ 7 | 丢弃 | 位置/速度反馈也会被丢 |
| 邮箱不足（`Set_Target_Omega`） | 预检 <2 时整帧丢弃并返回 | 避免半帧，但失败不可见 |
| 邮箱不足（位置命令） | 第一帧可能已发、第二帧失败，无返回 | **半帧风险** |
| 邮箱不足（状态命令/查询） | 单帧发送失败，无返回 | 失败不可见，但无半帧 |
| CAN 未启动 | 所有发送路径都静默失败 | `Set_Target_Omega` 连状态检查也没有了 |
| `CAN_Handler == nullptr` | 发送路径解引用空指针 | 未 Init 调用即 HardFault |

### 8.4 本次验证的范围

- **已做**：2026-11-15 用仓库 `scripts/build.ps1` 做 Debug 构建，exit 0，FLASH 32400 B / RAM 28432 B；clang-format 校验通过；独立 Python 脚本复核全部命令帧、校验和、单位换算与边界值；HAL 源码核对；手册 V1.2 指定章节逐条核对。
- **未做**：未上机，未用 CAN 分析仪抓取真实帧；未确认驱动器对 `0xF1` 零速度、`0xF2` 速度 0、重复绝对位置命令的实际响应；未做总线错误注入、驱动器掉线/恢复测试；没有做独立的 `-Wall/-Wextra` 告警审计。
- 本次重构删除的 10 ms 超时/2 ms 闸门已不存在，因此也不再需要测试这些分支；相应地，"查询被节流"不再是驱动行为，而是应用层是否限流的问题。

---

## 9 风险、限制与改进建议

按影响排序。每条都给出代码证据与影响，便于决定是否修改。注意：本版把"best effort 发送"和"查询节奏交给应用层"视为**明确的设计取舍**，不再当作实现缺陷；下面标注的是取舍的边界与残余工程风险。

### 9.1 位置/状态命令发送失败不可见（设计取舍）

- 证据：`Set_Target_Position` 返回 `void`（h:30、cpp:119-120 丢弃返回值）；`Send_Simple_Command` 同样丢弃（cpp:138-139）；两者都没有 `HAL_CAN_GetTxMailboxesFreeLevel` 预检。`Set_Target_Omega` 虽然预检了 2 个邮箱（cpp:72-75），但返回值仍是 `void`，两次发送结果也丢弃（cpp:76-77）。
- 设计意图：头文件 h:25-26 写明"发送为尽力而为：邮箱不足或发送失败时丢弃本帧，下一次调用会下发新值"。对于周期性控制（每轮重发目标），丢一帧通常可由下一帧补偿，因此不引入返回值/重试是合理的。
- 残余风险：单次最终位置命令、`Brake()`、`Set_Status_DISABLE()` 这类"只发一次"的命令如果丢失，上层完全不知道；`Set_Target_Position` 没有邮箱预检，仍可能出现半帧。
- 建议（按需，不是必须）：如果业务需要确认，给位置/状态命令增加 `bool`/`HAL_StatusTypeDef` 返回并做 2 邮箱预检；或者统一走一个"两帧都提交成功才算成功"的发送事务。若保持 best effort，应在调用约定里明确"这些命令可能丢失，关键动作需要重复发送或读回状态"。
- 相关契约缺口：`crt_decare.h:45-46` 把"每条电机命令提交前至少两个空闲发送邮箱"写成调用方约定，但 `crt_decare.cpp` 只用 `osDelay(3)` 控制间隔，从未查询邮箱余量。该契约目前仅靠"总线上没有第二个发送者"成立，一旦机械臂与底盘/其它设备共用同一 CAN 就不再安全。

### 9.2 两个 Init 的字段集合不一致（中）

- 证据：`Init_Absolute_Position_Mode` 不设置 `Gearbox_Rate`（cpp:36-42），而 `Gearbox_Rate` 是速度模式换算的唯一减速比来源；`Init_Speed_Mode` 不设置 `Max_Encoder/Min_Encoder/Absolute_Position_Speed_RPM`（cpp:24-28）。
- 影响：
  1. 同一对象先做速度初始化（减速比 2.0）再做位置初始化，`Gearbox_Rate` 仍是 2.0；位置路径不用它，但对象状态不再"干净"；
  2. 只做过速度初始化的对象如果误调 `Set_Target_Position`，会因 `Max=Min=0` 把所有目标裁成 0；
  3. 由于模式字段已删除，驱动无法判断"这个对象现在应该用哪套接口"，误调用不会报错。
- 建议：两个 Init 都显式初始化**全部**字段；或在应用层把速度对象和位置对象分开封装，不要在同一对象上混用两套 Init。

### 9.3 位置模式与减速比假设（中）

- 证据：`crt_decare.cpp:51-52` 用 `angle × 51200 / 360` 换算；驱动的位置模式不接收减速比（h:20-23）。
- 影响：若关节输出轴与电机轴之间有减速箱，下发计数与期望角度相差减速比倍数，表现为"转不到位/转过头"。
- 建议：确认机械结构是否为 1:1；若否则在 `crt_decare` 里乘 `Gearbox_Rate`，或给位置模式 Init 增加减速比参数。

### 9.4 到位标志存在跨命令竞态（中）

- 证据：`Set_Target_Position` 在发送前清标志（cpp:117），但查询帧与应答没有命令关联；任何合法 `0x30` 应答都会写标志（cpp:197）。
- 影响：新命令发出后、旧查询的应答到达时，旧结果会被当成新命令的结果。窗口约等于"查询发出到应答返回"的时间（通常 < 1 ms），概率低但真实存在。
- 建议：增加"查询序号/发送 tick"关联，或至少在 `Set_Target_Position` 后丢弃一段时间内的应答；更彻底的做法是让查询携带序号（当前协议帧没有序号字段，只能在应用层用时间窗近似）。

### 9.5 查询与运动命令没有统一节流（应用层职责）

- 证据：`Process_Position_Query` 内部没有任何时间判断（cpp:162-173）；`Set_Target_Omega` / `Set_Target_Position` / `Send_Simple_Command` 也不更新任何"总线空闲起点"。查询是否插在运动命令之后，完全取决于调用顺序。
- 设计意图：重构明确把"调用时机与频率"交给应用层（h:40、cpp:171 注释）。当前 `ArmTask` 每轮先发 3 条位置命令（每条 `osDelay(3)`），再发 1 条查询，查询前约有 2~3 ms 间隔，这是应用层的调度结果，不是驱动保证。
- 影响：如果其它任务/中断在同一 CAN 上高频发查询，可能与运动命令交错，破坏"两帧连续"的硬约束；如果应用层连续调用查询，也会无节制占用邮箱。
- 建议：在应用层维护一个"最后一次任意发送完成"的 tick，查询统一以它为基准；或者把"运动命令 + 查询"放进同一个串行调度器。不要指望驱动内部再提供节流。

### 9.6 加速度字段单位口径不一致（低，但影响理解）

- 证据：h:14 注释写"加速度为协议中的整数 RPM/s 档位（0～200）"；手册 §4.4.2 写"加减速度 0~200（0=直接启动）"，§4.4.3 只把 Byte2 称为加减速度，未在已核对条目中给出单位或范围。
- 影响：若实际是"档位"而不是 RPM/s，按 RPM/s 调参会导致加速曲线与预期不符；代码层面只透传字节，不影响帧正确性。
- 建议：以手册完整章节或实测为准统一注释；在未确认前，把它当作"0~200 的无量纲配置值"更安全。

### 9.7 速度 0 与配置 0 的边界（低）

- 证据：`Set_Target_Omega(0)` 会发 `0xF1` 且速度字段为 0（cpp:55-58 的守卫只对非零目标生效）；`Absolute_Position_Speed_RPM` 允许配 0 并原样下发（cpp:95-99、107-108）。
- 手册依据：`0xF1` 的速度范围是 0.1~6000 RPM（§4.4.2），因此 0 速度帧不在文档范围；`0xF2` 的速度字段范围是 0~6000 RPM（§4.4.3），配置 0 数值上合法，但 0 速度时电机如何动作未在已核对条目中说明。
- 建议：在驱动或应用层把"0 速度"映射为明确的 `Brake()`/停止命令，或在手册/实机确认前禁止下发 0 速度。

### 9.8 健壮性与安全边界（中）

| 问题 | 证据 | 影响 |
| --- | --- | --- |
| 未校验 CAN ID | cpp:178-189 只查 IDE/RTR/DLC 和字节模板 | 总线上同地址同格式的伪造帧会被采信 |
| `CAN_Handler` 空指针 | cpp:72、119-120、138-139、172 | 未 Init 调用即 HardFault |
| `Set_Target_*` 不校验调用场景 | cpp:45、80 | 速度对象收到位置命令或反之，静默发错指令（没有模式字段可查） |
| 假设 CAN 配置为扩展帧 | drv_can.cpp:217-219 | 若 `CAN_Init` 传 Standard，`0x1001` 会被塞进 11 位 `StdId`，断言失败或 ID 被截断 |
| `DLC != 7` 硬编码 | cpp:179 | 驱动器若改回 8 字节应答，反馈全部丢失 |
| 无 NaN 防护（Inf 会被限幅） | cpp:47-58 | 上层算出 NaN 会原样下发；`Basic_Math_Is_Invalid_Float` 未被使用 |
| 配置参数无范围校验 | cpp:24-28、36-42 | 加速度 >200、地址 0、`Min>Max`、减速比 0 都直接接受，错误配置静默生效 |
| 位置/状态命令无邮箱预检 | cpp:119-120、138-139 | 位置命令在极端情况下发出半帧；状态命令单帧不存在半帧，但失败同样不可见 |
| 无诊断计数 | 全文件 | 现场无法区分"没发出去/没应答/校验错" |

### 9.9 缺少位置/速度/电流反馈（设计限制）

- 当前只解析 `0x30`。若上层需要闭环（例如关节限位保护、堵转检测），必须扩展接收解析，或改用保留完整反馈的旧版驱动。
- 代价评估：恢复位置/速度反馈需要 8+2 分帧缓存、超时清理、单位换算，代码量约翻倍；查询侧已经无状态，扩展反馈不会与现有查询状态机冲突（因为没有状态机）。

### 9.10 建议优先级

| 优先级 | 建议 | 预期收益 |
| --- | --- | --- |
| P0 | 明确使能流程（Init 后调用 `Set_Status_ENABLE`） | 保证电机真的可动 |
| P1 | 若关键命令需要确认，给位置/状态命令加返回值并做 2 邮箱预检 | 消除"单次命令丢失/半帧"的不可见性（按需，不是当前设计的必改项） |
| P1 | 补 NaN/空指针/配置范围校验 | 避免 HardFault 与错发指令 |
| P2 | 到位标志加序号/时间窗 | 让反馈可用于控制 |
| P2 | 应用层避免每个循环（约 7~11 ms）重发位置命令，并统一查询/运动调度 | 降低总线占用、让到位标志可观测、避免插帧 |
| P3 | 恢复位置/速度反馈或增加诊断计数 | 提升可维护性 |

---

## 10 附录

### A 接口速查

| 方法 | 上下文 | 返回 | 作用 |
| --- | --- | --- | --- |
| `Init_Speed_Mode(hcan, addr, gear, accel=0)` | 任务，一次 | void | 绑定速度配置；不记录模式、不使能 |
| `Init_Absolute_Position_Mode(hcan, addr, accel, rpm, max, min)` | 任务，一次 | void | 绑定位置配置；不记录模式、不使能 |
| `Set_Target_Omega(rad_s)` | 任务 | void | 发 `0xF1`，两帧；best effort |
| `Set_Target_Position(counts)` | 任务 | void | 发 `0xF2`，两帧，带裁剪；best effort |
| `Set_Status_ENABLE()` | 任务 | void | `0xFA` + `00` |
| `Set_Status_DISABLE()` | 任务 | void | `0xFA` + `01` |
| `Clear_State()` | 任务 | void | `0xFB` |
| `Brake()` | 任务 | void | `0xFC` |
| `Process_Position_Query()` | 任务，周期 | void | 每次调用发一帧 `0x30`；频率由应用层决定 |
| `CAN_RxCpltCallback(header, data)` | CAN RX 中断 | void | 解析 `0x30` 应答 |
| `Get_Position_Reached()` | 任意 | bool | 读到到位标志 |

### B 常量与配置

| 名称 | 值 | 位置 | 说明 |
| --- | --- | --- | --- |
| `MOTOR_MAX_SPEED_RPM` | 6000.0f | cpp:16 | 速度上限 |
| `QUERY_POSITION_REACHED` | 0x30 | cpp:17 | 查询功能码 |
| `CAN_Tx_ID` | 0x1001 | h:56 | 固定发送 ID（工程约定） |
| 默认从机地址 | 0 | h:55 | 广播，实际必须覆盖 |
| 默认减速比 | 1.0f | h:59 | 仅速度模式使用 |
| 默认加速度 | 0 | h:60 | 0 表示直接启动（手册 §4.4.2） |
| 每圈计数 | 51200 | h:29 注释 | 位置单位（手册 §4.4.3） |
| `0xF1` 速度范围 | 0.1~6000 RPM | 手册 §4.4.2 | 0 速度不在文档范围 |
| `0xF2` 速度范围 | 0~6000 RPM | 手册 §4.4.3 | 位置模式速度字段 |
| 查询间隔 / 超时 | 无驱动常量 | — | 由应用层决定；旧版 2 ms/10 ms 已删除 |

### C 协议字节偏移总表

| 功能码 | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 | 11 | 12 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `0xF1` | C5 | addr | F1 | dir | accel | spd[31:24] | spd[23:16] | spd[15:8] | spd[7:0] | SUM | 5C | — | — |
| `0xF2` | C5 | addr | F2 | dir | accel | spd[15:8] | spd[7:0] | pos[31:24] | pos[23:16] | pos[15:8] | pos[7:0] | SUM | 5C |
| `0xFA` | C5 | addr | FA | state | SUM | 5C | — | — | — | — | — | — | — |
| `0xFB`/`0xFC` | C5 | addr | cmd | SUM | 5C | — | — | — | — | — | — | — | — |
| `0x30` 查询 | C5 | addr | 30 | SUM | 5C | — | — | — | — | — | — | — | — |
| `0x30` 应答 | C5 | addr | 30 | 结果 | flag | SUM | 5C | — | — | — | — | — | — |

### D 行号索引

| 功能 | 位置 |
| --- | --- |
| 类声明 | h:11 |
| 公有接口 | h:14-47 |
| 保护接口 | h:49-51 |
| 字段区 | h:53-67 |
| inline getter | h:69-72 |
| 常量 | cpp:13-18 |
| `Init_Speed_Mode` | cpp:20-29 |
| `Init_Absolute_Position_Mode` | cpp:31-43 |
| `Set_Target_Omega` | cpp:45-78 |
| `Set_Target_Position` | cpp:80-121 |
| `Send_Simple_Command` | cpp:123-140 |
| `Set_Status_ENABLE/DISABLE` | cpp:142-150 |
| `Clear_State` / `Brake` | cpp:152-160 |
| `Process_Position_Query` | cpp:162-173 |
| `CAN_RxCpltCallback` | cpp:175-198 |
| 速度帧 8+3 分帧 | cpp:76-77 |
| 位置帧 8+5 分帧 | cpp:119-120 |

### E 术语

| 术语 | 含义 |
| --- | --- |
| 电机轴 / 输出轴 | 减速箱两侧。速度接口对外用输出轴 rad/s，位置接口用电机轴计数 |
| 计数（count） | 编码器最小单位，51200/圈 |
| 8+3 / 8+5 | 一条逻辑帧拆成两条 CAN 帧的长度组合 |
| 无状态查询 | 每次调用只组一帧、发一帧，不记录在途/时间戳/超时 |
| 两拍状态机 | **历史实现**：提交查询一次调用、确认完成下一次调用；当前已删除 |
| 半帧 | 两帧命令只发出第一帧的异常状态 |
| best effort（尽力而为） | 发送失败或邮箱不足时丢弃，不重试、不回报 |
| 到达标志 | `0x30` 应答中的 Byte2 字节 |

### F 版本与来源

| 项 | 内容 |
| --- | --- |
| 模块引入 | 仓库历史 commit `ce666e7`（Init） |
| 绝对位置指令 | commit `6740620`（feat: add PD42S1 absolute position command） |
| 当前精简版 | 工作区未提交修改（h 74 行 / cpp 198 行，`git status` 显示均为 `M`） |
| 仓库旧文档 | `.doc/PD42S1_接入示例与静态核对.md`（已在工作区删除，可从 `HEAD` 取回，含 FDCAN 版协议核对） |
| 手册依据 | PD42S1 用户手册 V1.2：§4.3.2、§4.3.17、§4.4.2、§4.4.3、§4.4.11、§4.4.12、§4.4.13（本次已逐条核对） |
| 构建与格式 | 2026-11-15，`scripts/build.ps1` Debug 构建 exit 0，FLASH 32400 B / RAM 28432 B；clang-format 校验通过；未上机 |

---

> 本文所有结论均来自只读代码阅读、手册 V1.2 指定章节核对、HAL 源码核对与独立脚本计算。本次仅修改本文档，未修改任何工程源码；驱动已通过 Debug 构建与格式校验，但仍需上机验证后才能把"手册语义"与"实际运动"完全对齐。
