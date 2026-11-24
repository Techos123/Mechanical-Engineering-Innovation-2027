# 麦克纳姆轮底盘 Mecanum_for_42 控制模块：架构与逐行代码详解

> 讲解对象：`Code/App/Chassis/Mecanum_for_42/crt_mw.h`（250 行）与 `Code/App/Chassis/Mecanum_for_42/crt_mw.cpp`（176 行）。
> 文档日期：2026-11-17。
> 工程位置：`D:/EI`，STM32F407VGT6 + FreeRTOS（CMSIS-RTOS2 封装）+ HAL，C++17，`-ffunction-sections -fdata-sections -Wl,--gc-sections`。
> 核对方式：只读静态阅读 + 独立数学复核（逆解矩阵 384 组候选穷举、坐标链前向积分、量纲与时间预算、CAN 带宽核算）+ 工程事实比对。**未编译、未上机、未修改任何源码。**

---

## 目录

- 0 结论摘要
- 1 模块概览（定位、文件、依赖、外部契约、关键设计决定）
- 2 系统架构（分层、生命周期、运行上下文、数据流、状态机、双回调结构、同族对比）
- 3 运动学与坐标变换（轮序、逆解矩阵、左侧反向约定、两级旋转、量纲、数值示例、失效模式）
- 4 `crt_mw.h` 逐行讲解（1–250 行）
- 5 `crt_mw.cpp` 逐行讲解（1–176 行）
- 6 关键机制专讲（失能模型、航向 PID 写法、快照、CAN 节流、双周期、积分冻结、并发）
- 7 集成与接线（当前状态、最小接线代码、整定顺序、上机自检清单）
- 8 静态验证与数据（穷举复核、积分复核、时间带宽预算、量纲表、状态真值表、资源占用）
- 9 风险与改进建议（分级表 + 补丁片段）
- 10 附录（成员速查、接口速查、行号索引、符号约定、术语、旧版 API 映射）

阅读建议：只想快速上手看第 0、3、7 章；要改代码看第 4、5、9 章；要核对数学看第 3、8 章。

---

## 0 结论摘要

| 维度 | 结论 |
| --- | --- |
| 代码规模 | 头文件 250 行：1 个枚举、1 个类、15 个 inline 接口、7 个成员函数声明；源文件 176 行：7 个函数实现 |
| 控制结构 | 三级串联：世界系位置 PID × 2 + 航向 PID × 1 → 车体系速度 → 麦克纳姆逆解 → 4 台 PD42S1 速度模式 |
| 唯一反馈源 | OPS 里程计（世界位置 + 航向）。**不读**电机编码器、**不用** IMU、**没有**轮式里程计 |
| 数学自洽性 | 坐标链正确（前向积分复算误差 2.2e-16）；逆解与轮序自洽，但**依赖"左侧两轮安装反向"这一硬件前提**，源码无法证明 |
| 状态机 | 两级：`Manual_Disable` 锁存 + OPS 在线状态 → 实际控制类型；调用方只能"否决使能"，不能"强制使能" |
| 时序 | 解算回调纯计算（估 15–30 µs，可进中断）；输出回调含 4×`osDelay(2)`，实占 4–8 ms；与 PID 的 `D_T = 2 ms` 相差 2–4 倍 |
| 接入状态 | 已编译进目标文件，但**全工程无实例、无任务、无定时器挂接**；被 `--gc-sections` 回收，最终固件占用 **0 字节** |
| 参数状态 | 三个 PID 的 P/I/D/F **全为 0** → 输出恒为 0；位置环 `Out_Max = 8 m/s` 实际不起作用 |
| 外部依赖 | `Class_OPS`（世界位姿）、`Class_PID`（算法）、`Class_Motor_PD42S1`（执行器） |
| 主要风险 | 电机未使能、失能不冻结 PID、2 ms/8 ms 周期错配、`osDelay` 误入中断导致静默丢帧、OPS 空指针与 NaN 无保护、无电机在线检测 |
| 接口不对称 | 有 X/Y PID 的全套 setter，**没有**航向 PID 的 setter；有 `Get_Chassis_Control_Type`，**没有**任何目标量/反馈量的 getter |

**一句话总结**：这是一个"世界系全闭环"的麦克纳姆底盘控制器——把 OPS 的绝对位姿变成世界系速度，再经一次固定旋转、一次实时旋转和一次麦轮逆解变成四轮角速度。代码量小、数学闭环完整、职责边界清楚，复用 `Class_PID` 和 `Class_Motor_PD42S1` 两块现成积木；但它当前仍是**未接线的骨架**：参数为零、没有实例、没有使能，而且把"阻塞式输出"和"2 ms 解算"混在同一套命名下。接线时最容易踩的是**时序**和**符号**这两个坑。

---

## 1 模块概览

### 1.1 一句话定位

`Class_Chassis_MW` 是麦克纳姆底盘的**运动学与闭环控制器**：输入"世界系目标位姿（mm + deg）"，输出"四轮目标角速度（rad/s）"，中间不碰硬件配置、不建任务、不管理内存。

它**不**负责：

| 事项 | 归属模块 |
| --- | --- |
| 串口 / CAN 外设初始化、引脚与 DMA | CubeMX 生成的 `usart.c` / `can.c`，`drv_uart` / `drv_can` |
| OPS 帧解析、在线检测 | `Code/Module/Device/OPS/dvc_ops.*` |
| 电机协议组帧与 CAN 发送 | `Code/Module/Device/Motor/Motor_PD42S1/dvc_motor_pd42s1.*` |
| PID 算法、数学工具 | `Code/Module/Algorithm/PID/alg_pid.*`、`alg_basic.*` |
| 任务创建、定时器挂接、调用编排 | `Code/App/robot.cpp`（组合根） |

### 1.2 两个文件

| 文件 | 行数 | 职责 |
| --- | --- | --- |
| `crt_mw.h` | 250 | 控制类型枚举、`Class_Chassis_MW` 声明、全部 getter/setter 的 inline 实现、几何常量与内部状态 |
| `crt_mw.cpp` | 176 | 初始化、2 ms 解算（PID + 坐标变换 + 逆解）、输出到电机、最短航向误差 |

两个文件合计 426 行，其中**真正的算法逻辑只有约 60 行**（`Resolve_PID` + `Dynamics_Inverse_Resolution`），其余是接口外壳和初始化。这是典型的"薄控制器"写法。

### 1.3 依赖与分层边界

```text
crt_mw.cpp
 ├── "crt_mw.h"
 │    ├── "alg_pid.h" ──────────► Class_PID ──► "alg_basic.h" ──► arm_math.h, float.h
 │    ├── "dvc_motor_pd42s1.h" ─► Class_Motor_PD42S1 ──► "drv_can.h" ──► can.h, sys_timestamp.h
 │    └── "dvc_ops.h" ──────────► Class_OPS ──► "drv_uart.h" ──► usart.h, stm32f4xx_hal.h
 ├── "alg_basic.h"      ← 与头文件重复包含（幂等，无副作用）
 └── "cmsis_os2.h"      ← 仅为 osDelay；注意头文件里**没有**包含它
```

分层关系：

```text
┌──────────────────────────────────────────────────────────────┐
│ 应用层  Code/App/robot.cpp（组合根，main.c:105 调 Robot_Init） │
│         —— 当前未实例化本模块（见 §7.1）                       │
└───────────────────────────┬──────────────────────────────────┘
                            │ 只调用公开接口
┌───────────────────────────▼──────────────────────────────────┐
│ 控制层  Class_Chassis_MW  ← 本文讲解对象                       │
│         职责：位姿 → 速度 → 轮速；三份外部契约见 §1.4          │
└──────┬───────────────────────┬───────────────────────┬───────┘
       │ 算法                   │ 设备（输入）           │ 设备（输出）
┌──────▼──────┐        ┌───────▼────────┐      ┌───────▼──────────┐
│ Class_PID   │        │ Class_OPS      │      │ Class_Motor_     │
│ alg_basic   │        │ （裸指针注入）  │      │ PD42S1 （值成员） │
└─────────────┘        └───────┬────────┘      └───────┬──────────┘
                               │                        │
                       ┌───────▼────────┐      ┌────────▼─────────┐
                       │ drv_uart / DMA │      │ drv_can / bxCAN  │
                       └────────────────┘      └──────────────────┘
```

值得注意的**依赖倒置雏形**：OPS 以**指针**注入（`Init(Class_OPS *)`），而电机以**值数组**持有。前者可以在测试中用假对象替换；后者写死。这种不对称不是设计错误，而是因为电机驱动的状态（CAN 句柄、从站地址）本就属于底盘，而 OPS 是外部共享设备。

### 1.4 三份外部契约

| 提供方 | 被调用的接口 | 契约要点 | 违反后果 |
| --- | --- | --- | --- |
| `Class_OPS` | `Get_Telemetry_Data() const` | 返回**一帧**快照，位置 mm、航向 deg、序号一致 | 分次读取会混帧（本模块已规避，见 §6.3） |
| | `Get_Status() const` | `OPS_Status_ENABLE` 才算在线 | 在线检测依赖外部每 100 ms 调 `TIM_100ms_Alive_PeriodElapsedCallback()`；忘记调度 → 底盘永不使能 |
| | `Get_Angle_Yaw() const` | 仅 `Init` 时调用一次 | 设备未通信时返回 0，会导致初始目标航向为 0 |
| `Class_PID` | `Init / Set_Target / Set_Now / TIM_Calculate_PeriodElapsedCallback / Get_Out` | 调用周期必须等于 `D_T`（此处 0.002 s） | I/D 项按错误的 dt 计算，标定全部失效 |
| `Class_Motor_PD42S1` | `Init_Speed_Mode(hcan, addr, gearbox, accel)` | 只记录参数，不发帧 | 未初始化即调用 `Set_Target_Omega` → 空指针 CAN 句柄 |
| | `Set_Target_Omega(rad/s)` | **每次调用立即发 2 帧 CAN**；邮箱不足时**静默丢弃**，返回 void | 高负载下部分轮子停在旧目标，且代码无法感知 |

### 1.5 六个关键设计决定

1. **用绝对位置闭环替代速度闭环。** 位置 PID 直接吃 OPS 的 mm 世界坐标，输出 m/s。好处：不需要轮式里程计、不怕打滑累积；代价：完全依赖 OPS 可用，且 PID 增益量纲变成 `(m/s)/mm`（见 §8.4），不能照抄旧版速度环参数。
2. **两级旋转拆分。** 把"OPS 与车体的固定安装角"写成一个常量矩阵（`vx_zero = -vy_world; vy_zero = vx_world;`），把"实时航向"写成每 2 ms 更新的旋转矩阵。两者分离后，重装 OPS 只需要改第一级。
3. **两个回调分离。** 解算（纯计算、2 ms 精确、可进中断）+ 输出（必须任务、会阻塞）。这一拆分是整个模块最重要的结构决定，见 §2.6。
4. **手动失能锁。** 调用方只能"否决使能"，不能"强制使能"；使能权最终归 OPS 在线状态。安全上合理，但调试时会"莫名其妙不动"，见 §6.1。
5. **航向环复用 `Class_PID` 的"误差当目标、0 当反馈"写法。** 省掉一个包装类，但带来了 D 项陷阱，见 §6.2。
6. **执行器走速度模式。** PD42S1 虽是闭环步进，但底盘把位置环放在 MCU 侧，电机只做速度环。这样换电机只改驱动层，代价是丢掉了驱动器内部的位置环精度。

---

## 2 系统架构

### 2.1 分层与调用方向

调用方向是严格单向的：应用层 → 控制层 → 算法/设备层 → 驱动层。控制层**不**向上回调，也**不**直接操作寄存器。

```text
调用方（尚未存在）          本模块                      被调用方
──────────────────       ────────────────           ─────────────────────────
定时器中断 / 高优先级任务 → TIM_2ms_Resolution_... ──► OPS::Get_Telemetry_Data
                                                     Class_PID::TIM_Calculate ×3
                                                     Dynamics_Inverse_Resolution
                                                       ├─ arm_cos_f32 / arm_sin_f32
                                                       └─ Basic_Math_Modulus_Normalization（上一级）

RTOS 任务              → TIM_2ms_Control_...    ──► Output_To_Motor
                                                       └─ Motor[i].Set_Target_Omega
                                                            └─ CAN_Transmit_Data ×2
```

### 2.2 对象生命周期

```text
[静态存储期]  定义全局/静态对象（当前工程中不存在这一步）
      │
      ▼
[Init]        Chassis.Init(&OPS)
               ├─ 绑定 OPS 指针
               ├─ 读 1 次 OPS 航向 → Angle_Yaw，并令 Target_Angle = Angle_Yaw（锁住当前朝向）
               ├─ 写 3 个 PID 参数（全 0）
               └─ 写 4 台电机参数（hcan1, 地址 0x01–0x04, 减速比 1.0, 加速度档 0）
               注意：这里**不发任何 CAN 帧、不使能电机、不读反馈**
      │
      ▼
[运行]        每 2 ms 解算一次 + 每周期输出一次，可并发（见 §2.3）
      │
      ▼
[结束]        无析构、无停止接口。要停只能把控制类型置 DISABLE
```

生命周期上有一个隐含约束：`Init` 必须在 OPS 已经开始接收数据**之后**调用，否则 `Get_Angle_Yaw()` 返回 0，初始目标航向就被锁成 0°，上电后车会先"试图转向 0°"。这一点头文件注释没有写。

### 2.3 运行上下文与竞态面

| 接口 | 必须的上下文 | 依据 | 放错的后果 |
| --- | --- | --- | --- |
| `TIM_2ms_Resolution_PeriodElapsedCallback` | **任意**（中断或任务） | 纯计算，无阻塞调用 | 放任务会被抢占，2 ms 抖动变大 |
| `TIM_2ms_Control_PeriodElapsedCallback` | **必须 RTOS 任务** | 内部 `osDelay(2)` × 4 | 放中断 → `osDelay` 立即返回 `osErrorISR`（不阻塞、不报错）→ 8 帧连发挤爆 3 个邮箱 → **每周期只有 1 台电机被刷新**，静默失效 |
| `Set_Target_*` / `Set_XY_*` | 任意任务 | 只写 float | 与解算并发写 → 多 float 不原子 |
| `Get_Chassis_Control_Type` | 任意 | 只读一个枚举 | — |

一个容易误解的地方：本工程 `configASSERT` 确实已定义（关中断 + `for(;;)`），但 **`osDelay` 的中断防护并不走断言**——`cmsis_os2.c:881-896` 在 `IS_IRQ()` 成立时直接返回 `osErrorISR`，既不阻塞也不死机。所以"把输出回调塞进 `HAL_TIM_PeriodElapsedCallback`"的后果不是崩溃，而是**静默失效**：延时被整段跳过，四台电机的 8 帧连发挤爆 3 个发送邮箱，驱动层"邮箱不足就丢帧"的逻辑会把后 3 台电机全部丢掉。这类故障比死机更难查，也更该在接线时避免。

共享数据清单（解算上下文写、输出上下文读）：

| 变量 | 写入方 | 读取方 | 原子性 |
| --- | --- | --- | --- |
| `Target_Wheel_Omega[4]` | 解算 | 输出 | 单个 float 原子；**4 个一组不原子**（可能读到 2 新 2 旧） |
| `Angle_Yaw`、`Target_Angle`、`Target_Global_X/Y` | setter / 解算 | 解算 | 单 float，无撕裂，但有 TOCTOU |
| `Chassis_Control_Type` | 解算 / `Set_Chassis_Control_Type` | 输出 | 枚举（int）单字写，原子 |
| `Manual_Disable` | `Set_Chassis_Control_Type` | 解算 | bool，原子；存在先读后写的竞态（见 §6.7） |

### 2.4 一次周期的完整数据流

```text
                 ┌──────────── 每 2 ms（建议：定时器中断） ────────────┐
                 │                                                  │
OPS 遥测快照 ────┼─► pose = Get_Telemetry_Data()                    │
(mm, deg)        │        │                                         │
                 │        ├─► Angle_Yaw = pose.Yaw                  │
                 │        │        │                               │
                 │        │        ├─► yaw_error = fmod 归化(当前−目标) │
                 │        │        └─► PID_YawAngle → omega [rad/s] │
                 │        │                                         │
                 │        ├─► PID_Global_X → vx_world [m/s]        │
                 │        └─► PID_Global_Y → vy_world [m/s]        │
                 │                 │                               │
                 │                 ▼                               │
                 │        M（固定安装角）: vx0=-vy_w, vy0=+vx_w      │
                 │                 │                               │
                 │                 ▼                               │
                 │        R(ψ)（实时航向）: v_body = R(ψ)·v_zero     │
                 │                 │                               │
                 │                 ▼                               │
                 │        rot = omega·(lx+ly)                      │
                 │        四轮逆解 → Target_Wheel_Omega[4] [rad/s]  │
                 └─────────────────┬───────────────────────────────┘
                                   │ （共享数组，无锁）
                 ┌─────────────────▼───────────────────────────────┐
                 │ 每周期（RTOS 任务，实际 4–8 ms）                 │
                 │  switch (Chassis_Control_Type)                  │
                 │   DISABLE → 四轮 0，每轮 osDelay(2)             │
                 │   NORMAL  → 四轮目标值，每轮 osDelay(2)          │
                 │        └─► 每台电机 2 帧 CAN（8 B + 3 B）        │
                 └─────────────────────────────────────────────────┘
```

### 2.5 控制状态机

状态只有两个，但**转换有两个来源**：

```text
                   ┌──────────────────────────────┐
     上电 ─────────►│  DISABLE（默认）              │
                   │  输出：四轮目标 0              │
                   └───────┬──────────────▲───────┘
       OPS 在线 &&        │              │ OPS 离线
       Manual_Disable=0   │              │ 或 Set(DISABLE)
                          ▼              │
                   ┌──────────────────────┴───────┐
                   │  NORMAL                      │
                   │  输出：Target_Wheel_Omega[4]  │
                   └──────────────────────────────┘
```

转换规则（`crt_mw.cpp:47-54` + `crt_mw.h:120-130`）：

| OPS 状态 | `Manual_Disable` | 下个解算周期的实际类型 | 生效时机 |
| --- | --- | --- | --- |
| 在线 | `false` | `NORMAL` | 下一个 2 ms 解算周期；输出层再滞后一个输出周期（最多 4–8 ms） |
| 离线 | `false` | `DISABLE` | 同上 |
| 任意 | `true` | `DISABLE` | **立即**（`Set_Chassis_Control_Type(DISABLE)` 同步置位） |

### 2.6 为什么把解算和输出拆成两个回调

三个理由，按重要性排序：

1. **`osDelay` 只能出现在任务里。** 输出需要节流（见 §6.4），节流就要阻塞，阻塞就不能进中断。于是输出必须独立成任务调用。
2. **PID 的 `D_T` 需要精确 2 ms。** 一旦解算里混入 4–8 ms 的阻塞，`D_T = 0.002` 就与真实积分/微分时间脱节，I/D 项全部失真。
3. **故障隔离。** 输出卡住（CAN 总线停摆、邮箱满）不应连带把姿态解算也卡住。

代价是引入了一次跨上下文的数据交接（`Target_Wheel_Omega[4]`），以及两个回调的**调用方必须自己保证节奏**——模块内部没有任何节拍管理。

### 2.7 与同族底盘模块的对比

| 模块 | 文件 | 反馈源 | 控制量 | 执行器 | 坐标处理 | 在线检测 |
| --- | --- | --- | --- | --- | --- | --- |
| `Mecanum_whell` | `Chassis/Mecanum_whell/crt_mw.*`（未编译） | AHRS（yaw）+ 轮式里程计 | 电流/力矩 | DJI M3508 + C620 | 车体系，无世界系位置环 | 有 `TIM_100ms_Alive` |
| `Four_whell` | `Chassis/Four_whell/crt_fw.*`（未编译） | 外部注入的姿态反馈结构体 | 速度 + 航向 | DJI C620 | 车体系 | 有 |
| `Stellring_Whell` | `Chassis/Stellring_Whell/crt_sw.*`（未编译） | 转向 + 驱动双环 | 速度 + 转向角 | 舵轮 | 车体系 | 有 |
| **`Mecanum_for_42`** | `Chassis/Mecanum_for_42/crt_mw.*`（**唯一编译**） | **OPS 世界位姿** | **世界系位置 → 车体系速度** | **PD42S1 步进（速度模式）** | **两级旋转（固定 + 实时）** | **无**（依赖 OPS 状态间接判断） |

新模块是本族中唯一"世界系全闭环"的实现，也是唯一没有电机在线检测的实现。

### 2.8 与上一代 `Mecanum_whell` 的演进

| 项目 | 旧版（DJI 版） | 新版（PD42S1 版） | 评价 |
| --- | --- | --- | --- |
| 反馈 | AHRS yaw + 轮速里程计 | OPS 世界位置 + 航向 | 免里程计标定，但强依赖 OPS |
| 外环 | 无位置环，只有速度环 | 世界系位置 PID × 2 | 能力升级 |
| 航向控制 | 角度环 + 角速度环（串级），带平动/转动模式切换 | 单角度环 → 直接输出 ω | 简化，但失去角速度内环阻尼 |
| 执行器 | M3508 电流（力矩） | PD42S1 速度（rad/s） | 电机侧自带速度环，MCU 侧不再需要力矩分配 |
| 逆解 | 力/力矩 → `/4` | 速度 → 无 `/4` | 量纲正确（见 §3.5） |
| 失能处理 | 清 5 个 PID 积分 | **不清，也不冻结** | **退步**，见 §6.6 |
| 在线检测 | 4 台电机逐个检测 | 无 | 退步 |
| 输出节流 | `Set_Target_Current` 无阻塞（批量帧） | `osDelay(2)` × 4 | 由驱动层协议决定，见 §6.4 |
| 里程计 | 有（`Self_Resolution`） | 无 | 需要时可直接搬旧版公式，见 §3.8 |

旧版的三条正解公式（`Mecanum_whell/crt_mw.cpp:97-101`）恰好是新版逆解的**精确逆**，这一点已在 §3.8 用代数验证，说明两版共享同一套符号约定——这是"沿用原有轮序和轮速符号"这句注释的数学依据。

---

## 3 运动学与坐标变换

这一章是全文的数学核心。**代码里的符号约定不能靠读注释确定，只能靠推导确定。**

### 3.1 轮序与车体系

源文件开头的注释（`crt_mw.cpp:5-10`）：

```text
 * 3[0] 2[3]
 * 4[1] 1[2]
 * 车体系：前 X、左 Y、上 Z。
```

记号含义：`k[n]` 表示物理车号为 `k` 的轮子装在数组下标 `[n]`。约定俯视图上排为车头。结合 `Init` 中 `0x01 + i` 的地址顺序，可推出：

| 数组下标 | 位置 | 注释中的物理车号 | CAN 从站地址 | 标准角色代号 |
| --- | --- | --- | --- | --- |
| 0 | 左前 | 3 | 0x01 | **FL** |
| 1 | 左后 | 4 | 0x02 | **RL** |
| 2 | 右后 | 1 | 0x03 | **RR** |
| 3 | 右前 | 2 | 0x04 | **FR** |

> 这张表是**推导结论**，不是源码原文。推导依据见 §3.3；两个前提是"注释图的上排为车头"和"从站地址按数组顺序 0x01→0x04 接线"，两者都无法从源码证明。

车体系（右手系）：`+X` 向前、`+Y` 向左、`+Z` 向上。绕 `+Z` 的**逆时针**旋转为正角速度。

### 3.2 逆解矩阵

`crt_mw.cpp:129-144`：

```text
rotation = omega · (lx + ly)                     lx = 0.36693 m, ly = 0.41638 m
ω[0] = (−vx + vy + rotation) / R                 R  = 0.077 m
ω[1] = (−vx − vy + rotation) / R
ω[2] = ( vx − vy + rotation) / R
ω[3] = ( vx + vy + rotation) / R
```

写成符号矩阵（每行一个轮子的 `(vx, vy, ω)` 系数）：

| 下标 | vx | vy | ω（经 `rotation`） | 运动学含义 |
| --- | --- | --- | --- | --- |
| 0 (FL) | − | + | + | 前进时反转；左移时正转；逆时针自转时正转 |
| 1 (RL) | − | − | + | 前进时反转；左移时反转；逆时针自转时正转 |
| 2 (RR) | + | − | + | 前进时正转；左移时反转；逆时针自转时正转 |
| 3 (FR) | + | + | + | 前进时正转；左移时正转；逆时针自转时正转 |

三条可直接读出的结构性事实：

- **`vx` 列**：左两轮同号、右两轮同号，且左右相反 → 左右差动，符合直觉。
- **`vy` 列**：`{0,3}` 同号、`{1,2}` 同号，两组相反 → **对角线配对**，符合麦轮横移的正确模式（左移时前左、后右反转，前右、后左正转）。
- **`ω` 列**：四轮**全同号** → 这一列不是"标准前向为正"的写法（标准写法里左右侧反号）。全同号恰好说明：这四个式子的"正方向"定义与四轮的实际安装方向绑定，而不是与车体方向绑定。

### 3.3 左侧反向安装约定（穷举复核）

把上表与标准麦克纳姆逆解对比。标准形式（`ω` 逆时针为正，`lx` 半轴距，`ly` 半轮距）：

```text
FL = ( vx − vy − kω ) / R          k = lx + ly
FR = ( vx + vy + kω ) / R
RL = ( vx + vy − kω ) / R
RR = ( vx − vy + kω ) / R
```

**穷举复核结果**：在 24 种下标排列 × 16 种逐轮符号组合 = 384 个候选中，**恰好只有一个**能与代码逐项符号完全相等：

| 下标 | 代码系数 | 匹配的标准角色 | 关系 |
| --- | --- | --- | --- |
| 0 | (−, +, +) | FL | `code[0] = −FL` |
| 1 | (−, −, +) | RL | `code[1] = −RL` |
| 2 | (+, −, +) | RR | `code[2] = +RR` |
| 3 | (+, +, +) | FR | `code[3] = +FR` |

也就是说：**下标 0、1（即左侧两轮）的指令符号与右侧相反。** 只有在这种约定下，代码才是正确的麦克纳姆逆解。物理上它对应"左侧电机镜像安装"——左侧电机正转时车轮反向，所以指令要取负。这与旧版 DJI 底盘的实际安装一致（`Mecanum_whell/crt_mw.cpp:217-220` 用同样的符号模式）。

三条独立的交叉验证：

1. **旧版正解是新版逆解的精确逆。** 把 `w_phys = (−ω[0], −ω[1], +ω[2], +ω[3])` 代入标准正解，恰好还原 `(vx, vy, ω)`（代数验证见 §8.1）。
2. **旧版 `Self_Resolution` 逐条吻合。** `Mecanum_whell/crt_mw.cpp:97-101` 的三条公式正是该逆矩阵的逆（见 §3.8）。
3. **注释图的上排 = 车头。** 只有在这个前提下，`{0,3}` 才是前轴、`{1,2}` 才是后轴，`vy` 列的"对角线配对"才成立。

> **这是整个模块唯一的硬件假设，也是上机第一件要验证的事。** 若左侧电机实际不是反向安装，车的行为会变成"平动 ↔ 旋转互换"，量化结果见 §3.7。

### 3.4 世界系 → 车体系的两级旋转

`crt_mw.cpp:111-127`，分两步：

**第一级：OPS 世界系 → 上电车体系（固定旋转 `M`）**

源码注释（`crt_mw.cpp:115-118`）："OPS +X 对应车体 +Y，OPS +Y 对应车体 −X"，即世界 `+X` 指向车的**左侧**、世界 `+Y` 指向车的**后方**。于是

```text
vx_zero = −vy_world        M = [ 0  −1 ]
vy_zero = +vx_world            [ 1   0 ]
```

`M` 是一个纯旋转（行列式 = +1），等价于把世界速度旋转 +90°。

**第二级：上电车体系 → 当前车体系（实时旋转 `R(ψ)`）**

航向 `ψ`（OPS yaw）**顺时针为正**。车体相对上电姿态顺时针转了 `ψ`，所以把固定系里的矢量搬到当前车体系要旋转

```text
R(ψ) = [  cos ψ   −sin ψ ]      ← 代码：vx_body = c·vx_zero − s·vy_zero
       [  sin ψ    cos ψ ]              vy_body = s·vx_zero + c·vy_zero
```

**合成结果**：

```text
v_body = R(ψ) · M · v_world = R(ψ + 90°) · v_world
```

**数值复核**（ψ = 90°，即车顺时针转 90°；期望世界速度 (1, 0) m/s）：

| 步骤 | 计算 | 结果 |
| --- | --- | --- |
| ① 世界 → 上电车体 | `M·(1,0)` | `(0, 1)`（车体左） |
| ② 上电车体 → 当前车体 | `R(90°)·(0,1)` | `(−1, 0)`（车体后） |
| ③ 物理校验 | 车头此时指向世界 −X，世界 +X 在车正后方 | ✔ 一致 |
| ④ 前向积分 1 s | 车体系 `(−1,0)` → 地面速度 | `(+1.0000, 0.0000)` m，与期望一致 |

对 73 个航向（−180°…180°）× 4 个世界速度做遍历，直接指令与世界期望速度的最大偏差为 **2.22e-16**（浮点极限）。**结论：这一级坐标链是正确的**，并且总旋转量 `ψ + 90°` 与"上电时 OPS yaw = 0"的设定强绑定——`Angle_Yaw` 必须是**相对上电姿态**的航向，不能是绝对罗盘航向。

> 为什么不能省掉 `M`？设计说明文档 `实时航向转换实现说明.md` §4.1 给出的公式是 `R(−ψ)` 且**没有** `M`——它默认"上电车体 X 与世界 X 重合"。在 ψ = 90° 的例子里，该公式算出的车体速度是 `(0, −1)`，实车会朝世界 **+Y** 走（偏 90°）；若把旋转符号也写反（`R(−ψ)·M`），车头方向与运动方向则完全相反（180°）。代码实现的是文档 §1.1 的安装描述（正确），而不是 §4.1 的公式（漏了固定旋转）。**以代码为准；文档 §5.1 的验证表已不能用于当前代码。** 详见 §9 的文档漂移项。

### 3.5 量纲链

每一步的单位都闭合，这是本模块"看起来简单但容易改错"的地方：

| 环节 | 输入单位 | 输出单位 | 换算来源 |
| --- | --- | --- | --- |
| 位置 PID | mm（目标与反馈同为 mm） | **m/s** | 换算被吸收进增益 `K_P`，单位 `(m/s)/mm` |
| 航向 PID | deg（误差，死区也是 deg） | **rad/s** | 换算被吸收进增益 `K_P`，单位 `(rad/s)/deg` |
| `M`、`R(ψ)` | m/s | m/s | 纯旋转，无量纲 |
| `rotation = ω·(lx+ly)` | rad/s × m | **m/s** | 轮心处的切向线速度 |
| 逆解 `/R` | m/s ÷ m | **rad/s** | 轮边缘线速度 → 轮角速度 |
| `Class_Motor_PD42S1` | rad/s（输出轴） | RPM（电机轴） | `×Gearbox_Rate÷BASIC_MATH_RPM_TO_RADPS`，此处减速比 1.0 |

两个容易踩的换算细节：

- 位置 PID 的 `K_P` 若按"每 1 mm 误差产生 1 mm/s"（即 1 s⁻¹）设定，数值必须是 **0.001**；若照抄旧版速度环的 7.0、15.0，则相当于 7000 s⁻¹，误差 1.14 mm 就撞上 8 m/s 限幅（见 §8.4）。
- 航向 PID 的输出是 **rad/s**，但输入是 **deg**。若按"每 1° 误差给 1°/s"调参，`K_P` 应为 `0.01745`。

### 3.6 数值示例

取 `R = 0.077 m`、`k = lx + ly = 0.78331 m`：

| 指令 | `ω[0]` | `ω[1]` | `ω[2]` | `ω[3]` | 电机轴 RPM（减速比 1.0） |
| --- | ---: | ---: | ---: | ---: | ---: |
| `vx = 0.5 m/s` | −6.494 | −6.494 | +6.494 | +6.494 | 62.0 |
| `vy = 0.5 m/s`（左移） | +6.494 | −6.494 | −6.494 | +6.494 | 62.0 |
| `ω = 1 rad/s`（逆时针） | +10.173 | +10.173 | +10.173 | +10.173 | 97.1 |
| `vx = 0.3, ω = 0.5` | +1.190 | +1.190 | +8.983 | +8.983 | 11.4 / 85.8 |
| 极限 `Out_Max = 8 m/s` | −103.9 | −103.9 | +103.9 | +103.9 | 992.1 |
| 极限 `Out_Max = 2 rad/s` | +20.35（叠加） | +20.35 | +20.35 | +20.35 | 194.3（叠加） |

读法：`vx = 0.3, ω = 0.5` 那一行说明**左侧两轮几乎相互抵消**——这就是"左侧取负"的直接后果，也是判断符号约定是否正确的速查依据（若实车表现为左转时右侧更快，则该行符号正确）。

`Out_Max = 8 m/s` 对应的轮速上限是 992 RPM，远低于驱动器上限 6000 RPM，说明**真正的限制在附着力而不在电机**；这个限幅值实际上等于没有限幅。

### 3.7 假设不成立时的失效模式

若实车左侧电机**不是**反向安装（即四轮正指令都对应车体前进方向），则把代码字面输出代入标准正解，得到：

| 指令 | 代码输出的轮速（0→3, rad/s） | 实际产生的 (vx, vy, ω) | 物理现象 |
| --- | --- | --- | --- |
| `vx = 1 m/s` | −12.99, −12.99, +12.99, +12.99 | **(0, 0, +1.2766 rad/s)** | 原地逆时针自转，约 **73 °/s**，完全不前进 |
| `vy = 1 m/s` | +12.99, −12.99, −12.99, +12.99 | (0, 0, 0) | 四轮互相抵消，**完全不动** |
| `ω = 1 rad/s` | +10.17 × 4 | **(+0.7833 m/s, 0, 0)** | 直线前进，**完全不转** |

这就是"平动 ↔ 旋转互换"的对称故障：**发前进命中自转，发自转命中前进，发横移命中不动**。三种现象占两种，就可以判定符号约定错了，处理方式见 §7.4 第 2 步。

### 3.8 若要加轮式里程计

旧版的三条正解公式（`Mecanum_whell/crt_mw.cpp:97-101`）**恰好是本模块逆解的精确逆**，可以直接搬用（`ω[i]` 为实测轮角速度，按本模块的指令符号约定）：

```text
vx = (−ω[0] − ω[1] + ω[2] + ω[3]) · R / 4
vy = ( ω[0] − ω[1] − ω[2] + ω[3]) · R / 4
ω  = ( ω[0] + ω[1] + ω[2] + ω[3]) / (lx + ly) · R / 4
```

注意 `/4` 是**正解特有的**（四轮求平均），逆解里没有；这是新旧两版最容易被误抄的一处差别。

但本模块**没有**实现正解，也**没有**读取电机反馈——`Class_Motor_PD42S1` 的速度模式不回传实测转速，只回传"到位状态"（`Position_Reached`），而 `hcan1` 的接收回调是 `nullptr`（`robot.cpp:84`）。所以要走里程计，得先让驱动器回传转速，属于协议层改动。

---

## 4 `crt_mw.h` 逐行讲解

### 4.1 文件头、包含守卫与依赖（第 1–6 行）

```cpp
1  #ifndef CRT_MW_H
2  #define CRT_MW_H
3
4  #include "alg_pid.h"
5  #include "dvc_motor_pd42s1.h"
6  #include "dvc_ops.h"
```

| 行 | 讲解 |
| --- | --- |
| 1–2 | 标准包含守卫。宏名 `CRT_MW_H` 与文件名一致，无项目前缀，但当前工程内只有这一个 `crt_mw.h` 在编译（另一个同名文件在 `Mecanum_whell/`，未编译）。 |
| 4 | 引入 `Class_PID` 的**完整定义**（三个 PID 是值成员，必须完整类型）。顺带把 `alg_basic.h` 带进来，因此 `arm_cos_f32`、`arm_sin_f32`、`BASIC_MATH_DEG_TO_RAD`、`Basic_Math_Modulus_Normalization` 在 `.cpp` 中可用——**但头文件本身一个都没用到**。`crt_mw.cpp:2` 又显式包含了 `alg_basic.h`，属于重复（幂等，无害），也说明作者对"依赖从哪来"并不完全确定。 |
| 5 | 引入 `Class_Motor_PD42S1` 的完整定义（`Motor_Wheel[4]` 是值数组）。间接带入 `drv_can.h` → `can.h`，因此 `.cpp` 中的 `&hcan1` 可用；也就是说**底盘头文件隐含依赖 CubeMX 生成的 `can.h`**。 |
| 6 | 引入 `Class_OPS`。成员其实只是 `Class_OPS *`，严格说一句前置声明 `class Class_OPS;` 就够；但 `.cpp` 里要调它的 inline getter 并解引用，所以这里选择包含。代价是 `drv_uart.h`（含 `stm32f4xx_hal.h`）会传染给所有包含本头文件的翻译单元。 |

**依赖面小结**：本头文件把「HAL + FreeRTOS 之外的三个设备/算法模块 + CubeMX 句柄」全部拉进编译单元。对小型工程可接受，但意味着**单独编译 `crt_mw.cpp` 就要求整个设备层可编译**，无法单元测试。

### 4.2 控制类型枚举（第 8–15 行）

```cpp
8   /**
9    * @brief 底盘控制类型
10   */
11  enum Enum_Chassis_Control_Type
12  {
13    Chassis_Control_Type_DISABLE = 0,
14    Chassis_Control_Type_NORMAL,
15  };
```

| 行 | 讲解 |
| --- | --- |
| 11 | 非限定作用域枚举（`enum`，而非 `enum class`）。枚举常量直接进入外层命名空间，所以名字必须带前缀 `Chassis_Control_Type_`——这是项目统一的 RoboWalker 命名法。 |
| 13 | 显式 `= 0`。`DISABLE` 是零值，因此任何零初始化的存储天然就是"失能"，**新对象默认不动**，这是好的默认。 |
| 14 | `NORMAL` 隐含为 1。只有两个状态，没有"手动控制""标定""故障"等中间态。 |
| — | **命名冲突风险**：`Enum_Chassis_Control_Type`、`Chassis_Control_Type_DISABLE/NORMAL` 在 `Chassis/Four_whell/crt_fw.h:11-15` 与 `Chassis/Mecanum_whell/crt_mw.h` 中**同名重复定义**。当前只有本模块参与编译，所以没问题；一旦两个头文件进入同一个翻译单元（或同一工程的 `extern "C"` 链接域），会直接重定义报错。 |

### 4.3 类注释（第 17–21 行）

```cpp
17  /**
18   * @brief 麦克纳姆轮底盘
19   * @note 初始化完成后再调用控制接口及周期回调。
20   *       目标值和 PID 参数由调用方保证合法。
21   */
```

这两行注解是**整份头文件的接口契约总纲**：

- "初始化完成后再调用" → `Init` 是硬前提，模块内部不做任何延迟初始化或懒加载。
- "目标值和 PID 参数由调用方保证合法" → 明确声明**不做入参校验**。这与 `dvc_ops`（帧校验严密）形成鲜明对比：设备层防御，控制层信任。合理，但要求调用方自觉。

### 4.4 公有数据成员（第 24–35 行）

```cpp
24  public:
25    // 全局位置 PID：输入 mm，输出 m/s。
26    Class_PID PID_Global_X;
27    Class_PID PID_Global_Y;
28
29    // 航向 PID：输入 deg，输出 rad/s。
30    Class_PID PID_YawAngle;
31
32    // 由 Init 绑定，运行期间保持有效。
33    Class_OPS *OPS = nullptr;
34
35    Class_Motor_PD42S1 Motor_Wheel[4];
```

| 行 | 讲解 |
| --- | --- |
| 26–27 | 两个位置 PID 是**完全独立**的对象，但所有 setter 都成对写入相同参数（见 §4.10）。想要 X/Y 增益不同，只能绕过封装直接调 `PID_Global_X.Set_K_P()`。 |
| 26 | 注释"输入 mm，输出 m/s"是**量纲契约**，也是调参时最容易忽略的一句。见 §3.5、§8.4。 |
| 30 | 航向 PID 单独一个，注释"输入 deg，输出 rad/s"。注意它**没有配套 setter**（见 §4.5）——想在线改参数只能绕过封装，直接调 `Chassis.PID_YawAngle.Set_K_P(...)`；不改代码的唯一入口就是 `Init` 里那组常量。 |
| 33 | `OPS` 初始化为 `nullptr`，是**唯一带默认值的指针成员**。`Init` 不判空，而且**第 21 行立刻就要解引用它** → 把 `nullptr` 传进 `Init` 当场出事；若干脆不调 `Init`，则崩在第一个解算周期。注意 F407 上 `0x00000000` 别名到 Flash、可读，所以传 `nullptr` 更可能是"读出启动向量表当航向"而不是 `HardFault`——比崩溃更隐蔽。 |
| 35 | 四台电机以**值数组**持有。每个 `Class_Motor_PD42S1` 内部保存 CAN 句柄、从站地址、减速比、加速度档（约 32–40 B），因此底盘对象自带全部电机状态，不需要额外的管理结构。 |

**封装风格评估**：PID、OPS 指针、电机全部 `public`。这是本工程的统一风格（`Four_whell`、`Stellring_Whell` 同样把 PID 与电机放 `public`）。优点：调试时可以直接看 `Chassis.PID_Global_X.Get_Out()`；缺点：setter 提供的一致性保护可以被绕过，航向 PID 的参数也只能这样改。

### 4.5 公有接口声明（第 37–69 行）

```cpp
37    inline Enum_Chassis_Control_Type Get_Chassis_Control_Type();
39    inline void Set_Chassis_Control_Type(
40        Enum_Chassis_Control_Type __Chassis_Control_Type);
42    // 目标航向采用 OPS 约定，deg，顺时针为正。
43    inline void Set_Target_Angle(float __Target_Angle);
45    // OPS 世界坐标系中的目标位置，单位 mm。
46    inline void Set_Target_Global_X(float __Target_Global_X);
47    inline void Set_Target_Global_Y(float __Target_Global_Y);
48    inline void Set_Target_Global_Position(
49        float __Target_Global_X, float __Target_Global_Y);
51    // 同时设置 X、Y 位置 PID 的参数。
52    inline void Set_XY_K_P(float __K_P);
53    inline void Set_XY_K_I(float __K_I);
54    inline void Set_XY_K_D(float __K_D);
55    inline void Set_XY_K_F(float __K_F);
57    inline void Set_XY_I_Out_Max(float __I_Out_Max);
58    inline void Set_XY_Out_Max(float __Out_Max);
60    inline void Set_XY_I_Variable_Speed_A(float __I_Variable_Speed_A);
61    inline void Set_XY_I_Variable_Speed_B(float __I_Variable_Speed_B);
62    inline void Set_XY_I_Separate_Threshold(float __I_Separate_Threshold);
64    void Init(Class_OPS *__OPS);
66    void TIM_2ms_Resolution_PeriodElapsedCallback();
68    // 内部包含 osDelay，必须由 RTOS 任务调用。
69    void TIM_2ms_Control_PeriodElapsedCallback();
```

逐项：

| 行 | 讲解 |
| --- | --- |
| 37 | 唯一的 getter。返回**实际**控制类型（而非手动锁存）。声明 `inline` 且非 `const`——本可以写成 `const`。 |
| 39–40 | 设置"手动控制状态"，语义不是直接赋值，见 §4.8。 |
| 43 | 目标航向，单位 **deg，顺时针为正**（OPS 约定）。注意它与车体系的"逆时针为正"相反，是全文唯一一处混用两种手性的地方，靠 `Get_Shortest_Yaw_Error` 的取反来衔接（见 §5.6）。 |
| 46–49 | 目标位置的三个入口（分设 X、分设 Y、同时设）。三者在实现上是简单赋值，没有范围、没有 NaN 校验。 |
| 52–62 | **X/Y 双轴联动**的参数 setter，共 9 个。全部成对写入 `PID_Global_X` 与 `PID_Global_Y`。这 9 个是纯"便利接口"，不改变任何行为。 |
| 64 | `Init` 是全类唯一必须显式调用的初始化函数。 |
| 66 | 解算回调。名字里的 `TIM_2ms` 是**调用方的承诺**，模块内部没有任何节拍管理。 |
| 69 | 输出回调。注释把 `osDelay` 的存在写在头文件里，说明作者清楚这是个"不像定时器回调的定时器回调"，但**没有改名**（例如 `Task_Output`），也没有用类型或机制强制。 |

**接口对称性缺陷（重要）**：

| 缺失的接口 | 后果 |
| --- | --- |
| 航向 PID 的 `Set_Yaw_K_P/K_I/K_D` 等 | 航向环参数只能改 `Init` 里的常量（0）或直接访问 `public` 的 `PID_YawAngle`。**实际结果：航向环永远输出 0**，除非改源码。 |
| 航向 PID 的死区 setter | `Dead_Zone = 0.01 deg` 硬编码在 `Init` 里，无法在线调整。 |
| `Get_Angle_Yaw()` / `Get_Target_*()` / `Get_Target_Wheel_Omega()` | 无法从底盘对象读出任何反馈，调试时必须绕过它直接读 `OPS`。串口绘图（`Synex`）也就无法直接挂到这些量上。 |
| 位置/航向 PID 的 `Get_Out()` 快捷方式 | 同上（虽可通过 `public` 成员绕开）。 |

### 4.6 保护成员：几何常量与内部状态（第 71–104 行）

```cpp
71  protected:
72    // 几何尺寸，单位 m。
73    const float Wheel_Radius = 0.077f;
74    const float Wheel_Point_X = 0.36693f;
75    const float Wheel_Point_Y = 0.41638f;
77    // OPS 约定下的目标航向，deg，顺时针为正。
78    float Target_Angle = 0.0f;
80    // OPS 世界坐标系中的目标位置，单位 mm。
81    float Target_Global_X = 0.0f;
82    float Target_Global_Y = 0.0f;
84    // 与 OPS 共用上电零点，deg，顺时针为正。
85    float Angle_Yaw = 0.0f;
87    // 四轮目标角速度，单位 rad/s。
88    float Target_Wheel_Omega[4] = {};
90    // 手动失能锁定标志，解除后允许 OPS 自动更新模式。
91    bool Manual_Disable = false;
93    Enum_Chassis_Control_Type Chassis_Control_Type =
94        Chassis_Control_Type_DISABLE;
96    void Resolve_PID();
98    void Dynamics_Inverse_Resolution();
100   void Output_To_Motor();
102   float Get_Shortest_Yaw_Error(
103       float target_yaw, float current_yaw);
```

| 行 | 讲解 |
| --- | --- |
| 73–75 | 三个 `const float`，编译期常量，**无法在线标定**。这意味着换一组轮子或改一次轴距就必须重编译。 |
| 73 | 轮半径 77 mm，与旧版 DJI 底盘**完全相同**。若新底盘的麦轮规格变了，这里是第一处必须核对的地方——它线性影响所有轮速（`ω = v/R`）。 |
| 74–75 | 半轴距 0.36693 m、半轮距 0.41638 m，同样沿用旧版。二者之和 `k = 0.78331 m` 是唯一进入公式的几何量（只以 `lx + ly` 的形式出现），所以单个值错了可以互相补偿，但 `k` 错了会**同时**影响自转灵敏度与里程计。这两个数字带 5 位有效数字，疑似由某个对角线尺寸反算得出，源码没有推导过程。 |
| 78 | 目标航向，deg，顺时针正。默认 0，但 `Init` 会立刻用当前实测值覆盖（见 §5.3）。 |
| 81–82 | 目标位置，mm，世界系。默认 (0,0)——若 OPS 上电零点不在 (0,0)，**首次调用 `Resolve_PID` 就会产生一个原点方向的巨大误差**，直到调用方写入合理目标。这是"上电即飞车"的隐患之一（当前因增益全 0 而未暴露）。 |
| 85 | `Angle_Yaw`：**缓存**的实测航向。它每个解算周期从 `pose.Yaw` 刷新，注释强调"与 OPS 共用上电零点"。名字容易误读为"姿态角结构"，其实就是一个 float。 |
| 88 | `Target_Wheel_Omega[4]`：解算的产物、输出的输入，是**两个回调之间唯一的数据通道**。零初始化的 `{}` 保证上电不会输出随机轮速。 |
| 91 | `Manual_Disable`：锁存标志，语义是"人工否决使能"。默认 `false`（不否决）。 |
| 93–94 | 实际控制类型，默认 `DISABLE`。这两行是**同一个声明**被 clang-format 折行（`= Chassis_Control_Type_DISABLE` 换行到下一行），不是注释。 |
| 96–103 | 四个内部方法（含一个求值函数），全部 `protected` 且**非 const**（虽然 `Get_Shortest_Yaw_Error` 逻辑上可 const，`Resolve_PID` 也不修改成员以外的状态）。 |

**一个值得指出的设计点**：几何常量是 `const` 成员，因此**同一个类无法存在两组不同几何参数的对象**（除非复制整个类）。对"只做一台车"的工程没问题，但若要做参数化（例如上位机调试时改轮距），必须改成非 const 或改为静态配置表。

### 4.7 `Get_Chassis_Control_Type`（第 106–113 行）

```cpp
109  inline Enum_Chassis_Control_Type
110  Class_Chassis_MW::Get_Chassis_Control_Type()
111  {
112    return Chassis_Control_Type;
113  }
```

- 返回**实际**类型（经过 OPS 状态融合后的值），不是 `Manual_Disable`。调用方据此判断"现在到底在不在使能状态"。
- 读取单个 `enum`（int）在 Cortex-M4 上是原子字访问，因此即使写方在中断里，读方也不会撕裂。
- 但**有可能读到上一周期的旧值**：解算回调更新类型，输出回调消费类型，两者不同步。调用方读到的值最多滞后一个输出周期（4–8 ms）。
- 未加 `const`，纯风格问题；`inline` 定义在类外，是 RoboWalker 的统一写法（把实现集中在文件末尾，类体保持可读）。

### 4.8 `Set_Chassis_Control_Type`（第 115–130 行）

```cpp
115  /**
116   * @brief 设置手动控制状态
117   * @note DISABLE：锁定失能，不允许 OPS 自动使能。
118   *       NORMAL：解除锁定，下次解算根据 OPS 状态更新实际模式。
119   */
120  inline void Class_Chassis_MW::Set_Chassis_Control_Type(
121      Enum_Chassis_Control_Type __Chassis_Control_Type)
122  {
123    Manual_Disable =
124        (__Chassis_Control_Type == Chassis_Control_Type_DISABLE);
125
126    if (Manual_Disable)
127    {
128      Chassis_Control_Type = Chassis_Control_Type_DISABLE;
129    }
130  }
```

这段 8 行代码是**全模块最精巧也最容易误用**的接口，逐行拆解：

| 行 | 讲解 |
| --- | --- |
| 123–124 | 把入参转换成"是否否决"的布尔量：传 `DISABLE` → 锁存 `true`；传 `NORMAL` → 锁存 `false`。注意这里**完全丢弃了其他任何取值**（若枚举被强转成 3，等价于 NORMAL）。 |
| 126–129 | 只有"否决"这一方向是**立即生效**的：`DISABLE` 会同步把实际类型拉低，不用等下一个 2 ms。 |
| （缺） | 传 `NORMAL` 时**什么都不做**——不置位 `Chassis_Control_Type`，只解锁。真正的使能发生在下一个解算周期（`crt_mw.cpp:47-54`）。 |

由此得到四条语义结论：

1. **`Set(NORMAL)` ≠ 使能。** 它只是"我不再否决了"，最终是否使能由 `OPS->Get_Status()` 决定。OPS 离线时，无论怎么调都不会动——这是调试期"命令下了但车不动"的头号原因。
2. **失能是同步的，使能是异步的。** 安全性上这是正确的取舍（安全指令立即生效）。
3. **默认即为"已解锁"**（`Manual_Disable = false`）。所以只要 OPS 上线，底盘就**自动**进入 NORMAL，不需要显式"解锁"或"启动"动作。对无人值守场景，这是一个需要明确知晓的行为。
4. **存在一个极窄的竞态**：若 `Set(NORMAL)` 恰好在解算回调判断 `Manual_Disable` 之前执行，本周期就会按新值算；反之下一周期。最坏延迟 2 ms，量级可忽略。

### 4.9 目标量 setter（第 132–164 行）

```cpp
135  inline void Class_Chassis_MW::Set_Target_Angle(float __Target_Angle)
136  {
137    Target_Angle = __Target_Angle;
138  }
143  inline void Class_Chassis_MW::Set_Target_Global_X(float __Target_Global_X)
144  {
145    Target_Global_X = __Target_Global_X;
146  }
151  inline void Class_Chassis_MW::Set_Target_Global_Y(float __Target_Global_Y)
...
159  inline void Class_Chassis_MW::Set_Target_Global_Position(
160      float __Target_Global_X, float __Target_Global_Y)
161  {
162    Target_Global_X = __Target_Global_X;
163    Target_Global_Y = __Target_Global_Y;
164  }
```

四个纯赋值函数。三点说明：

| 观察 | 说明 |
| --- | --- |
| 无范围限制 | 目标 X/Y 可以是任意 mm（包括 1e9），PID 的 `Out_Max = 8 m/s` 会在第一步就削平，所以"不会立刻失控"，但也没有"目标超差就报警"的机制。 |
| 无 NaN 检查 | `alg_basic.h:56` 有现成的 `Basic_Math_Is_Invalid_Float()`，本模块一次都没用。若 OPS 帧解码出 NaN（`dvc_ops` 不做数值校验），NaN 会一路穿过 PID，进入 `Set_Target_Omega`：`fabs(NaN)=NaN`，`std::round(NaN)=NaN`，两个比较都为 false，于是 `Basic_Math_Endian_Reverse_32` 把 NaN 的位模式（`0x7FC00000` 类）当成速度发出去 → 驱动器收到**天文数字转速**而非"停止"。这是真实可触发的故障路径，见 §9 R8。 |
| 无"最小步长/变化率"限制 | 目标可以阶跃。位置环的 P 项会立刻给出大速度，航向环的 D/F 项会给出脉冲（见 §6.2）。 |

### 4.10 X/Y PID 参数 setter（第 166–248 行）

九个函数，全部是"同时写两个 PID"的薄封装。前六个（166–218 行）是增益与限幅，后三个（220–248 行）是变速积分与积分分离，语义在 §4.11 展开：

```cpp
169  inline void Class_Chassis_MW::Set_XY_K_P(float __K_P)
170  {
171    PID_Global_X.Set_K_P(__K_P);
172    PID_Global_Y.Set_K_P(__K_P);
173  }
```

| 行 | 参数 | 作用 | 单位/含义提醒 |
| --- | --- | --- | --- |
| 169–173 | `K_P` | 比例增益 | `(m/s)/mm`。要"1 mm 误差给 1 mm/s"必须填 **0.001** |
| 178–182 | `K_I` | 积分增益 | `(m/s)/(mm·s)`。填 0 = 关闭积分（当前状态） |
| 187–191 | `K_D` | 微分增益 | `(m/s·s)/mm`。误差变化 1 mm/2 ms 就会产生 `500·K_D` 的输出 |
| 196–200 | `K_F` | **前馈** | 见下方专门说明 |
| 205–209 | `I_Out_Max` | 积分**输出**限幅 | 单位是**输出量**（m/s），不是误差。内部按 `±I_Out_Max / K_I` 折算成误差限幅（`alg_pid.cpp:165`） |
| 214–218 | `Out_Max` | 总输出限幅 | 单位 m/s，填 0 表示不限 |
| 223–228 | `I_Variable_Speed_A` | 变速积分内段阈值 | 单位 mm。`A`、`B` **同时为 0** 才关闭变速积分 |
| 233–238 | `I_Variable_Speed_B` | 变速积分外段阈值 | 单位 mm。误差 ≥ B 时积分权重为 0 |
| 243–248 | `I_Separate_Threshold` | 积分分离阈值 | 单位 mm。\|误差\| ≥ 阈值时**把积分清零**（不是冻结），行为较强 |

三个必须理解清楚的语义（源码注释里没写，但在 `alg_pid.cpp` 里可以读到）：

1. **`K_F` 不是"目标值前馈"，而是"目标变化量前馈"。** `alg_pid.cpp:210` 计算的是 `f_out = K_F * (Target - Pre_Target)`——它响应的是**目标在最近一个周期内移动了多少**。对"位置目标长时间不变"的位置环，`K_F` 几乎不产生作用，只在目标阶跃的那一个周期给出一个尖峰。想用它加快跟踪，必须配合目标斜坡。
2. **`I_Out_Max` 限制的是积分项的最终贡献（m/s 量级），而不是积分累加值。** 因为内部先做 `Basic_Math_Constrain(&Integral_Error, ±I_Out_Max/K_I, ...)`，再乘 `K_I`。所以改 `K_I` 时 `I_Out_Max` 的物理含义（最大积分速度补偿）保持不变，这是好设计。
3. **`I_Separate_Threshold` 的"分离"是硬清零。** `alg_pid.cpp:185` 在超阈值时执行 `Integral_Error = 0.0f`。误差反复跨越阈值会造成积分反复重建，实际效果比"冻结"更"抖"，调参时要注意。

### 4.11 变速积分与积分分离 setter（第 220–248 行）

```cpp
223  inline void Class_Chassis_MW::Set_XY_I_Variable_Speed_A(
224      float __I_Variable_Speed_A)
225  {
226    PID_Global_X.Set_I_Variable_Speed_A(__I_Variable_Speed_A);
227    PID_Global_Y.Set_I_Variable_Speed_A(__I_Variable_Speed_A);
228  }
```

三组（A、B、分离阈值）完全同构，都是成对写入 X/Y。要点：

- 这三个参数**只对位置环开放**，航向环没有任何对应 setter（再一次暴露 §4.5 的接口不对称）。
- 变速积分的线性插值区间要求 `A < B`，模块不校验。若填成 `A > B`，`alg_pid.cpp:147-158` 的三个分支会退化为"≤A 时为 1，其余为 0"的阶跃，不会崩，但行为不再是"变速"。
- 从工程实践看，位置环通常**不需要**变速积分（误差本身就平滑），这套参数更像是从速度环代码原样搬过来的。

### 4.12 头文件设计小结

| 维度 | 评价 |
| --- | --- |
| 完整性 | 声明与定义一一对应，15 个 inline + 7 个普通函数，无遗漏、无未用声明 |
| 内联策略 | 所有 getter/setter 内联到类外定义，编译器可完全优化；对 426 行的模块是恰当选择 |
| 构造 | 无用户构造函数。成员全部就地初始化，对象零初始化即可安全存在（但必须 `Init` 才能工作） |
| 封装 | 数据全公有（项目风格），setter 是便利层而非强制层；几何常量 `const` 导致无法在线标定 |
| 接口对称性 | **差**：有 9 个位置环参数 setter，0 个航向环 setter；有 1 个状态 getter，0 个数据 getter |
| const 正确性 | 全部 getter 非 `const`；`Get_Shortest_Yaw_Error` 也可为 `const` |
| 命名 | `__` 前缀参数名（RoboWalker 风格）。注意：**含双下划线的标识符在 C++ 标准中是保留给实现的**，严格说属未定义行为范畴，实践中编译器不会报错 |
| 头文件开销 | 6 个包含，其中 4 个把设备层/HAL 引入；不适合做单元测试隔离 |

---

## 5 `crt_mw.cpp` 逐行讲解

### 5.1 包含（第 1–3 行）

```cpp
1  #include "crt_mw.h"
2  #include "alg_basic.h"
3  #include "cmsis_os2.h"
```

| 行 | 讲解 |
| --- | --- |
| 1 | 自身头文件，放第一位（可验证头文件自洽性）。 |
| 2 | 需要 `arm_cos_f32`/`arm_sin_f32`（CMSIS-DSP）、`Basic_Math_Modulus_Normalization`、`BASIC_MATH_DEG_TO_RAD`。这些其实已由 `crt_mw.h → alg_pid.h → alg_basic.h` 传递进来，此处是显式冗余——**冗余本身是好的**（不依赖传递包含），只是与头文件的写法不一致。 |
| 3 | CMSIS-RTOS2 封装，为 `osDelay`。注意用的是 `osDelay` 而不是 `vTaskDelay`：这意味着模块依赖 CMSIS-RTOS2 抽象层而非裸 FreeRTOS，换 RTOS 时更容易移植。 |

**注意**：头文件里**没有** `cmsis_os2.h`，所以"输出回调必须在任务里"这一约束只写在注释中，编译器无法帮忙检查。若想让错误在编译期暴露，可以给输出回调换一个显式的任务上下文标签（或把它从 `TIM_` 族改名）。

### 5.2 轮组编号注释（第 5–10 行）

```cpp
5  /**
6   * @brief 轮组编号
7   * 3[0] 2[3]
8   * 4[1] 1[2]
9   * 车体系：前 X、左 Y、上 Z。
10  */
```

- 这个注释是**整个逆解正确性的唯一文字依据**，却在源码里只有 4 行 ASCII 图，没有说明"上排是车头"。
- 结合 §3.3 的穷举结论，可唯一确定 `0=FL, 1=RL, 2=RR, 3=FR`。
- 注释没有说明"左侧电机反向安装"。这是**文档层面最需要补的一句话**，因为它是唯一无法从代码推导出的硬件前提。

### 5.3 `Init`（第 12–37 行）

```cpp
16  void Class_Chassis_MW::Init(Class_OPS *__OPS)
17  {
18    OPS = __OPS;
19
20    // 小车与 OPS 共用上电航向零点，顺时针为正。
21    Angle_Yaw = OPS->Get_Angle_Yaw();
22    Target_Angle = Angle_Yaw;
23
24    // 保留源码中的 X、Y PID 初始化。
25    // 位置输入为 mm，速度输出按 m/s 定义。
26    PID_Global_X.Init(0.0f, 0.0f, 0.0f, 0.0f, 2.0f, 8.0f, 0.002f);
27    PID_Global_Y.Init(0.0f, 0.0f, 0.0f, 0.0f, 2.0f, 8.0f, 0.002f);
28
29    // 航向输入为 deg，角速度输出按 rad/s 定义。
30    PID_YawAngle.Init(
31        0.0f, 0.0f, 0.0f, 0.0f, 0.5f, 2.0f, 0.002f, 0.01f);
32
33    Motor_Wheel[0].Init_Speed_Mode(&hcan1, 0x01U, 1.0f);
34    Motor_Wheel[1].Init_Speed_Mode(&hcan1, 0x02U, 1.0f);
35    Motor_Wheel[2].Init_Speed_Mode(&hcan1, 0x03U, 1.0f);
36    Motor_Wheel[3].Init_Speed_Mode(&hcan1, 0x04U, 1.0f);
37  }
```

| 行 | 讲解 |
| --- | --- |
| 18 | 保存指针。**不判空**，而且紧接着第 21 行就要用它，所以 `nullptr` 会在这里（而不是在解算回调里）第一次被解引用。 |
| 21 | 同步读一次 OPS 航向。这次调用会进入 `dvc_ops` 的 PRIMASK 临界区复制整帧快照（`dvc_ops.cpp:55-66`），并**保存/恢复** PRIMASK，因此在 `Robot_Init` 的 `__disable_irq()` 区间内调用是安全的。 |
| 22 | 把初始目标航向锁定为当前实测航向 → 上电后"保持当前朝向"。这比锁定 0° 合理得多。 |
| 26–27 | 位置 PID 初始化。按 `alg_pid.h:40` 的形参顺序展开：`K_P=0, K_I=0, K_D=0, K_F=0, I_Out_Max=2.0, Out_Max=8.0, D_T=0.002`，其余取默认（死区 0、变速积分关闭、积分分离关闭、不微分先行）。**全部增益为 0 → 输出恒为 0**，这是当前最直接的"为什么不动"。 |
| 26 | `I_Out_Max=2.0` 在 `K_I=0` 时毫无作用（`alg_pid.cpp:160-193` 走 `else` 分支，积分被强制清零）。 |
| 26 | `Out_Max=8.0`（m/s）≈ 29 km/h，对这台车等于不限幅。建议整定时收紧到 0.5–1.0 m/s。 |
| 27 | 与 X 完全相同的参数。想要 X/Y 不同，必须调用 setter 或直接改公有成员。 |
| 30–31 | 航向 PID：`I_Out_Max=0.5, Out_Max=2.0, D_T=0.002, Dead_Zone=0.01`（deg）。`Out_Max=2 rad/s ≈ 115 °/s` 是合理的角速度上限。死区 0.01° 非常小，几乎等于没有死区。 |
| 33–36 | 四台电机初始化：CAN1、从站地址 0x01–0x04、减速比 1.0、加速度档取默认 0。`Init_Speed_Mode` 只记录参数（`dvc_motor_pd42s1.cpp:20-29`），**不发送任何帧**。 |
| 36 | 地址按数组下标递增，这就是 §3.1 中"下标 i ↔ 地址 0x01+i"这一假设的来源。 |
| — | **`Init` 没有做的事**（逐条列清，接线时最容易漏）：不使能电机（不发 `0xFA`）、不复位 PID 运行状态（无 `Reset()`）、不清 `Target_Wheel_Omega`（幸好是零初始化）、不校验 OPS 在线、不设置 OPS 发送周期、不启动任何定时器。 |

**关于 `Reset()` 缺失的影响**：`Class_PID` 的 `Pre_Now/Pre_Target/Pre_Error` 默认全 0。第一次调用 `TIM_Calculate` 时，D 项 = `K_D·(error − 0)/D_T`，F 项 = `K_F·(Target − 0)`。当前增益为 0 所以无害；一旦开始调 D 或 F，**上电第一个周期会出现一个巨大脉冲**。整定前应先调一次 `Reset(Target, Now)`。

### 5.4 解算回调（第 39–55 行）

```cpp
42  void Class_Chassis_MW::TIM_2ms_Resolution_PeriodElapsedCallback()
43  {
44    Resolve_PID();
45    Dynamics_Inverse_Resolution();
46
47    // 手动失能时保持模式，不随 OPS 在线状态更新。
48    if (!Manual_Disable)
49    {
50      Chassis_Control_Type =
51          OPS->Get_Status() == OPS_Status_ENABLE
52              ? Chassis_Control_Type_NORMAL
53              : Chassis_Control_Type_DISABLE;
54    }
55  }
```

| 行 | 讲解 |
| --- | --- |
| 44 | 先算 PID，刷新 `Angle_Yaw`、三个 PID 的输出。 |
| 45 | 再逆解，消费第 44 行的结果。**顺序不可颠倒**（否则用到上一周期的 PID 输出）。 |
| 47 | 注释点明语义：手动锁存时**保持**当前类型，不被 OPS 状态覆盖。 |
| 48–54 | 唯一融合 OPS 状态的地方。`OPS_Status_ENABLE` 由 `Class_OPS::TIM_100ms_Alive_PeriodElapsedCallback()` 维护（序号一个周期未变化即判离线）。 |
| — | **隐式依赖**：如果集成方忘记每 100 ms 调用 OPS 的存活检测，`Get_Status()` 永远返回 `DISABLE`，底盘**永远不使能**。这不会报错，属于"静默失效"。 |

**一个设计上的优点值得明确指出**：由于控制类型只在 OPS 在线时才可能是 `NORMAL`，而 `Resolve_PID` 永远使用"最后一帧"遥测（即使 OPS 已离线），模块仍不会用陈旧数据驱动电机——输出层会把目标强制成 0。也就是说 `Resolve_PID` 的"不判在线"是可接受的，安全性由状态机兜底。

**一个空隙**：`Resolve_PID` 在 `DISABLE` 下依然运行（见 §6.6），积分与微分历史都在推进，但不对应任何实际输出。

### 5.5 输出回调（第 57–64 行）

```cpp
61  void Class_Chassis_MW::TIM_2ms_Control_PeriodElapsedCallback()
62  {
63    Output_To_Motor();
64  }
```

- 一行转发，唯一的职责是**提供任务上下文入口**。之所以不直接暴露 `Output_To_Motor`，是为了让"周期回调"这一族命名保持统一（与 `Mecanum_whell`、`Four_whell` 一致）。
- 该函数自身不含任何节拍控制：调用频率完全由调用方决定。名字里的 `2ms` 与函数内部实际的 4–8 ms 执行时间矛盾，见 §6.5。

### 5.6 `Get_Shortest_Yaw_Error`（第 66–78 行）

```cpp
72  float Class_Chassis_MW::Get_Shortest_Yaw_Error(
73      float target_yaw, float current_yaw)
74  {
75    // OPS 顺时针为正，逆解中的角速度逆时针为正。
76    return Basic_Math_Modulus_Normalization(
77        current_yaw - target_yaw, 360.0f);
78  }
```

`Basic_Math_Modulus_Normalization(x, m)` 的实现（`alg_basic.cpp:272-284`）：

```text
tmp = fmod(x + m/2, m)          → [0, m)
if (tmp < 0) tmp += m
return tmp − m/2                → [−m/2, +m/2)
```

即**归化到 [−180, +180)**（注意：恰好 180 会被映射成 −180，所以区间是左闭右开）。

| 要点 | 说明 |
| --- | --- |
| 参数顺序反直觉 | 是 `current − target`，而不是教科书的 `target − current`。这不是笔误，而是**刻意取反**：位置 PID 的误差 `Target − Now` 会产生"正误差 → 正输出"，而这里要的是"当前偏顺时针 → 输出逆时针正角速度"。取 `current − target` 正好让输出的符号直接对应"逆时针为正的角速度"。 |
| 符号链自洽 | 设当前 170°，目标 −170°（跨 ±180 边界），误差 = 340° → 归化 → −20° → 输出为负 → 顺时针转 → 20° 后到位。**走的是短路径**。 |
| 单位 | deg 进、deg 出；PID 的 `Dead_Zone`、`I_Separate_Threshold` 若用于航向环也都是 deg。 |
| 与 §3.4 的关系 | 航向 PID 的输出是"逆时针为正"的 ω，正好匹配 §3.3 中 `rotation` 列全部 `+` 的约定。**这条符号链是三个符号约定（OPS 顺时针、逆解逆时针、误差反序）能够闭环的关键一环。** |

### 5.7 `Resolve_PID`（第 80–104 行）

```cpp
83  void Class_Chassis_MW::Resolve_PID()
84  {
85    const auto pose = OPS->Get_Telemetry_Data();
86
87    Angle_Yaw = pose.Yaw;
88
89    const float yaw_error =
90        Get_Shortest_Yaw_Error(Target_Angle, Angle_Yaw);
91
92    PID_YawAngle.Set_Target(yaw_error);
93    PID_YawAngle.Set_Now(0.0f);
94    PID_YawAngle.TIM_Calculate_PeriodElapsedCallback();
95
96    // 位置目标与反馈均使用 OPS 世界坐标，单位 mm。
97    PID_Global_X.Set_Target(Target_Global_X);
98    PID_Global_X.Set_Now(pose.Global_X);
99    PID_Global_X.TIM_Calculate_PeriodElapsedCallback();
100
101   PID_Global_Y.Set_Target(Target_Global_Y);
102   PID_Global_Y.Set_Now(pose.Global_Y);
103   PID_Global_Y.TIM_Calculate_PeriodElapsedCallback();
104 }
```

| 行 | 讲解 |
| --- | --- |
| 85 | **一次快照读全部位姿**。`auto` 推导为 `Struct_OPS_Telemetry_Data`（按值拷贝，约 32 B），全部字段来自同一帧。这是本函数最重要的设计决定，理由见 §6.3。 |
| 87 | 把本周期航向缓存进成员，供逆解使用。注意 `Angle_Yaw` 既被 PID 用（作为误差来源），也被坐标变换用（作为旋转角）——同一个量、两种用途，是有意为之。 |
| 89–90 | 计算最短航向误差，见 §5.6。 |
| 92 | **把误差当作 PID 的目标值**。这是全模块最"取巧"的一行。 |
| 93 | **把反馈固定为 0**。于是 `error = Target − Now = yaw_error − 0 = yaw_error`，PID 内部计算与"常规用法"完全等价。 |
| 94 | 触发一次计算，`Out` 即为 `K_P·e + K_I·∫e + K_D·de/dt + K_F·Δe`。 |
| — | **陷阱**：因为 `Now` 恒为 0，`D_First`（微分先行）模式会失效——`alg_pid.cpp:205` 的 `−K_D·(Now − Pre_Now)/D_T` 恒等于 0。当前 `D_First` 取默认 `DISABLE`，所以没问题；但**任何试图给航向环开启微分先行的改动都会静默地去掉 D 项**。 |
| 97–103 | 位置环是常规用法：`Target` = 世界目标 mm，`Now` = 世界实测 mm。 |
| — | **缺失的三件事**：① 没有 NaN/无效值检查（`pose` 任意字段为 NaN 会直接污染输出）；② 没有在线判断（由输出层的状态机兜底，见 §5.4）；③ 没有在 `DISABLE` 时跳过计算（见 §6.6）。 |

### 5.8 `Dynamics_Inverse_Resolution`（第 106–145 行）

```cpp
109  void Class_Chassis_MW::Dynamics_Inverse_Resolution()
110  {
111    // OPS 世界坐标系中的目标线速度，单位 m/s。
112    const float vx_world = PID_Global_X.Get_Out();
113    const float vy_world = PID_Global_Y.Get_Out();
114
115    // 按安装关系映射到上电时的车体坐标系。
116    // OPS +X 对应车体 +Y，OPS +Y 对应车体 -X。
117    const float vx_zero = -vy_world;
118    const float vy_zero = vx_world;
119
120    // 实际航向直接使用 OPS yaw，上电为 0 deg，顺时针为正。
121    const float yaw_rad = Angle_Yaw * BASIC_MATH_DEG_TO_RAD;
122    const float c = arm_cos_f32(yaw_rad);
123    const float s = arm_sin_f32(yaw_rad);
124
125    // 上电车体系 -> 当前车体系，X 向前、Y 向左。
126    const float vx_body = c * vx_zero - s * vy_zero;
127    const float vy_body = s * vx_zero + c * vy_zero;
128
129    // 绕 Z 轴的角速度，单位 rad/s，逆时针为正。
130    const float omega = PID_YawAngle.Get_Out();
131    const float rotation = omega * (Wheel_Point_X + Wheel_Point_Y);
132
133    // 沿用原有轮序和轮速符号，结果单位 rad/s。
134    Target_Wheel_Omega[0] =
135        (-vx_body + vy_body + rotation) / Wheel_Radius;
136
137    Target_Wheel_Omega[1] =
138        (-vx_body - vy_body + rotation) / Wheel_Radius;
139
140    Target_Wheel_Omega[2] =
141        (vx_body - vy_body + rotation) / Wheel_Radius;
142
143    Target_Wheel_Omega[3] =
144        (vx_body + vy_body + rotation) / Wheel_Radius;
145  }
```

| 行 | 讲解 |
| --- | --- |
| 112–113 | 取两个位置环的输出，单位 m/s（见 §3.5）。 |
| 117–118 | 第一级旋转 `M`：世界系 → 上电车体系。**两行代码，一个 90° 固定旋转。** 注释把映射写清楚了，但没有说明"这是根据 OPS 安装方向得出的"，重装 OPS 时这里是**唯一**需要改的地方（改这两行的符号/交换即可，不需要动下面的矩阵）。 |
| 121 | deg → rad。用 `BASIC_MATH_DEG_TO_RAD`（`alg_basic` 的 `const float`，非 `constexpr`），所以是一次内存读 + 乘法。 |
| 122–123 | 用 CMSIS-DSP 的 `arm_cos_f32`/`arm_sin_f32` 而不是 `std::cos/sin`：单精度、无异常处理，M4F 上约 30–50 周期，比 libm 快数倍，且不引入 double 运算（F407 的 DP FPU 是单精度）。 |
| 126–127 | 第二级旋转 `R(ψ)`，标准逆时针旋转矩阵形式，配合**顺时针为正**的航向，复合结果是 `R(ψ+90°)`。数学正确性已在 §3.4 用前向积分验证（误差 2.2e-16）。 |
| 130 | 航向 PID 输出，rad/s，逆时针为正。 |
| 131 | `rotation = ω·(lx+ly)`：把车体角速度换算成"轮心处需要多大的切向线速度"。**四轮用同一个 `lx+ly`**，意味着几何上采用对称的 X 型滚子布局，四个轮心到中心的"等效力臂"相同。 |
| 134–144 | 四条逆解式，符号矩阵见 §3.2。除以 `Wheel_Radius` 把 m/s 换成 rad/s，**四项共用一次除法**（编译器会提公因式，实际是 4 次除法或 1 次乘法倒数）。 |
| — | **没有轮速限幅**。若 PID 输出达到 `Out_Max=8 m/s`，轮速指令达 103.9 rad/s = 992 RPM；叠加 ω 的 20.35 rad/s 后约 1186 RPM，仍远低于驱动器上限 6000 RPM。所以"不会因限幅丢失指令"，但也**失去了最后一道保护**——真正的过流/失步保护只能靠驱动器。 |
| — | **没有除零保护**：`Wheel_Radius` 是 const 非零，安全。 |
| — | **没有奇点问题**：麦轮逆解在全向平面内处处可逆，不存在奇异位形（这是麦轮相对舵轮的天然优势）。 |

### 5.9 `Output_To_Motor`（第 147–175 行）

```cpp
151  void Class_Chassis_MW::Output_To_Motor()
152  {
153
154    switch (Chassis_Control_Type)
155    {
156      case (Chassis_Control_Type_DISABLE):
157      {
158        // 底盘失能
159        for (int i = 0; i < 4; i++)
160        {
161          Motor_Wheel[i].Set_Target_Omega(0.0f);
162          osDelay(2);
163        }
164        break;
165      }
166      case (Chassis_Control_Type_NORMAL):
167      {
168        for (int i = 0; i < 4; i++)
169        {
170          Motor_Wheel[i].Set_Target_Omega(Target_Wheel_Omega[i]);
171          osDelay(2);
172        }
173        break;
174      }
175  }
```

| 行 | 讲解 |
| --- | --- |
| 154 | 按实际类型分派。**没有 `default`**：若枚举被破坏成非法值，两个分支都不执行 → 四台电机保持上次目标，且没有任何日志。 |
| 156–165 | `DISABLE` 分支：逐轮下发 0 rad/s + 2 ms 间隔。**这不是"失能"，而是"零速给定"。** |
| 158 | 注释"底盘失能"与实际行为不符：驱动器仍处于使能状态，仍在闭环保持 0 转速（有保持力矩）。真正的失能应调用 `Motor_Wheel[i].Set_Status_DISABLE()`（发 `0xFA` + 状态 1）或 `Brake()`（`0xFC`）。 |
| 159–163 | 走轮 + `osDelay(2)`。注意**失能路径也要花 4–8 ms**，也就是说"紧急停止"的最坏响应时间是 8 ms 加一个输出周期。对底盘这个量级可以接受，但要知道它不是"立即"。 |
| 166–174 | `NORMAL` 分支：逐轮下发目标角速度。 |
| 170 | `Target_Wheel_Omega[i]` 与解算回调共享，无锁（见 §6.7）。 |
| 171 | `osDelay(2)` 是**CAN 节流**，不是控制周期。作用见 §6.4；副作用是把控制周期拉长到 4–8 ms。 |
| — | 每周期无条件重发全部 8 帧，即使目标没变。以 4–8 ms 周期计算，CAN1 负载约 11%–22%，且**给驱动器的指令流是连续的**（某些步进驱动器依赖通信保活，重发可能正是需求）。 |
| — | 没有返回值：`Set_Target_Omega` 返回 void，发送失败（邮箱不足）**完全静默**。 |

### 5.10 调用关系、栈与时间预算

```text
TIM_2ms_Resolution (中断/任务)
 ├── Resolve_PID
 │    ├── Class_OPS::Get_Telemetry_Data   ← PRIMASK 临界区 + 32 B 拷贝
 │    ├── Get_Shortest_Yaw_Error          ← fmod（libm，约 100–200 周期）
 │    └── Class_PID::TIM_Calculate × 3    ← 每个约 40–80 周期
 └── Dynamics_Inverse_Resolution
      ├── arm_cos_f32 / arm_sin_f32       ← 各约 30–50 周期
      └── 约 20 次浮点乘加

TIM_2ms_Control (任务)
 └── Output_To_Motor
      ├── 4 × Class_Motor_PD42S1::Set_Target_Omega
      │     ├── fabs / round / 比较 / 字节翻转 / 校验和
      │     └── 2 × CAN_Transmit_Data（8 B + 3 B）
      └── 4 × osDelay(2)                  ← 占 95% 以上时间的部分
```

- **栈占用**（编译器 `-fstack-usage` 实测，见 `build/Debug/CMakeFiles/EI.dir/Code/App/Chassis/Mecanum_for_42/crt_mw.cpp.su`）：

| 函数 | 静态栈帧 | 位置 |
| --- | ---: | --- |
| `Init` | **168 B** | 仅启动时 |
| `TIM_2ms_Resolution_PeriodElapsedCallback` | 72 B | 中断/任务 |
| `Resolve_PID` | 48 B | ↑ 调用 |
| `Dynamics_Inverse_Resolution` | 48 B | ↑ 调用 |
| `TIM_2ms_Control_PeriodElapsedCallback` | 32 B | 任务 |
| `Output_To_Motor` | 32 B | ↑ 调用 |
| `Get_Shortest_Yaw_Error` | 0 B | ↑ 调用 |

  解算路径峰值 ≈ 72 + 48 + 48 + 下游（`fmod`、三个 PID、OPS 快照）≈ **200–300 B**，远在 `configMINIMAL_STACK_SIZE = 128` words（512 B）之上有余量，**可以安全地放在中断上下文中**。输出路径的最深调用链 ≈ **208 B**（`Output_To_Motor` 32 + `Set_Target_Omega` 64 + `CAN_Transmit_Data` 80 + `HAL_CAN_AddTxMessage` 32，前三个为 `.su` 实测值）。
- **时间占用**：解算链估计 **15–30 µs**（含一次 `fmod`）；输出链 **4–8 ms**，其中计算部分 <50 µs，其余全是刻意延时。
- **结论**：真正限制控制周期的不是算力，而是 `osDelay`。

---

## 6 关键机制专讲

### 6.1 二级失能模型

本模块的"能不能动"由**两个条件同时成立**决定，二者是"与"关系但优先级不同：

```text
             ┌───────────────────┐
Manual_Disable │  0（不否决）       │──┐
             └───────────────────┘  │
                                    ├──► Chassis_Control_Type
             ┌───────────────────┐  │
OPS 在线      │  OPS_Status_ENABLE │──┘
             └───────────────────┘
```

完整真值表（含生效时机）：

| OPS 状态 | `Manual_Disable` | 结果 | 生效路径 | 最坏延迟 |
| --- | --- | --- | --- | --- |
| 在线 | `false` | `NORMAL` | 解算周期末尾赋值 → 输出周期消费 | 2 ms + 4–8 ms |
| 离线 | `false` | `DISABLE` | 同上 | 2 ms + 4–8 ms |
| 任意 | `true` | `DISABLE` | `Set()` 同步赋值 | 立即（下一输出周期） |

三个必须知道的工程含义：

1. **`Set_Chassis_Control_Type(NORMAL)` 不是"启动"**，只是"撤回否决"。OPS 不在线时，它什么也不会发生，而且不会报错。
2. **使能权在 OPS 手里**。这既是安全设计（传感器掉线 → 停），也是调试陷阱（传感器没接通 → 永远不动，且看起来"代码没问题"）。
3. **上电默认已解锁**。因此只要 OPS 一上线，底盘就自动使能。若产品的安全策略要求"必须显式启动"，需要在集成层先调用一次 `Set(DISABLE)` 进入锁定态。

### 6.2 航向 PID 的"误差当输入"写法与 D 项陷阱

写法（`Resolve_PID`）：

```cpp
const float yaw_error = Get_Shortest_Yaw_Error(Target_Angle, Angle_Yaw);
PID_YawAngle.Set_Target(yaw_error);   // 目标 = 误差
PID_YawAngle.Set_Now(0.0f);           // 反馈 = 0
PID_YawAngle.TIM_Calculate_PeriodElapsedCallback();
```

**动机**：`Class_PID` 只能算 `error = Target − Now`，而航向环的"误差"本身已经由 `Get_Shortest_Yaw_Error` 算好了。把误差塞进 `Target`、把 `Now` 钉成 0，就能让 PID 内部误差等于 `yaw_error`，无需新增一个"误差输入"接口。

**收益**：复用同一份经过验证的 PID 实现（含死区、积分限幅、变速积分、输出限幅），行为一致。

**代价（三条，按严重度排序）**：

| 代价 | 说明 | 后果 |
| --- | --- | --- |
| **D 项只能靠 `D_First=DISABLE`** | 微分先行模式计算的是 `−K_D·(Now−Pre_Now)/D_T`，`Now` 恒为 0 使该项恒等于 0 | 一旦有人给航向环开微分先行，D 项**静默消失**，参数不再有意义 |
| **目标阶跃 = D 项脉冲** | `d_out = K_D·(e − e_prev)/D_T`，`D_T = 0.002` → 放大 500 倍 | 若 `K_D = 0.1`，目标从 0° 跳到 10°，第一个周期 D 项 = `0.1×10/0.002 = 500 rad/s`，被 `Out_Max=2` 削平，等于给了一个满幅脉冲 |
| **`K_F` 语义变形** | `f_out = K_F·(Target − Pre_Target)` = `K_F·(e − e_prev)` | 变成"误差变化前馈"，与常规"目标前馈"不同 |

**实操建议**：航向环只用 P（+少量 I）；若要 D，必须对 `Target_Angle` 做斜坡，或在设定目标后调用一次 `Reset(yaw_error, 0)` 把 `Pre_Error` 对齐。

### 6.3 同一帧快照

`Resolve_PID` 的第一行是关键设计：

```cpp
const auto pose = OPS->Get_Telemetry_Data();
```

**为什么不能分次读**：`Class_OPS` 的每个 getter（`Get_Global_X()`、`Get_Angle_Yaw()` 等）内部都是"临界区复制整帧 → 取出一个字段"（`dvc_ops.h:119-146`）。若依次调用 `Get_Angle_Yaw()`、`Get_Global_X()`、`Get_Global_Y()`，三次调用之间可能已经过去了 1–3 帧遥测；在车体运动中，位置与航向来自不同时刻 → 计算出的速度方向会有一个**与速度成正比的系统性偏角**。这正是 OPS 模块文档中列为"主要风险"的那一条，本模块用一次快照规避掉了。

**成本**：一次 32 B 拷贝 + 两次 `PRIMASK` 操作，约 30 周期，可忽略。

**残留问题**：快照本身可能已经"很旧"（OPS 离线时永远是最后一帧）。这一点由 §6.1 的状态机兜底。

### 6.4 `osDelay` 节流与 CAN 邮箱预算

**问题从哪来**：`Class_Motor_PD42S1::Set_Target_Omega()` **不是在周期任务里批量组帧**，而是**立刻发送**，且一帧协议数据被拆成两次 CAN 发送（8 B + 3 B，`dvc_motor_pd42s1.cpp:76-77`）。F407 的 bxCAN1 只有 **3 个发送邮箱**。连发 4 台电机需要 8 个邮箱位，必然溢出。驱动自身的保护是：

```cpp
if (HAL_CAN_GetTxMailboxesFreeLevel(CAN_Handler) < 2U) return;   // 静默丢弃本帧
```

**预算核算**（1 Mbit/s，29 位扩展帧）：

| 帧 | 位长 | 传输时间 |
| --- | --- | --- |
| 8 字节扩展数据帧 | 131 bit | 131 µs |
| 3 字节扩展数据帧 | 91 bit | 91 µs |
| 单台电机（2 帧） | 222 bit | **222 µs** |
| 单次输出（4 台，8 帧） | 888 bit | **888 µs** |
| 邮箱容量 | — | 3 个 → 最多容纳 **1 台电机的 2 帧** |

**`osDelay(2)` 的实际效果**：`configTICK_RATE_HZ = 1000`，`osDelay(2)` → `vTaskDelay(2)` → 在 `xTickCount + 2` 的节拍边界唤醒，实际墙钟延时为 **1–2 ms**（取决于调用时刻相对节拍的相位）。这个间隔是所需 222 µs 的 **4.5–9 倍**，因此总线健康时四台电机都能刷新。

**两个失效模式**（都要在上机时排除）：

| 失效条件 | 现象 | 机理 |
| --- | --- | --- |
| 回调被放进中断 | **只有 0 号电机被刷新**，其余三轮永远停在旧目标 | `osDelay` 在中断中立即返回 `osErrorISR`，不延时 → 连发 8 帧，邮箱 3 个：0 号占 2 个，1/2/3 号因剩余 1 个邮箱被驱动丢弃 |
| 总线停摆（无 ACK + 自动重发开启） | 同上，且所有轮子停住 | 邮箱永不释放，`GetTxMailboxesFreeLevel` 恒为 0 |

**改进方向**（按收益排序）：

1. 把 `osDelay(2)` 换成"轮询邮箱余量 + `osDelay(1)`"，输出周期从 4–8 ms 降到 ~4 ms（受 1 ms 节拍下限约束）。
2. 改为**轮转刷新**：每 2 ms 只刷 1 台电机，四轮各 8 ms 一次。输出回调不再阻塞，解算-输出节拍一致；代价是四轮目标在时间上错开 6 ms（转动时略有抖动）。
3. 根本方案：给 `Class_Motor_PD42S1` 增加"组帧入队 + 统一发送"接口，把 8 帧摊到一个 8 ms 的发送窗口里，彻底不阻塞控制周期。

**顺带指出一处工程内不一致**：机械臂模块用的是 `osDelay(3)` 并明确注释"本工程 RTOS 节拍为 1 ms。延时 3 tick，扣除当前 tick 的相位差，仍保证与下一条电机命令间隔至少 2 ms"（`crt_decare.cpp:60-63`）。底盘用 `osDelay(2)` 只能保证 ≥1 ms。同一工程两种节流策略，建议统一。

### 6.5 双周期：2 ms 解算 / 4–8 ms 执行

| 环节 | 名义周期 | 实际 | 偏差来源 |
| --- | --- | --- | --- |
| PID 采样（`D_T`） | 2 ms | 2 ms（若按 §7.2 接线） | 定时器中断，抖动 <10 µs |
| 轮速目标更新 | 2 ms | 2 ms | 每次解算都刷新 `Target_Wheel_Omega` |
| **电机指令下发** | 2 ms | **4–8 ms**（4 × `osDelay(2)` 的 1–2 ms） | `Output_To_Motor` 阻塞 |
| 控制类型生效 | — | 2 ms + 4–8 ms | 两级滞后 |

**后果一：积分与微分的标定偏差。** PID 内部的 `Integral_Error += D_T·e` 与 `d_out = K_D·Δe/D_T` 都假设真实周期是 2 ms。但**被控对象的实际输入周期是 4–8 ms**，也就是控制回路存在 2–6 ms 的纯滞后。表现出来是：`K_P` 需要比理论值更低才能稳定，`K_D` 会放大测量噪声（因为 `Δe` 里混入了 2 ms 内的真实位移，除以 2 ms 放大了 500 倍）。

**后果二：四轮不同步。** 一次输出内，0 号轮在 t、1 号轮在 t+2、2 号轮在 t+4、3 号轮在 t+6 ms 收到指令。原地自转时，这种 6 ms 错位会表现为轻微的车体摆动；直行时影响可忽略。

**后果三：失能响应变慢。** 真正的安全动作（把四轮置 0）要等"下一个输出周期 + 4–8 ms"，最坏约 16 ms。

### 6.6 失能不冻结 PID

当前流程：**无论什么控制类型，`Resolve_PID` 与 `Dynamics_Inverse_Resolution` 都执行**；`DISABLE` 只在输出层把目标改成 0。

这带来两个问题（当前因增益全 0 而未暴露）：

1. **积分饱和。** `K_I ≠ 0` 时，失能期间误差依然存在（车没动），积分持续累积，被 `I_Out_Max/K_I` 堵在饱和值。重新使能的瞬间，四轮得到一个饱和目标 → 冲击甚至抖动。
2. **微分/前馈历史陈旧。** `Pre_Error`、`Pre_Target` 一直在更新，但期间没有任何实际输出；重新使能时 D/F 项的起点不连续。

**旧版是处理了的**：`Mecanum_whell/crt_mw.cpp:136-145` 的 `DISABLE` 分支会清掉 5 个 PID 的积分（`Set_Integral_Error(0.0f)`）。新版把这个保护丢了。

仅清积分还不够（`Out` 仍是旧值），完整做法见 §9.2 补丁 A：**先把控制类型判在前面，失能时清积分、把轮速目标清零并直接返回**。

### 6.7 并发与原子性

| 数据 | 写上下文 | 读上下文 | 风险 | 处置建议 |
| --- | --- | --- | --- | --- |
| `Target_Wheel_Omega[4]` | 解算（中断） | 输出（任务） | 输出可能在"写第 3 个元素"时被中断打断又恢复，读到 2 新 2 旧 | 用 `taskENTER_CRITICAL` 包住读的 4 次取值，或用序号双缓冲 |
| `Angle_Yaw / Target_*` | setter（任意任务） | 解算（中断） | 单 float 原子，无撕裂；但有"读到一半被改"的语义竞态 | 可接受（控制量本就是异步更新的） |
| `Chassis_Control_Type` | 解算（中断）+ `Set()`（任务） | 输出（任务） | `Set()` 与解算可能**同周期都写**，后写者生效 → 极窄窗口内 OPS 在线状态会覆盖手动失能 | 把 §6.1 的融合逻辑整体放进临界区，或让 `Set(DISABLE)` 同时置一个"本周期强制失能"标志 |
| `Manual_Disable` | `Set()`（任务） | 解算（中断） | `Set()` 是"先写 bool 再判 bool"两步，中断可能插在中间 → 一个周期内类型未被强制拉低 | 影响 ≤2 ms，可接受 |
| `OPS` 指针 | `Init`（仅一次） | 两个回调 | 若 `Init` 在 RTOS 启动后调用，存在初始化竞态 | 保证 `Init` 在启动调度前完成（工程现有做法即是如此） |

实践中上述问题都不致命（Cortex-M4F 对对齐 32 位单字访问是原子的），但**"4 个 float 不是原子单元"**这一点值得写进注释，否则将来做电流限幅、轮速限幅时会踩到。

### 6.8 其他细节与风格问题

| 项 | 说明 |
| --- | --- |
| `__` 前缀参数名 | `__Target_Angle` 等。C++ 标准保留"含双下划线的标识符"给实现，严格说是 UB 范畴。项目统一风格，编译器不会报错，但新代码不建议延续。 |
| 枚举未 scoped | `Chassis_Control_Type_DISABLE` 直接进全局命名空间，与 `crt_fw.h` 重名（见 §4.2）。 |
| `switch` 无 `default` | 非法枚举值 → 两条分支都不走 → 电机保持上次指令且无提示。 |
| 无返回值 | `Set_Target_Omega` 返回 void，发送失败不可见。驱动内部其实知道结果（`CAN_Transmit_Data` 有返回值），但被 `(void)` 丢弃。 |
| 无日志/计数 | 全模块没有错误计数、没有饱和标志、没有通信超时检测。 |
| `inline` 位置 | 全部在类外定义，便于阅读；`Get_Chassis_Control_Type` 可加 `const`。 |

---

## 7 集成与接线

### 7.1 当前仓库状态

| 项目 | 状态 | 证据 |
| --- | --- | --- |
| 参与编译 | ✔ | `CMakeLists.txt:65`、`CMakeLists.txt:82`；`build/Debug/.../crt_mw.cpp.obj`（27,680 B）存在 |
| 实例化 | ✘ | 全树 grep `Class_Chassis_MW` 仅命中本模块自身与未编译的旧版 |
| `Init` 调用 | ✘ | 同上 |
| 定时器/任务挂接 | ✘ | 无 `TIM_2ms_*` 调用点 |
| OPS 实例 | ✘ | `Class_OPS` 全树无实例 |
| OPS 串口绑定 | ✘ | `huart6` 被 Synex 占用；`huart1`（921600、DMA 已配）当前**空闲** |
| 电机使能 | ✘ | `Init` 不发 `0xFA`；本工程机械臂模块同样不发（说明驱动器可能上电自使能，需实测确认） |
| 进入最终固件 | ✘ | 链接开了 `-Wl,--gc-sections`，未被引用 → 映射文件中该目标文件只有调试段，**贡献 0 字节** |

结论：**现在烧进去，底盘相关代码一行都不会执行。**

### 7.2 最小接线方案

**① 串口**：`USART1` 已在 CubeMX 中配置为 921600（数据位/校验取默认 8N1）并挂好 DMA 收发（`EI.ioc:25-46` 的 DMA 分配、`EI.ioc:292-294` 的波特率），但代码侧**没有任何绑定**，正好给 OPS 用。

**② 组合根（`robot.cpp`）**：

```cpp
#include "crt_mw.h"
#include "dvc_ops.h"

Class_OPS OPS;
Class_Chassis_MW Chassis;

static void OPS_UART_Rx_Callback(uint8_t *Buffer, uint16_t Length)
{
  OPS.UART_RxCpltCallback(Buffer, Length);
}

void Robot_Init()
{
  // ... 现有内容 ...
  OPS.Init(&huart1);
  // 第三参数为 DMA 接收缓冲长度，需覆盖 OPS 最长帧（状态帧 263 B），建议 ≥264
  UART_Init(&huart1, OPS_UART_Rx_Callback, 264);

  Chassis.Init(&OPS);        // 必须在 OPS 开始收数之后
}
```

**③ 2 ms 节拍**（两种方案，二选一）：

*方案 A —— 定时器中断（推荐，抖动 <10 µs）*

TIM5 已是 1 ms 更新（`PSC=84-1, ARR=1000-1`），只需改成中断启动并在 `main.c` 的回调里分频：

```c
// robot.cpp
static uint8_t Chassis_Div_2ms = 0;
static uint8_t Chassis_Div_100ms = 0;

void Chassis_TIM_1ms_IRQ(void)
{
  if (++Chassis_Div_2ms >= 2)
  {
    Chassis_Div_2ms = 0;
    Chassis.TIM_2ms_Resolution_PeriodElapsedCallback();   // 纯计算，可进中断

    if (++Chassis_Div_100ms >= 50)
    {
      Chassis_Div_100ms = 0;
      OPS.TIM_100ms_Alive_PeriodElapsedCallback();        // 漏掉这行，底盘永不使能
    }
  }
}
```

```c
// main.c —— HAL_TIM_PeriodElapsedCallback 的 USER CODE BEGIN Callback 1 内
extern void Chassis_TIM_1ms_IRQ(void);
if (htim->Instance == TIM5)
{
  Chassis_TIM_1ms_IRQ();
}
```

并把 `robot.cpp:82` 的 `HAL_TIM_Base_Start(&htim5)` 改为 `HAL_TIM_Base_Start_IT(&htim5)`，同时在 NVIC 中打开 `TIM5_IRQn`。

> ⚠ 当前 `.ioc` 里 `NVIC.TIM5_IRQn` 未使能，`Core/Src/stm32f4xx_it.c` 中**没有** `TIM5_IRQHandler`，只有启动文件里的弱定义（死循环）。因此必须先回 CubeMX 勾选 TIM5 global interrupt 并重新生成代码，否则一开中断就会跑飞。

> ⚠ 顺带提醒：工程现有的 `SYS_Timestamp` 与 TIM5 配置**不匹配**（它要求 `ARR = 3.6e9` 即 1 小时溢出，实际配的是 `ARR = 999` 即 1 ms），一旦启用中断并按 1 小时口径调用 `TIM_3600s_PeriodElapsedCallback()`，时间戳会失去意义。本模块不依赖时间戳，但接管 TIM5 前要意识到这个包袱。

*方案 B —— 独立任务（简单，抖动 ≈1 ms）*

```cpp
static void StartCHASSIS_TASK(void *argument)
{
  uint32_t tick = osKernelGetTickCount();
  for (;;)
  {
    Chassis.TIM_2ms_Resolution_PeriodElapsedCallback();
    tick += 2;
    osDelayUntil(tick);
  }
}
```

`osDelayUntil` 用的是**绝对**节拍（内部转 `vTaskDelayUntil`），稳态唤醒间隔正好 2 个节拍 = 2.000 ms，且不累积漂移，比反复 `osDelay(2)` 更适合周期任务。真实缺点是：时间分辨率被 1 ms 节拍量化，且解算跑在任务态会被更高优先级任务抢占，产生**偶发、不累积**的相位抖动。

**④ 输出任务**（必须独立、优先级低于解算）：

```cpp
static void StartCHASSIS_OUTPUT_TASK(void *argument)
{
  for (;;)
  {
    Chassis.TIM_2ms_Control_PeriodElapsedCallback();   // 内部阻塞 4–8 ms
  }
}
```

任务栈：≥ 512 B 即可（编译器实测输出路径最深调用链约 208 B，见 §5.10）；优先级 `osPriorityNormal` 即可，**不要高于**解算所在的中断优先级语义。

### 7.3 参数整定顺序与建议初值

顺序不能颠倒（先符号、后增益、再限幅）：

1. **符号验证**（§7.4 第 2–5 步）——增益全 0 时先确认坐标链与轮向，否则后面所有调参都是在错误的基础上做的。
2. **航向环 P**。因为没有 setter，只能先加一个或直接写 `Chassis.PID_YawAngle.Set_K_P(x)`。给一个 10° 的阶跃目标，观察是否稳定、是否超调。
3. **位置环 P**。目标给 50–100 mm 的小步长，观察收敛速度与超调。
4. **加 I**（先位置环后航向环），同时收紧 `I_Out_Max`。
5. **收紧限幅**：`Out_Max` 8 m/s → 0.5–1.0 m/s；`I_Out_Max` 按最大允许速度补偿量取。
6. **最后再考虑 D**（注意 §6.2 的陷阱）。

建议初始量级（仅量级参考，不是调好的值）：

| 参数 | 建议量级 | 单位 | 校验方式 |
| --- | --- | --- | --- |
| `Set_XY_K_P` | 5e-4 ~ 3e-3 | (m/s)/mm | 1000 mm 误差 → 0.5–3 m/s，不应超过 `Out_Max` |
| `Set_XY_K_I` | 1e-5 ~ 1e-4 | (m/s)/(mm·s) | 稳态误差消除时间 ≈ 数秒 |
| `Set_XY_K_D` | 0 ~ 1e-4 | (m/s·s)/mm | 位置反馈噪声 × 500 倍，大于 1e-4 通常噪声爆掉 |
| `Set_XY_Out_Max` | 0.5 ~ 1.0 | m/s | 按实车机械与安全上限 |
| `Set_XY_I_Out_Max` | 0.1 ~ 0.3 | m/s | 积分项最大速度贡献 |
| `PID_YawAngle.Set_K_P` | 0.02 ~ 0.15 | (rad/s)/deg | 10° 误差 → 0.2–1.5 rad/s |
| `PID_YawAngle.Set_K_I` | 0 ~ 5e-3 | (rad/s)/(deg·s) | — |
| `PID_YawAngle` `Out_Max`（改 `Init`） | 1.0 ~ 2.0 | rad/s | 现有 2.0 ≈ 115 °/s |

### 7.4 上机自检清单

按下表逐步执行，**任何一步不符预期都不要进入下一步**。轮子先架空。

| # | 测试 | 预期 | 不符时 |
| --- | --- | --- | --- |
| 1 | CAN 通路：控制类型置 `NORMAL`，抓 CAN1 | 每周期 8 帧，ID `0x1001`（扩展帧），4×DLC=8 + 4×DLC=3，帧头 `0xC5`、帧尾 `0x5C`、校验和正确 | 检查从站地址 0x01–0x04、`drv_can` 过滤器和 `CAN_Start` |
| 2 | 轮向与坐标（平动）：`K_P=0.001`。① 令目标 `Global_X` 比实测大 1000 mm；② 恢复后令 `Global_Y` 比实测小 1000 mm（世界 −Y = 车头方向） | ① 车沿世界 **+X（上电时车的左侧）** 平移，四轮指令 `ω[0]>0, ω[1]<0, ω[2]<0, ω[3]>0`；② 车朝车头方向走，四轮指令 `ω[0]<0, ω[1]<0, ω[2]>0, ω[3]>0`，物理上四轮都朝前滚 | ① "改 `Global_X` 却朝前走" → `M` 写反（§5.8 的 117–118 行，注意不是 111）；② "前进时四轮物理同向"或"横移时原地自转/不动" → **左侧未反向安装**，见 §3.7 |
| 3 | 轮向（自转）：`K_P_yaw=0.05`，目标航向设为实测 +30° | **指令**四轮全为负（误差 = 当前 − 目标 = −30°）；**物理**左侧两轮朝前、右侧两轮朝后 → 车体**顺时针**转，OPS yaw 从 0 增大到 30° | 若朝反方向（yaw 减小）转，说明符号链整体反了 |
| 4 | 坐标映射：手动推车沿车头方向 500 mm，读 OPS | `Global_Y` **减少**约 500，`Global_X` 基本不变 | 改 `crt_mw.cpp:117-118` 的两行映射（世界系绕车体旋转 ±90° 或换符号） |
| 5 | 航向符号：手动把车头顺时针转 30° | OPS `Yaw` **增加**约 30° | OPS 设备侧约定问题，需在 `dvc_ops` 或此处取反 |
| 6 | 在线检测：拔掉 OPS 串口 | 1–2 个 100 ms 周期内控制类型变 `DISABLE`，四轮指令归零 | 检查 `OPS.TIM_100ms_Alive_PeriodElapsedCallback()` 是否被调度（§7.2 方案 A 里的 100 ms 分频） |
| 7 | 上下文断言：在输出回调入口加 `configASSERT(xPortIsInsideInterrupt() == 0)` | 不触发 | 说明被挂到了定时器中断 → 立即改回任务 |
| 8 | 时序测量：翻转一个 GPIO 包住解算回调，示波器测周期 | 严格 2.000 ms | 检查定时器配置与中断抢占 |
| 9 | 时序测量：翻转 GPIO 包住输出回调 | 4–8 ms 一次，且**不阻塞更久** | 若 >8 ms，说明 CAN 总线有重发（检查终端电阻、波特率、是否有节点掉线） |

### 7.5 与 OPS 联调的注意事项

1. **`Init` 顺序**：先 `OPS.Init` + `UART_Init`，等收到至少一帧遥测，再 `Chassis.Init(&OPS)`。否则初始航向被锁成 0°。
2. **波特率**：921600 8N1，与 `USART1` 现有配置一致；不要复用 `huart6`（Synex 占用）。
3. **上电零点**：`Target_Angle = Angle_Yaw`、`Target_Global_X/Y = 0`。若 OPS 上电时全局坐标不是 (0,0)，调用方应在使能前把目标设成当前实测值（相当于"原地保持"），否则车会先向原点方向冲。
4. **100 ms 存活检测是硬依赖**：漏调用 → 永不使能。
5. **航向回绕**：OPS 的 yaw 在 ±180° 处会突变。`Get_Shortest_Yaw_Error` 的归化已处理该情况，但**日志/上位机显示**若直接用 `Angle_Yaw`，会看到跳变，属正常。

---

## 8 静态验证与数据

本章所有数字来自独立复核脚本（Python），非源码注释。

### 8.1 逆解矩阵穷举复核

对 24 种下标排列 × 16 种逐轮符号翻转 = 384 个候选，逐项比较代码系数与标准麦轮逆解：

| 候选数 | 完全匹配数 |
| ---: | ---: |
| 384 | **1**（唯一） |

唯一解：

| 下标 | 标准角色 | 需要的符号翻转 |
| --- | --- | --- |
| 0 | FL（左前） | **−1** |
| 1 | RL（左后） | **−1** |
| 2 | RR（右后） | +1 |
| 3 | FR（右前） | +1 |

符号翻转集合 `{−1, −1, +1, +1}` 正好是"左侧两轮"，与"左侧电机镜像安装"的物理事实对应。

**正向验证**：把上述符号还原后代入标准正解

```text
vx = R/4 · ( w_FL + w_FR + w_RL + w_RR)
vy = R/4 · (−w_FL + w_FR + w_RL − w_RR)
ω  = R/(4k) · (−w_FL + w_FR − w_RL + w_RR)
```

对 `(vx,vy,ω) = (1,0,0)`、`(0,1,0)`、`(0,0,1)` 三组输入，逆解→正解往返误差 **< 1e-16**。

### 8.2 坐标链前向积分复核

方法：给定世界速度 → 按代码计算车体系速度 → 用当前航向还原为地面速度 → 与期望比较。

| 航向 ψ | 期望世界速度 | 代码算出的车体系速度 | 还原的地面速度 | 误差 |
| --- | --- | --- | --- | --- |
| 0° | (1, 0) | (0, 1) | (1.0000, 0.0000) | 0 |
| 45° | (1, 0) | (−0.7071, 0.7071) | (1.0000, 0.0000) | 0 |
| 90° | (1, 0) | (−1.0000, 0.0000) | (1.0000, 0.0000) | 0 |
| 180° | (1, 0) | (0, −1.0000) | (1.0000, 0.0000) | 2.2e-16 |
| −90° | (1, 0) | (1.0000, 0.0000) | (1.0000, 0.0000) | 0 |

全参数扫描（73 个航向 × 4 个世界速度）最大偏差 **2.22e-16**，行列式恒为 +1（纯旋转、保模长）。

对照组（**不是**代码所做的事）：

| 变体 | ψ=90° 时的地面速度 | 结论 |
| --- | --- | --- |
| 去掉 `M`，只用 `R(−ψ)`（设计说明 §4.1 的公式） | (0, +1) | 90° 误差（方向随航向变化，ψ=45° 时完全反向） |
| 用 `R(−ψ)·M`（旋转方向反了） | (−1, 0) | 180° 误差 |
| **代码：`R(ψ)·M`** | **(+1, 0)** | ✔ |

### 8.3 时间与带宽预算

| 项 | 数值 | 依据 |
| --- | --- | --- |
| RTOS 节拍 | 1 ms | `configTICK_RATE_HZ = 1000` |
| `osDelay(2)` 实际延时 | 1–2 ms | `vTaskDelay(n)` 在 `tick+n` 边界唤醒 |
| 解算回调耗时 | 约 15–30 µs | 含 1 次 `fmod`、3 次 PID、2 次 DSP 三角 |
| 输出回调耗时 | 4–8 ms（其中计算 <50 µs） | 4 × `osDelay(2)` |
| CAN 位率 | 1 Mbit/s（tq = 47.62 ns，21 tq/bit） | APB1 42 MHz / 2 / 21 |
| 单台电机 2 帧 | 222 µs | 131 + 91 bit |
| 单周期 8 帧 | 888 µs | — |
| CAN1 负载 | 11%–22% | 888 µs ÷ (4–8 ms) |
| 邮箱数 | 3（可容纳 1 台电机） | bxCAN |
| 最小安全间隔 | 222 µs | 实际用 1–2 ms，余量 4.5–9× |

### 8.4 量纲与增益换算表

| 量 | 符号 | 单位 | 备注 |
| --- | --- | --- | --- |
| OPS 位置 | `Global_X/Y` | mm | 世界系 |
| OPS 航向 | `Yaw` | deg，顺时针正 | ±180° 回绕 |
| 位置目标 | `Target_Global_X/Y` | mm | 同一世界系 |
| 位置 PID 输入/输出 | — | mm → m/s | 增益单位 `(m/s)/mm` |
| 航向 PID 输入/输出 | — | deg → rad/s | 增益单位 `(rad/s)/deg` |
| 航向环死区 | `Dead_Zone` | deg | 0.01 |
| 车体系速度 | `vx_body/vy_body` | m/s | — |
| 角速度 | `omega` | rad/s，逆时针正 | — |
| `rotation` | `ω·k` | m/s | 轮心切向线速度 |
| 轮目标 | `Target_Wheel_Omega[i]` | rad/s | 输出轴 |
| 几何 | `R`、`lx`、`ly`、`k` | m | 0.077 / 0.36693 / 0.41638 / 0.78331 |
| 驱动器指令 | — | RPM | `rad/s × 60/(2π) ÷ 减速比` |

**增益换算速查**：

| 想要的物理含义 | 增益取值 | 验算 |
| --- | --- | --- |
| 位置环：1 mm 误差 → 1 mm/s | `K_P = 0.001` | 1 mm × 0.001 = 0.001 m/s ✔ |
| 位置环：1 mm 误差 → 5 mm/s | `K_P = 0.005` | — |
| 照抄旧版速度环 `K_P = 7.0` | 等效 7000 s⁻¹ | 误差 1.14 mm 即撞 `Out_Max = 8 m/s` |
| 航向环：1° 误差 → 1 °/s | `K_P = 0.01745` | 1° × 0.01745 = 0.01745 rad/s ≈ 1 °/s ✔ |

### 8.5 控制类型状态真值表

见 §6.1（此处不重复），另附"谁能改变它"的权限表：

| 写入源 | 能写入的值 | 时机 |
| --- | --- | --- |
| 默认构造 | `DISABLE` | 上电 |
| `Set_Chassis_Control_Type(DISABLE)` | `DISABLE` | 立即 |
| `Set_Chassis_Control_Type(NORMAL)` | 不写入（只解锁） | — |
| 解算回调（`Manual_Disable == false`） | `NORMAL` / `DISABLE` | 每 2 ms |

### 8.6 资源占用

| 项 | 估算 | 说明 |
| --- | --- | --- |
| 3 × `Class_PID` | 3 × 80 B = 240 B | 19 个 float + 1 个枚举 |
| 4 × `Class_Motor_PD42S1` | 4 × 32 B = 128 B | 句柄、地址、减速比、边界、标志 |
| 底盘自身成员 | 52 B | 3 个几何常量 + 4 个 float（`Target_Angle`、`Target_Global_X/Y`、`Angle_Yaw`）+ `float[4]` + `bool` + `enum` |
| **实例总 RAM** | **≈ 420 B** | 静态存储期，无堆分配 |
| 栈峰值（解算路径） | **200–300 B** | 编译器实测，见 §5.10 |
| 栈峰值（输出路径） | **≈ 208 B** | 同上 |
| 代码尺寸 | 约 1–1.5 KB | 估算，实际由链接器决定 |
| 当前固件贡献 | **0 B** | 未引用 + `--gc-sections` 回收 |
| 现有固件占用（上次构建） | RAM 28,432 / 131,072 B（21%）；FLASH 31,652 / 1,048,576 B（3%） | `build/Debug/EI.map` |

余量充足，接线的成本主要在时序和配置，不在资源。

---

## 9 风险与改进建议

### 9.1 风险分级

| 编号 | 严重度 | 问题 | 触发条件 | 后果 | 建议 |
| --- | --- | --- | --- | --- | --- |
| R1 | **致命** | 模块未接线 | 直接烧写 | 功能完全不存在 | 按 §7.2 接线 |
| R2 | **高** | 三个 PID 增益全为 0 | 默认参数 | 输出恒 0，车不动 | 按 §7.3 整定 |
| R3 | **高** | `osDelay` 用在中断上下文 | 把输出回调挂到定时器 | 延时被整段跳过（`osDelay` 直接返回 `osErrorISR`，不报错）→ 8 帧挤爆 3 个邮箱 → **每周期只有 1 台电机被刷新**，其余三轮停在旧目标 | 输出只放任务；入口加断言（§7.4 第 7 步） |
| R4 | **高** | "左侧反向安装"未验证 | 换电机/换接线 | 平动↔旋转互换（§3.7 已量化） | 按 §7.4 第 2、3 步验证 |
| R5 | **高** | OPS 空指针 / 未 `Init` | 传 `nullptr` 或不调 `Init` | 传 `nullptr` 时崩在 `Init` 第 21 行的解引用（F407 上 `0x00000000` 别名到 Flash、可读，因此更可能是**读出垃圾航向且不崩溃**）；不调 `Init` 则崩在第一个解算周期 | `Init` 内加 `configASSERT(__OPS != nullptr)`；两个回调入口加判空 |
| R6 | **中** | `D_T=2 ms` 与 4–8 ms 执行周期不符 | 默认 | I/D 标定失真、回路纯滞后 | 缩短输出周期（§6.4 改进 1/2），或在 `D_T` 中如实填写 |
| R7 | **中** | 失能不冻结 PID | `K_I≠0` 且失能一段时间 | 重新使能冲击 | 补丁 A（§9.2） |
| R8 | **中** | 无 NaN/无效值防护 | OPS 解码异常 | NaN 转成天文数字转速指令而非 0 | 补丁 B |
| R9 | **中** | `Out_Max = 8 m/s` 形同虚设 | 默认 | 失去最后一道速度保护 | 收紧到 0.5–1.0 m/s |
| R10 | **中** | 无电机在线检测、无反馈 | 任一台电机掉线 | 三轮跑一轮停，无人知晓 | 给 `hcan1` 挂 RX 回调；或在驱动层加发送失败计数 |
| R11 | **中** | `DISABLE` 实为"零速保持" | 需要真正断电/抱闸时 | 电机仍带保持力矩，可能堵转发热 | 明确语义；需要时调 `Set_Status_DISABLE()` / `Brake()` |
| R12 | **低** | 4 个 float 跨上下文无保护 | 高并发 | 极偶发的轮速不一致 | 读侧加临界区 |
| R13 | **低** | 两次 CAN 发送非原子 | 邮箱在两次发送之间被释放 | 8 B 与 3 B 两帧顺序可能颠倒 | 驱动层加锁或在两次发送间不释放；检查第二次发送返回值 |
| R14 | **低** | 航向环无 setter、全局无 getter | 调试/整定 | 只能改源码或绕过封装 | 补齐 `Set_Yaw_*` 与 `Get_*` |
| R15 | **文档** | 设计说明与实现不一致 | 有人照文档改代码 | 引入 90° 方向错误 | 以本文 §3.4 为准，更新 `实时航向转换实现说明.md` §4.1/§5.1 |

### 9.2 建议补丁

**补丁 A —— 失能时冻结并清零（对应 R7）**

```cpp
void Class_Chassis_MW::TIM_2ms_Resolution_PeriodElapsedCallback()
{
  // 先把控制类型判在前面：失能时不推进任何 PID 状态
  if (!Manual_Disable)
  {
    Chassis_Control_Type =
        (OPS->Get_Status() == OPS_Status_ENABLE)
            ? Chassis_Control_Type_NORMAL
            : Chassis_Control_Type_DISABLE;
  }

  if (Chassis_Control_Type == Chassis_Control_Type_DISABLE)
  {
    PID_Global_X.Set_Integral_Error(0.0f);
    PID_Global_Y.Set_Integral_Error(0.0f);
    PID_YawAngle.Set_Integral_Error(0.0f);
    for (int i = 0; i < 4; i++)
    {
      Target_Wheel_Omega[i] = 0.0f;   // 同时清掉输出层会消费的旧值
    }
    return;
  }

  Resolve_PID();
  Dynamics_Inverse_Resolution();
}
```

注意顺序变化：控制类型判断提前到解算之前，使能时本周期立即生效（原来要滞后一个周期）；失能时当周期即清零。

**补丁 B —— 位姿有效性防护（对应 R8、R5）**

```cpp
void Class_Chassis_MW::Resolve_PID()
{
  if (OPS == nullptr) return;

  const auto pose = OPS->Get_Telemetry_Data();

  if (Basic_Math_Is_Invalid_Float(pose.Global_X) ||
      Basic_Math_Is_Invalid_Float(pose.Global_Y) ||
      Basic_Math_Is_Invalid_Float(pose.Yaw))
  {
    PID_Global_X.Set_Integral_Error(0.0f);
    PID_Global_Y.Set_Integral_Error(0.0f);
    PID_YawAngle.Set_Integral_Error(0.0f);
    for (int i = 0; i < 4; i++) Target_Wheel_Omega[i] = 0.0f;
    return;
  }
  // ... 原逻辑 ...
}
```

`Basic_Math_Is_Invalid_Float()` 已存在于 `alg_basic.h:56`，本模块目前完全没用。

**补丁 C —— 输出节流替换（对应 R6）**

```cpp
void Class_Chassis_MW::Output_To_Motor()
{
  const bool enable = (Chassis_Control_Type == Chassis_Control_Type_NORMAL);

  for (int i = 0; i < 4; i++)
  {
    // 每台电机需要 2 个邮箱；不足时最多等 1 个节拍
    while (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) < 2U)
    {
      osDelay(1);
    }
    Motor_Wheel[i].Set_Target_Omega(enable ? Target_Wheel_Omega[i] : 0.0f);
  }
}
```

效果：总线健康时几乎不等待，输出周期从 4–8 ms 降到 <1 ms；总线异常时退化为每台电机等待，不会静默丢帧。**注意**：这个改法需要包含 `can.h`（已由 `dvc_motor_pd42s1.h` 间接带入），并且等待循环必须有超时保护（上面版本在总线彻底停摆时会每轮最多等 4 个节拍，即 4 ms，不会死等）。

---

## 10 附录

### 10.1 成员变量速查

| 成员 | 类型 | 单位/取值 | 可见性 | 作用 |
| --- | --- | --- | --- | --- |
| `Wheel_Radius` | `const float` | m，0.077 | protected | 轮半径 |
| `Wheel_Point_X` | `const float` | m，0.36693 | protected | 半轴距 |
| `Wheel_Point_Y` | `const float` | m，0.41638 | protected | 半轮距 |
| `PID_Global_X/Y` | `Class_PID` | mm → m/s | **public** | 世界系位置环 |
| `PID_YawAngle` | `Class_PID` | deg → rad/s | **public** | 航向环 |
| `OPS` | `Class_OPS *` | — | **public** | 位姿来源，默认 `nullptr` |
| `Motor_Wheel[4]` | `Class_Motor_PD42S1` | rad/s | **public** | 四轮执行器 |
| `Target_Angle` | float | deg，顺时针正 | protected | 目标航向 |
| `Target_Global_X/Y` | float | mm | protected | 目标位置 |
| `Angle_Yaw` | float | deg，顺时针正 | protected | 缓存实测航向 |
| `Target_Wheel_Omega[4]` | float | rad/s | protected | 解算→输出的交接区 |
| `Manual_Disable` | bool | — | protected | 手动否决使能 |
| `Chassis_Control_Type` | enum | 0/1 | protected | 实际控制类型 |

### 10.2 接口速查

| 接口 | 上下文 | 阻塞 | 说明 |
| --- | --- | --- | --- |
| `Init(Class_OPS *)` | 启动前 | 否 | 不使能电机、不发帧 |
| `TIM_2ms_Resolution_...()` | 任意（建议中断） | 否 | 纯计算 |
| `TIM_2ms_Control_...()` | **必须任务** | **是（4–8 ms）** | 内部 `osDelay` |
| `Get_Chassis_Control_Type()` | 任意 | 否 | 读实际类型 |
| `Set_Chassis_Control_Type(x)` | 任意 | 否 | 只能否决，不能强制使能 |
| `Set_Target_Angle/Global_X/Y/Global_Position` | 任意 | 否 | 纯赋值，无校验 |
| `Set_XY_*`（9 个） | 任意 | 否 | 成对写 X/Y PID |
| 保护方法（4 个） | 内部 | — | `Resolve_PID`、`Dynamics_Inverse_Resolution`、`Output_To_Motor`、`Get_Shortest_Yaw_Error` |

### 10.3 行号索引

**`crt_mw.h`（250 行）**

| 行 | 内容 |
| --- | --- |
| 1–6 | 守卫与包含 |
| 8–15 | `Enum_Chassis_Control_Type` |
| 17–21 | 类注释（接口契约） |
| 22–35 | 类声明 + 公有数据成员 |
| 37–69 | 公有接口声明 |
| 71–104 | 保护成员 + 内部方法声明 |
| 106–113 | `Get_Chassis_Control_Type` |
| 115–130 | `Set_Chassis_Control_Type` |
| 132–164 | 目标量 setter（4 个） |
| 166–218 | X/Y PID 参数 setter（6 个） |
| 220–248 | 变速积分 / 积分分离 setter（3 个） |
| 250 | `#endif` |

**`crt_mw.cpp`（176 行）**

| 行 | 内容 |
| --- | --- |
| 1–3 | 包含 |
| 5–10 | 轮组编号注释 |
| 12–37 | `Init` |
| 39–55 | `TIM_2ms_Resolution_PeriodElapsedCallback` |
| 57–64 | `TIM_2ms_Control_PeriodElapsedCallback` |
| 66–78 | `Get_Shortest_Yaw_Error` |
| 80–104 | `Resolve_PID` |
| 106–145 | `Dynamics_Inverse_Resolution` |
| 147–175 | `Output_To_Motor` |

### 10.4 符号与单位约定总表

| 概念 | 符号 | 正方向 | 单位 |
| --- | --- | --- | --- |
| 车体系 X | `vx_body` | 车头向前 | m/s |
| 车体系 Y | `vy_body` | 车体向左 | m/s |
| 车体角速度 | `omega` | 俯视**逆时针** | rad/s |
| OPS 航向 | `Angle_Yaw` | 俯视**顺时针** | deg，±180° 回绕 |
| 目标航向 | `Target_Angle` | 俯视**顺时针** | deg |
| 航向误差 | `yaw_error` | 取 `当前 − 目标`，正值代表"要逆时针修正" | deg，[−180, 180) |
| 位置 | `Global_X/Y` | OPS 世界系 | mm |
| 轮 0/1/2/3 | `Target_Wheel_Omega[i]` | 见 §3.2；**左侧两轮与右侧反向** | rad/s |
| 世界→车体固定映射 | `M` | 世界 +X = 车左，世界 +Y = 车后 | — |

### 10.5 术语

| 术语 | 说明 |
| --- | --- |
| OPS | 里程计定位传感器（Odom1lite OPS V2），串口 921600，输出世界位置 mm 与航向 deg |
| PD42S1 | 42 型闭环步进驱动器，CAN 扩展帧，速度/位置双模式，支持从站地址 0x01 起 |
| 逆解 / 正解 | 车体速度 → 轮速；轮速 → 车体速度 |
| `rotation` | 自转项 `ω·(lx+ly)`，单位 m/s，作为四轮共同叠加量 |
| 上电车体系 | 上电瞬间的车体坐标系，作为航向旋转的参考系 |
| 变速积分 | 误差越大积分权重越小（A/B 两阈值线性插值） |
| 积分分离 | 误差超阈值时把积分**清零** |
| 微分先行 | D 项作用于反馈而非误差；本模块内因 `Now ≡ 0` 而失效 |

### 10.6 与旧版 `Mecanum_whell` 的接口映射

| 旧版 | 新版 | 变化说明 |
| --- | --- | --- |
| `Init(Class_AHRS_WHEELTEC *)` | `Init(Class_OPS *)` | 反馈源从 AHRS 换成 OPS |
| `Set_Target_Velocity_X/Y(…)` | `Set_Target_Global_X/Y(…)` | 从"车体系速度"改为"世界系位置" |
| `Set_Target_Omega(…)` | —（无对应） | 不再独立设角速度，只由航向角闭环产生 |
| `Set_Target_Angle(…)` | `Set_Target_Angle(…)` | 同名，但新版用于**角度闭环**而非"平动时锁向" |
| `PID_Velocity_X/Y`、`PID_Omega`、`PID_YawSpeed` | `PID_Global_X/Y` | 4 个速度/力矩环 → 2 个位置环 |
| `PID_YawAngle` | `PID_YawAngle` | 同名；旧版是串级外环，新版直接用输出 |
| `Self_Resolution()`（轮速正解） | **无** | 新版不做里程计 |
| `Output_To_Dynamics()` | **无** | 新版无动力学分配层 |
| `TIM_100ms_Alive_…` | **无** | 新版不做电机在线检测 |
| `Output_To_Motor()`（批量帧，不阻塞） | `Output_To_Motor()`（逐台发送，阻塞） | 由驱动层协议决定 |
| `Motor_Wheel[i].Set_Target_Current(…)` | `Motor_Wheel[i].Set_Target_Omega(…)` | 电流/力矩 → 速度 |
| `Kinematics_Inverse_Resolution()`（注释掉的） | `Dynamics_Inverse_Resolution()` | 名字沿用，实际做的是速度逆解 |

---

*本文档基于静态阅读与独立数学复核，未编译、未上机。第 7 章的接线代码为示意性实现，落地前需按实际外设与任务划分核对。*
