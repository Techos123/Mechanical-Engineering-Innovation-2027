# 麦克纳姆轮底盘 Mecanum_for_42 控制模块：架构与逐行代码详解

> **文件布局（2026-11-23 另存）**：本修订版以独立文件保存，未覆盖任何原文件。
> - 新实现：`Code/App/Chassis/Mecanum_for_42/crt_mw_v2.cpp` / `crt_mw_v2.h`
> - 旧实现：`Code/App/Chassis/Mecanum_for_42/crt_mw.cpp` / `crt_mw.h`（原路径，工程当前编译的仍是它）
> - 新文档：`.doc/麦克纳姆轮底盘Mecanum_for_42模块架构与逐行详解_v2.md`（本文）
> - 旧文档：`.doc/麦克纳姆轮底盘Mecanum_for_42模块架构与逐行详解.md`
>
> 文中所有 `crt_mw.cpp:NN` / `crt_mw.h:NN` 行号均指 **v2 文件**。要启用新版：把 `crt_mw_v2.cpp` / `crt_mw_v2.h` 的内容覆盖到 `crt_mw.cpp` / `crt_mw.h` 后重新编译即可（`CMakeLists.txt` 已按原文件名登记，无需改构建脚本）。

> 讲解对象：`Code/App/Chassis/Mecanum_for_42/crt_mw.h`（281 行）与 `Code/App/Chassis/Mecanum_for_42/crt_mw.cpp`（218 行）。
> 文档日期：2026-11-17；**修订日期：2026-11-23（第 2 版）**。
> 工程位置：`D:/EI`，STM32F407VGT6 + FreeRTOS（CMSIS-RTOS2 封装）+ HAL，C++17，`-ffunction-sections -fdata-sections -Wl,--gc-sections`。
> 核对方式：只读静态阅读 + 独立数学复核（坐标链与逆解全链路数值往返、量纲与时间预算、CAN 带宽核算）+ 编译验证（`Debug` preset 构建通过）。**未上机。**

## 修订记录（2026-11-23）

底盘实车标定后确认了三条与旧文档冲突的硬件事实，本版据此重做了坐标变换与运动学解算：

| 编号 | 已确认的事实 | 旧文档/旧代码的假设 | 本版改动 |
| --- | --- | --- | --- |
| ① | 电机**逆时针为正**（从各自轮外侧看） | 隐含"左侧两轮正转 = 车轮后滚" | 新增 `Motor_Direction[4]`，右轮取反 |
| ② | 轮组实际编号 `1[0] 4[3] / 2[1] 3[2]`，`a` 为从机地址、`b` 为数组下标 | 注释写成物理车号，地址与下标对应关系靠猜 | 注释与地址表改正，下标 ↔ 角色固定为 0=左前、1=左后、2=右后、3=右前 |
| ③ | 前进 → OPS `X` 变负；左移 → OPS `Y` 变正 | "OPS +X 向左、+Y 向后"（差一个 90° 旋转） | 固定映射改为 `vx0 = −vx_world`、`vy0 = +vy_world` |

结果是：**世界系 → 车体系不再是纯旋转，而是一个反射（行列式 −1）**；四轮逆解的公式本身（前滚为正）不变，但输出到电机前要按左右镜像再取一次符号。两条最关键的符号都收敛成了源码顶部的两个常量，见 §3.2、§3.3、§3.4。

---


## 目录

- 0 结论摘要
- 1 模块概览（定位、文件、依赖、外部契约、关键设计决定）
- 2 系统架构（分层、生命周期、运行上下文、数据流、状态机、双回调结构、同族对比）
- 3 运动学与坐标变换（轮序、电机极性、逆解矩阵、世界→车体、量纲、数值示例、失效模式、正解）
- 4 `crt_mw.h` 逐行讲解（1–281 行）
- 5 `crt_mw.cpp` 逐行讲解（1–218 行）
- 6 关键机制专讲（失能模型、航向 PID 写法、快照、CAN 节流、双周期、积分冻结、并发）
- 7 集成与接线（当前状态、接线代码、整定顺序、上机自检清单）
- 8 静态验证与数据（往返复核、积分复核、时间带宽预算、量纲表、状态真值表、资源占用）
- 9 风险与改进建议（分级表 + 补丁片段）
- 10 附录（成员速查、接口速查、行号索引、符号约定、术语、旧版 API 映射）

阅读建议：只想快速上手看第 0、3、7 章；要改代码看第 4、5、9 章；要核对数学看第 3、8 章。

---

## 0 结论摘要

| 维度 | 结论 |
| --- | --- |
| 代码规模 | 头文件 281 行：1 个枚举、1 个类、15 个 inline 接口、8 个非 inline 成员函数；源文件 218 行：7 个函数实现 + 2 组文件级常量 |
| 控制结构 | 三级串联：OPS 世界系位置 PID × 2 + 航向 PID × 1 → **世界→车体（固定映射 + 实时旋转）** → 麦克纳姆逆解 → 左右电机极性 → 4 台 PD42S1 速度模式 |
| 唯一反馈源 | OPS 里程计（世界位置 + 航向）。**不读**电机编码器、**不用** IMU、**没有**轮式里程计 |
| 数学自洽性 | 坐标链与逆解已按实车约定重做；世界速度→车体→四轮→正解的数值往返最大偏差 **3.3e-16**。两条硬件符号（OPS 航向、电机极性）收敛为两个常量，各有一项一遍即可确认的测试 |
| 状态机 | 两级：`Manual_Disable` 锁存 + OPS 在线状态 → 实际控制类型；调用方只能"否决使能"，不能"强制使能"。**注意 `Chassis_Control_Type` 的成员默认值当前是 `NORMAL`**（§6.1） |
| 时序 | 解算回调纯计算（估 15–30 µs，可进中断）；输出回调含 4×`osDelay(3)`，实占 8–12 ms；组合根每次循环还先调一次 `Start_Motor`（再 4×`osDelay(3)`），实际输出周期 16–24 ms，与 PID 的 `D_T = 2 ms` 相差近一个数量级 |
| 接入状态 | **已接线**：`robot.cpp:20` 实例化、`robot.cpp:137` 初始化、两个任务分别驱动解算与输出（§7.1） |
| 参数状态 | `Init` 里三个 PID 的 P/I/D/F 仍全为 0，但组合根已通过 Synex 在线写入 `kp/ki/kd`；未写入时输出恒为 0 |
| 外部依赖 | `Class_OPS`（世界位姿）、`Class_PID`（算法）、`Class_Motor_PD42S1`（执行器） |
| 主要风险 | 符号约定（电机 OPS 各一处，未逐项上机验证）、失能不冻结 PID、2 ms/16–24 ms 周期错配、`osDelay` 误入中断导致静默丢帧、OPS 空指针与 NaN 无保护、无电机在线检测 |
| 接口不对称 | 有 X/Y PID 的全套 setter，**没有**航向 PID 的 setter；有 `Get_Chassis_Control_Type`，**没有**任何目标量/反馈量的 getter |

**一句话总结**：这是一个"世界系全闭环"的麦克纳姆底盘控制器——把 OPS 的绝对位姿变成世界系速度，再经**一个固定轴向映射、一次实时航向旋转、一次麦轮逆解、一次左右镜像极性**变成四轮角速度。代码量小、职责边界清楚，复用 `Class_PID` 和 `Class_Motor_PD42S1` 两块现成积木。最容易踩的两个坑是**时序**（阻塞式输出撞 2 ms 解算）和**符号**（电机极性、OPS 航向、OPS 轴向三者必须同时正确）；本版把后两者收敛成两个常量并给了验证步骤。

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
| `crt_mw.h` | 281 | 坐标与符号约定总说明、控制类型枚举、`Class_Chassis_MW` 声明、全部 getter/setter 的 inline 实现、几何常量与内部状态 |
| `crt_mw.cpp` | 218 | 轮组编号、`OPS_Yaw_Direction`/`Motor_Direction` 常量、初始化、2 ms 解算（PID + 坐标变换 + 逆解 + 极性换算）、输出到电机、最短航向误差 |

两个文件合计 499 行，其中**真正的算法逻辑只有约 60 行**（`Resolve_PID` + `Dynamics_Inverse_Resolution`），其余是接口外壳和初始化。这是典型的"薄控制器"写法。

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
│         —— 已实例化并挂接两个任务（robot.cpp:20/137/199-220）  │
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
2. **两级坐标拆分。** 第一级是"OPS 轴向 → 上电车体轴"的**固定映射**（`vx_zero = -vx_world; vy_zero = vy_world;`），第二级是每 2 ms 跟随实时航向的旋转矩阵。两者分离后，重装 OPS（轴向变了）只需要改第一级；航向零点变了只需要重新上电。注意第一级是一个**反射**（行列式 −1），不是旋转——这是 OPS 的 X/Y 相对车体前后/左右成镜像的必然结果，见 §3.4。
3. **两个回调分离。** 解算（纯计算、2 ms 精确、可进中断）+ 输出（必须任务、会阻塞）。这一拆分是整个模块最重要的结构决定，见 §2.6。
4. **手动失能锁。** 调用方只能"否决使能"，不能"强制使能"；使能权最终归 OPS 在线状态。安全上合理，但调试时会"莫名其妙不动"，见 §6.1。
5. **航向环复用 `Class_PID` 的"误差当目标、0 当反馈"写法。** 省掉一个包装类，但带来了 D 项陷阱，见 §6.2。
6. **执行器走速度模式。** PD42S1 虽是闭环步进，但底盘把位置环放在 MCU 侧，电机只做速度环。这样换电机只改驱动层，代价是丢掉了驱动器内部的位置环精度。

---

## 2 系统架构

### 2.1 分层与调用方向

调用方向是严格单向的：应用层 → 控制层 → 算法/设备层 → 驱动层。控制层**不**向上回调，也**不**直接操作寄存器。

```text
调用方（robot.cpp 的两个任务）  本模块                      被调用方
──────────────────────────       ────────────────           ─────────────────────────
Chassis_ResolutionTask（2 ms）→ TIM_2ms_Resolution_... ──► OPS::Get_Telemetry_Data
                                                      Class_PID::TIM_Calculate ×3
                                                      Dynamics_Inverse_Resolution
                                                        ├─ arm_cos_f32 / arm_sin_f32
                                                        └─ Motor_Direction 极性换算

Chassis_ControlTask            → Control_PeriodElapsedCallback ──► Output_To_Motor
                                                        └─ Motor[i].Set_Target_Omega
                                                             └─ CAN_Transmit_Data ×2
```

### 2.2 对象生命周期

```text
[静态存储期]  robot.cpp:20 定义全局对象 Class_Chassis_MW Chassis;
      │
      ▼
[Init]        Chassis.Init(&ops)          （robot.cpp:137）
               ├─ 绑定 OPS 指针
               ├─ 读 1 次 OPS 航向 → Angle_Yaw，并令 Target_Angle = Angle_Yaw（锁住当前朝向）
               ├─ 写 3 个 PID 参数（全 0，之后由 Synex 在线写入 kp/ki/kd）
               └─ 写 4 台电机参数（hcan1, 地址 0x01–0x04, 减速比 1.0, 加速度档 0）
               注意：这里**不发任何 CAN 帧、不使能电机、不读反馈**
      │
      ▼
[运行]        Chassis_ResolutionTask 每 2 ms 解算一次
              Chassis_ControlTask 每轮先 Start_Motor()（4×osDelay(3)）再 Output_To_Motor()（4×osDelay(3)）
              输出周期实际 16–24 ms，与解算周期不同步（见 §6.5）
      │
      ▼
[结束]        无析构、无停止接口。要停只能把控制类型置 DISABLE
```

生命周期上有一个隐含约束：`Init` 必须在 OPS 已经开始接收数据**之后**调用，否则 `Get_Angle_Yaw()` 返回 0，初始目标航向就被锁成 0°，上电后车会先"试图转向 0°"。这一点头文件注释没有写。

### 2.3 运行上下文与竞态面

| 接口 | 必须的上下文 | 依据 | 放错的后果 |
| --- | --- | --- | --- |
| `TIM_2ms_Resolution_PeriodElapsedCallback` | **任意**（中断或任务） | 纯计算，无阻塞调用 | 放任务会被抢占，2 ms 抖动变大 |
| `Control_PeriodElapsedCallback` | **必须 RTOS 任务** | 内部 `osDelay(3)` × 4 | 放中断 → `osDelay` 立即返回 `osErrorISR`（不阻塞、不报错）→ 8 帧连发挤爆 3 个邮箱 → **每周期只有 1 台电机被刷新**，静默失效 |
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
                 ┌──────────── 每 2 ms（Chassis_ResolutionTask） ────────────┐
                 │                                                          │
OPS 遥测快照 ────┼─► pose = Get_Telemetry_Data()                            │
(mm, deg)        │        │                                                 │
                 │        ├─► Angle_Yaw = pose.Yaw                          │
                 │        │        │                                       │
                 │        │        ├─► yaw_error = OPS_Yaw_Direction        │
                 │        │        │              ×fmod 归化(当前−目标)      │
                 │        │        └─► PID_YawAngle → omega [rad/s]         │
                 │        │                                                 │
                 │        ├─► PID_Global_X → vx_world [m/s]                │
                 │        └─► PID_Global_Y → vy_world [m/s]                │
                 │                 │                                       │
                 │                 ▼                                       │
                 │        固定映射: vx0 = −vx_w, vy0 = +vy_w               │
                 │                 │                                       │
                 │                 ▼                                       │
                 │        R(ψ): [vx_body;vy_body] = R(ψ)·[vx0;vy0]         │
                 │                 │                                       │
                 │                 ▼                                       │
                 │        rot = omega·(lx+ly)                              │
                 │        四轮“前滚为正”逆解 → wheel_forward[4]            │
                 │                 │                                       │
                 │                 ▼                                       │
                 │        Motor_Direction[i] 极性换算 → Target_Wheel_Omega │
                 └─────────────────┬───────────────────────────────────────┘
                                   │ （共享数组，无锁）
                 ┌─────────────────▼───────────────────────────────────────┐
                 │ 每轮（Chassis_ControlTask，实际 16–24 ms）              │
                 │  Start_Motor()：4×Set_Status_ENABLE，每台 osDelay(3)    │
                 │  switch (Chassis_Control_Type)                          │
                 │   DISABLE → 四轮 Set_Status_DISABLE，每台 osDelay(3)    │
                 │   NORMAL  → 四轮 Set_Target_Omega，每台 osDelay(3)      │
                 │        └─► 每台电机 2 帧 CAN（8 B + 3 B）               │
                 └─────────────────────────────────────────────────────────┘
```

### 2.5 控制状态机

状态只有两个，但**转换有两个来源**：

```text
                   ┌──────────────────────────────┐
     上电 ─────────►│  Chassis_Control_Type 成员    │
                   │  默认 NORMAL（见下）           │
                   └───────┬──────────────▲───────┘
       OPS 在线 &&        │              │ OPS 离线
       Manual_Disable=0   │              │ 或 Set(DISABLE)
                          ▼              │
                   ┌──────────────────────┴───────┐
                   │  NORMAL                      │
                   │  输出：Target_Wheel_Omega[4]  │
                   └──────────────────────────────┘
```

> ⚠ **成员默认值是 `NORMAL`**（`crt_mw.h:124-125`），不是旧文档写的 `DISABLE`。含义是：只要 `Manual_Disable == false`，OPS 一上线底盘就自动使能，并且立即朝 `Target_Global_X/Y = 0` 冲。若安全策略要求"必须显式启动"，应在 `Robot_Init` 里先调一次 `Set_Chassis_Control_Type(DISABLE)`，或把成员默认值改回 `DISABLE`。

转换规则（`crt_mw.cpp:67-80` + `crt_mw.h:151-161`）：

| OPS 状态 | `Manual_Disable` | 下个解算周期的实际类型 | 生效时机 |
| --- | --- | --- | --- |
| 在线 | `false` | `NORMAL` | 下一个 2 ms 解算周期；输出层再滞后一个输出周期（最多 16–24 ms） |
| 离线 | `false` | `DISABLE` | 同上 |
| 任意 | `true` | `DISABLE` | **立即**（`Set_Chassis_Control_Type(DISABLE)` 同步置位） |

### 2.6 为什么把解算和输出拆成两个回调

三个理由，按重要性排序：

1. **`osDelay` 只能出现在任务里。** 输出需要节流（见 §6.4），节流就要阻塞，阻塞就不能进中断。于是输出必须独立成任务调用。
2. **PID 的 `D_T` 需要精确 2 ms。** 一旦解算里混入 16–24 ms 的阻塞，`D_T = 0.002` 就与真实积分/微分时间脱节，I/D 项全部失真。
3. **故障隔离。** 输出卡住（CAN 总线停摆、邮箱满）不应连带把姿态解算也卡住。

代价是引入了一次跨上下文的数据交接（`Target_Wheel_Omega[4]`），以及两个回调的**调用方必须自己保证节奏**——模块内部没有任何节拍管理。

### 2.7 与同族底盘模块的对比

| 模块 | 文件 | 反馈源 | 控制量 | 执行器 | 坐标处理 | 在线检测 |
| --- | --- | --- | --- | --- | --- | --- |
| `Mecanum_whell` | `Chassis/Mecanum_whell/crt_mw.*`（未编译） | AHRS（yaw）+ 轮式里程计 | 电流/力矩 | DJI M3508 + C620 | 车体系，无世界系位置环 | 有 `TIM_100ms_Alive` |
| `Four_whell` | `Chassis/Four_whell/crt_fw.*`（未编译） | 外部注入的姿态反馈结构体 | 速度 + 航向 | DJI C620 | 车体系 | 有 |
| `Stellring_Whell` | `Chassis/Stellring_Whell/crt_sw.*`（未编译） | 转向 + 驱动双环 | 速度 + 转向角 | 舵轮 | 车体系 | 有 |
| **`Mecanum_for_42`** | `Chassis/Mecanum_for_42/crt_mw.*`（**唯一编译**） | **OPS 世界位姿** | **世界系位置 → 车体系速度** | **PD42S1 步进（速度模式）** | **固定映射 + 实时旋转 + 左右极性** | **无**（依赖 OPS 状态间接判断） |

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
| 输出节流 | `Set_Target_Current` 无阻塞（批量帧） | `osDelay(3)` × 4 | 由驱动层协议决定，见 §6.4 |
| 里程计 | 有（`Self_Resolution`） | 无 | 需要时可直接搬旧版公式，见 §3.8 |

旧版的三条正解公式（`Mecanum_whell/crt_mw.cpp:97-101`）与新版的**物理轮速**（前滚为正）逆解互为精确逆，与电机极性无关——极性是在最后一步 `Motor_Direction` 才引入的。这一点在 §8.1 用数值验证。

---

## 3 运动学与坐标变换

这一章是全文的数学核心。**代码里的符号约定不能靠读注释确定，只能靠"实测事实 + 推导"确定。** 本版依据实车确认的三条事实重做：

| 事实 | 含义 | 落地位置 |
| --- | --- | --- |
| 电机从各自轮外侧看逆时针为正 | 左轮正转 = 前滚；右轮正转 = 后滚 | `Motor_Direction[4]`（`crt_mw.cpp:29-34`） |
| `1[0] 4[3] / 2[1] 3[2]`，`a`=地址、`b`=下标 | 0=左前、1=左后、2=右后、3=右前，地址依次 1–4 | `Init` 的地址 + 文件头注释 |
| 前进 `X↓`、左移 `Y↑` | 车体 +X = OPS −X；车体 +Y = OPS +Y | `vx_zero / vy_zero`（`crt_mw.cpp:146-147`） |

### 3.1 轮序、地址与车体系

源文件开头的注释（`crt_mw.cpp:5-11`）：

```text
 * @brief 轮组编号：a[b] 中 a 为 CAN 从机地址，b 为数组下标
 *        1[0] 4[3]
 *        2[1] 3[2]
 *        俯视图，上排为车头：0=左前、1=左后、2=右后、3=右前。
 *        车体系：前 X、左 Y、上 Z，绕 +Z 逆时针为正。
```

记号含义：`a[b]` 中 `a` 是 PD42S1 的 CAN 从站地址，`b` 是 `Motor_Wheel[]` 的数组下标。`Init` 中按下标顺序写死地址 `0x01 + i`，与图完全一致，因此：

| 数组下标 | 位置 | 标准角色 | CAN 从站地址 | 电机轴指向（车体系） |
| --- | --- | --- | --- | --- |
| 0 | 左前 | **FL** | 0x01 | +Y（车体左） |
| 1 | 左后 | **RL** | 0x02 | +Y |
| 2 | 右后 | **RR** | 0x03 | −Y（车体右） |
| 3 | 右前 | **FR** | 0x04 | −Y |

> 剩下一个无法从源码证明的前提：**注释图的上排是车头**。若实车装反（上排是车尾），横移与自转都会反向，判别方法见 §3.7。

车体系（右手系）：`+X` 向前、`+Y` 向左、`+Z` 向上。绕 `+Z` 的**逆时针**旋转为正角速度。

### 3.2 电机正方向与"车轮前滚"

逆解公式天然使用**"车轮前滚为正"**这个物理量，而驱动器接收的是**电机正方向**的角速度。两者之间差一个"左右镜像"的符号：

| 位置 | 电机轴单位向量 `a` | 电机正转（从轴伸端看逆时针） | 车轮效果 |
| --- | --- | --- | --- |
| 左轮 | +Y | 角速度 `ω = +ω_m·(+Y)` | 地面反推车体**向前**，即前滚 |
| 右轮 | −Y | 角速度 `ω = +ω_m·(−Y)` | 地面反推车体**向后**，即后滚 |

推导：车轮中心速度 `v = ω × (0, 0, R)`（接触点为瞬心）。左轮 `ω_m·Ŷ × R Ẑ = +ω_m R X̂`（车体向前）；右轮 `ω_m·(−Ŷ) × R Ẑ = −ω_m R X̂`（车体向后）。因此

```text
电机指令 = Motor_Direction[i] · 车轮前滚角速度
Motor_Direction = [ +1, +1, −1, −1 ]        // 下标 0(左前) 1(左后) 2(右后) 3(右前)
```

这就是 `crt_mw.cpp:29-34`。**若实测四个轮子的转向与"逆时针为正"整体相反（例如把观察侧弄反了），把四个符号同时取反**；只改一侧会造成"平动 ↔ 旋转互换"。

### 3.3 逆解矩阵（车轮前滚为正）

`crt_mw.cpp:165-170` 的四条式子：

```text
rotation = omega · (lx + ly)                 lx = 0.150 m, ly = 0.150 m, R = 0.0375 m
w[0] = ( vx − vy − rotation) / R             // 左前 FL
w[1] = ( vx + vy − rotation) / R             // 左后 RL
w[2] = ( vx − vy + rotation) / R             // 右后 RR
w[3] = ( vx + vy + rotation) / R             // 右前 FR
```

`w[i]` 是第 i 个轮子**前滚**的角速度，公式就是教科书的麦克纳姆逆解，没有额外符号。写成符号矩阵：

| 下标 | 角色 | vx | vy | ω | 含义 |
| --- | --- | --- | --- | --- | --- |
| 0 | FL | + | − | − | 前进正转；左移反转；逆时针自转反转 |
| 1 | RL | + | + | − | 前进正转；左移正转；逆时针自转反转 |
| 2 | RR | + | − | + | 前进正转；左移反转；逆时针自转正转 |
| 3 | FR | + | + | + | 前进正转；左移正转；逆时针自转正转 |

三条可直接读出的结构性事实：

- **`vx` 列**：四轮全 `+` → 前进时四轮都前滚，符合直觉。
- **`vy` 列**：`{0,2}` 同号、`{1,3}` 同号，两组相反 → **对角线配对**，正是麦轮横移的正确模式（左移时左前、右后反转，左后、右前正转）。
- **`ω` 列**：左侧两轮 `−`、右侧两轮 `+` → 逆时针自转时左轮后滚、右轮前滚，符合右手定则。

**叠加 §3.2 的极性后，最终下发到电机的符号是：**

| 运动 | 电机指令符号 `[0,1,2,3]` |
| --- | --- |
| 前进 `vx > 0` | `+, +, −, −` |
| 左移 `vy > 0` | `−, +, +, −` |
| 逆时针自转 `ω > 0` | `−, −, −, −` |

> 对照旧版：旧代码的指令符号是 `vx` 时 `−,−,+,+`，相当于把"左侧两轮反向"写进了公式。本版把左右差异显式收进 `Motor_Direction`，公式恢复为教科书形式，**改电机接线/换驱动器时只改一个数组**。
>
> 旧版物理轮速 = 旧指令 ×（左 −1、右 +1），恰好等于本节的标准公式；所以这次改的是"极性表达方式 + 极性本身"，不是逆解结构。这一点在 §8.1 用数值验证。

### 3.4 世界系 → 车体系

这一步分两级，并且**不能用单一旋转矩阵描述**——因为 OPS 的 X/Y 轴相对车体前后/左右是**镜像**关系。

**事实（实车实测）**：上电零位下，推车前进使 `Global_X` 减小，推车左移使 `Global_Y` 增大。即

```text
车体 +X（前） = OPS −X
车体 +Y（左） = OPS +Y
```

于是"上电车体系"下的速度分量是

```text
vx_zero = −vx_world              M = [ −1   0 ]
vy_zero = +vy_world                  [  0  +1 ]
```

`M` 的行列式是 **−1**，是一个**反射**而不是旋转：`(车体前, 车体左)` 是右手系，而 `(−X_world, +Y_world)` 在 OPS 坐标系里构成左手系。这不是笔误，而是 OPS 自身轴向约定的直接结果，也意味着**任何只写一个 `R(ψ)` 的实现都不可能同时满足前进/左移/航向三个方向**。

**第二级：上电车体系 → 当前车体系（实时旋转）。** 设 OPS 航向为 `ψ`（俯视顺时针为正）。车体相对上电姿态顺时针转了 `ψ`，则同一个物理矢量在新坐标系下的分量要反向旋转 `ψ`（逆时针）：

```text
R(ψ) = [  cos ψ   −sin ψ ]
       [  sin ψ    cos ψ ]
```

**合成**：

```text
vx_body = c·vx_zero − s·vy_zero = −c·vx_world − s·vy_world
vy_body = s·vx_zero + c·vy_zero = −s·vx_world + c·vy_world
```

其中 `c = cos(ψ)`、`s = sin(ψ)`，`ψ` 取弧度。整体矩阵

```text
[ vx_body ]   [ −cos ψ   −sin ψ ] [ vx_world ]
[ vy_body ] = [ −sin ψ    cos ψ ] [ vy_world ]
```

行列式仍为 **−1**（反射前后保号），所以变换保模长：`vx_body² + vy_body² = vx_world² + vy_world²`。

**数值复核**（目标世界速度 `(1, 0)` m/s）：

| 当前 yaw ψ | 车体系速度 (vx_body, vy_body) | 含义（车体视角） |
| --- | --- | --- |
| 0° | (−1.0000, 0.0000) | 向**后** |
| 45° | (−0.7071, −0.7071) | 后右 |
| 90° | (0.0000, −1.0000) | 向**右** |
| 180° | (+1.0000, 0.0000) | 向**前** |
| −90° | (0.0000, +1.0000) | 向**左** |

读法：世界 `+X` 在 yaw = 0 时就是"车后"，所以 ψ = 0 时车体系速度是 `(−1, 0)`——这正是"前进使 X 减小"的另一种说法。

**为什么把航向符号单独拎出来。** 若实测 OPS 航向是逆时针为正，则 `s` 要整体取反，同时航向环的误差符号也要取反。两者共用 `OPS_Yaw_Direction`（`crt_mw.cpp:20`）：

```cpp
const float yaw_rad = OPS_Yaw_Direction * Angle_Yaw * BASIC_MATH_DEG_TO_RAD;
```

`+1` 表示俯视顺时针为正（当前默认）。**只改这一处，坐标变换和航向环一起变**，不会出现"变换对了、航向环反了"的半对状态。

对 73 个航向（−180°…180°）× 4 个世界速度做全链路往返（世界 → 车体 → 四轮 → 正解 → 世界），最大偏差 **3.33e-16**（浮点极限）。

### 3.5 量纲链

每一步的单位都闭合，这是本模块"看起来简单但容易改错"的地方：

| 环节 | 输入单位 | 输出单位 | 换算来源 |
| --- | --- | --- | --- |
| 位置 PID | mm（目标与反馈同为 mm） | **m/s** | 换算被吸收进增益 `K_P`，单位 `(m/s)/mm` |
| 航向 PID | deg（误差，死区也是 deg） | **rad/s** | 换算被吸收进增益 `K_P`，单位 `(rad/s)/deg` |
| 固定映射 `M` | m/s | m/s | 反射（行列式 −1），无量纲、保模长 |
| `R(ψ)` | m/s | m/s | 纯旋转（行列式 +1），无量纲、保模长 |
| `rotation = ω·(lx+ly)` | rad/s × m | **m/s** | 轮心处的切向线速度 |
| 逆解 `/R` | m/s ÷ m | **rad/s** | 轮边缘线速度 → 轮角速度 |
| `Class_Motor_PD42S1` | rad/s（输出轴） | RPM（电机轴） | `×Gearbox_Rate÷BASIC_MATH_RPM_TO_RADPS`，此处减速比 1.0 |

两个容易踩的换算细节：

- 位置 PID 的 `K_P` 若按"每 1 mm 误差产生 1 mm/s"（即 1 s⁻¹）设定，数值必须是 **0.001**；若照抄旧版速度环的 7.0、15.0，则相当于 7000 s⁻¹，误差 1.14 mm 就撞上 8 m/s 限幅（见 §8.4）。
- 航向 PID 的输出是 **rad/s**，但输入是 **deg**。若按"每 1° 误差给 1°/s"调参，`K_P` 应为 `0.01745`。

### 3.6 数值示例

取实际参数 `R = 0.0375 m`、`lx = ly = 0.150 m`（`k = 0.300 m`），减速比 1.0：

| 运动 | 车轮前滚 `w[i]` (rad/s) | **电机指令** `Target_Wheel_Omega[i]` (rad/s) | 电机轴 RPM |
| --- | --- | --- | --- |
| `vx = 0.5 m/s`（前进） | 13.33 ×4 | **+13.33, +13.33, −13.33, −13.33** | ±127.3 |
| `vy = 0.5 m/s`（左移） | −13.33, +13.33, −13.33, +13.33 | **−13.33, +13.33, +13.33, −13.33** | −127.3 / +127.3 |
| `ω = 1 rad/s`（逆时针） | −8.00, −8.00, +8.00, +8.00 | **−8.00 ×4** | −76.4 |
| `vx = 0.3, ω = 0.5` | +4.00, +4.00, +12.00, +12.00 | **+4.00, +4.00, −12.00, −12.00** | 38.2 / −114.6 |
| 极限 `Out_Max = 8 m/s` | ±213.3 | **±213.3** | ±2037 |
| 极限 `Physics=2 rad/s`（`rotation` 项） | ±16.0 | **−16.0 ×4** | ±152.8 |

读法：`vx = 0.3, ω = 0.5` 那一行左侧两轮只有 4 rad/s、右侧 12 rad/s，**不再是互相抵消**——这是把左右极性从公式里拆出去之后的直接结果，也是判断"公式层"和"电机层"是否分开正确的速查行。

`Out_Max = 8 m/s` 对应的轮速上限是 2037 RPM，仍低于驱动器上限 6000 RPM，说明**真正的限制在附着力而不在电机**；这个限幅值实际上等于没有限幅。

### 3.7 符号自检：按现象定位是哪一个符号错了

三个符号（电机极性、OPS 航向、OPS 轴向）各自独立，**用架空测试可以一次定位**。轮子先架空，给单一自由度的小指令：

| # | 测试 | 正确现象 | 不符时改哪里 |
| --- | --- | --- | --- |
| 1 | 令世界目标 `Global_X` 比实测小 100 mm（= 车体前进），观察四轮 | 车轮**前滚**；从各自外侧看，左轮**逆时针**、右轮**顺时针** | 四轮转向整体相反 → `Motor_Direction` 四个符号同时取反；只有一侧反 → 检查该侧接线/地址 |
| 2 | 令 `Global_Y` 比实测大 100 mm（= 车体左移） | 左前、右后反转，左后、右前正转（对角线配对） | 若变成"左前、右后正转" → 注释图上排不是车头（轮位镜像），横移与自转会同时反 |
| 3 | 令目标航向 = 实测 +30° | 误差 = 当前 − 目标 = −30°，PID 输出为负 → ω < 0；四轮指令全正；车体**顺时针**转，OPS yaw 增大到目标 | 车体逆时针转 / 误差发散 → `OPS_Yaw_Direction` 改为 −1.0f |
| 4 | 手动把车头顺时针转 90° | OPS `Yaw` **增大**约 90° | 若减小 → 同上，`OPS_Yaw_Direction` 改 −1.0f |
| 5 | 手动推车沿车头方向 500 mm | `Global_X` **减少**约 500，`Global_Y` 基本不变 | 若 `Global_X` 增大 → 固定映射的 X 符号反了（本版 `vx_zero = −vx_world`） |
| 6 | 推车向左 500 mm | `Global_Y` **增加**约 500 | 若 `Global_Y` 减小 → 固定映射的 Y 符号反了（本版 `vy_zero = +vy_world`） |

> 第 5、6 步就是用户已经确认过的事实，正常应直接通过；它们的作用是**把"OPS 轴向"与"电机极性"分开**，避免两个符号互相掩盖。

**典型组合故障**（便于快速判断）：

| 现象 | 原因 |
| --- | --- |
| 前进指令 → 车后退；左移 → 右移；逆时针 → 顺时针 | `Motor_Direction` 整体反号（三个方向同时反） |
| yaw≈0 时全对，转到 45°/90° 后实际运动方向与目标差 `2ψ` | `OPS_Yaw_Direction` 反了（坐标变换层面） |
| 前进正常，横移与自转都反 | 轮位镜像（上排不是车头）或 `vy` 列符号 |
| 发前进却原地自转、发自转却前进、发横移不动 | 左右极性只改了一侧（旧版把极性写进公式才会这样，本版不应出现） |

### 3.8 若要加轮式里程计

驱动器的速度模式**不回传实测转速**，所以本模块没有正解。若将来补上，正解必须**先按 `Motor_Direction` 把电机指令还原成"车轮前滚"**，再套标准正解：

```text
w[i] = Motor_Direction[i] · ω_motor[i]            // 还原为前滚角速度
vx   = ( w[0] + w[1] + w[2] + w[3]) · R / 4
vy   = (−w[0] + w[1] − w[2] + w[3]) · R / 4
ω    = (−w[0] − w[1] + w[2] + w[3]) / (lx + ly) · R / 4
```

注意 `/4` 是**正解特有的**（四轮求平均），逆解里没有；这是新旧两版最容易被误抄的一处差别。上述正解与 §3.3 的逆解在数值上互逆，往返误差 < 1e-16（§8.1）。

但本模块**没有**实现正解，也**没有**读取电机反馈——`Class_Motor_PD42S1` 的速度模式不回传实测转速，只回传"到位状态"（`Position_Reached`），而 `hcan1` 的接收回调是 `nullptr`（`robot.cpp:138`）。所以要走里程计，得先让驱动器回传转速，属于协议层改动。

---

## 4 `crt_mw.h` 逐行讲解

### 4.1 文件头、包含守卫、约定块与依赖（第 1–34 行）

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

**第 8–34 行是本次新增的"坐标与符号约定"注释块**，不产生任何代码，但它是整份模块的契约总纲（与 §3 的推导一一对应）：

```cpp
8   /**
9    * @brief 坐标与符号约定（本模块唯一权威定义）
10   *
11   * 一、轮组编号：a[b] 中 a 为 CAN 从机地址，b 为数组下标
12   *       1[0] 4[3]
13   *       2[1] 3[2]
14   *     俯视图，上排为车头，即
15   *       [0] 左前 FL（地址 1）  [3] 右前 FR（地址 4）
16   *       [1] 左后 RL（地址 2）  [2] 右后 RR（地址 3）
17   *
18   * 二、车体系：+X 向前、+Y 向左、+Z 向上（右手系），绕 +Z 逆时针为正。
19   *
20   * 三、电机：从各自轮外侧（电机轴伸端）看，逆时针旋转为正。
21   *     左轮正转 = 车轮前滚；右轮正转 = 车轮后滚，故右轮指令取反
22   *     （见本模块 .cpp 的 Motor_Direction）。
23   *
24   * 四、OPS 世界系（上电零位实测）：
25   *     车体前进 → Global_X 减小；车体左移 → Global_Y 增大。
26   *     即 +X 指向车体后方、+Y 指向车体左方，固定映射为
27   *     vx_zero = −vx_world，vy_zero = +vy_world。
28   *
29   * 五、OPS 航向：俯视顺时针为正；若实测相反，把本模块 .cpp 中的
30   *     OPS_Yaw_Direction 改为 −1.0f（航向环与坐标变换同时取反）。
31   *
32   * 因此位置目标使用 OPS 世界坐标（mm），前进对应更小的 Global_X；
33   * 调用方发布的 Target_Global_X/Y 必须与 OPS 读数同一坐标系。
34   */
```

为什么值得用一个 27 行的注释块：这三条约定**互相耦合**（轴向决定航向符号是否合理，航向符号决定误差符号，电机极性决定逆解输出的正负），任何一条单独写在函数里都会在后续修改中被割裂。放一处、写全、并在 `crt_mw.cpp` 顶部放两个常量与之呼应，是本次修订的核心思路。

### 4.2 控制类型枚举（第 36–43 行）

```cpp
36  /**
37   * @brief 底盘控制类型
38   */
39  enum Enum_Chassis_Control_Type
40  {
41    Chassis_Control_Type_DISABLE = 0,
42    Chassis_Control_Type_NORMAL,
43  };
```

| 行 | 讲解 |
| --- | --- |
| 39 | 非限定作用域枚举（`enum`，而非 `enum class`）。枚举常量直接进入外层命名空间，所以名字必须带前缀 `Chassis_Control_Type_`——这是项目统一的 RoboWalker 命名法。 |
| 41 | 显式 `= 0`。`DISABLE` 是零值，因此任何零初始化的存储天然就是"失能"，**新对象默认不动**，这是好的默认。注意成员 `Chassis_Control_Type` 的初始值被写成了 `NORMAL`（§4.6），所以"零值即失能"这条性质在本类里被绕过了。 |
| 42 | `NORMAL` 隐含为 1。只有两个状态，没有"手动控制""标定""故障"等中间态。 |
| — | **命名冲突风险**：`Enum_Chassis_Control_Type`、`Chassis_Control_Type_DISABLE/NORMAL` 在 `Chassis/Four_whell/crt_fw.h:11-15` 与 `Chassis/Mecanum_whell/crt_mw.h` 中**同名重复定义**。当前只有本模块参与编译，所以没问题；一旦两个头文件进入同一个翻译单元（或同一工程的 `extern "C"` 链接域），会直接重定义报错。 |

### 4.3 类注释（第 45–50 行）

```cpp
45  /**
46   * @brief 麦克纳姆轮底盘
47   * @note 初始化完成后再调用控制接口及周期回调。
48   *       目标值和 PID 参数由调用方保证合法。
49   *       坐标与符号约定见文件开头的说明。
50   */
```

这两行注解是**整份头文件的接口契约总纲**：

- "初始化完成后再调用" → `Init` 是硬前提，模块内部不做任何延迟初始化或懒加载。
- "目标值和 PID 参数由调用方保证合法" → 明确声明**不做入参校验**。这与 `dvc_ops`（帧校验严密）形成鲜明对比：设备层防御，控制层信任。合理，但要求调用方自觉。

### 4.4 公有数据成员（第 53–64 行）

```cpp
53  public:
54    // 全局位置 PID：输入 mm，输出 m/s。
55    Class_PID PID_Global_X;
56    Class_PID PID_Global_Y;
57
58    // 航向 PID：输入 deg，输出 rad/s。
59    Class_PID PID_YawAngle;
60
61    // 由 Init 绑定，运行期间保持有效。
62    Class_OPS *OPS = nullptr;
63
64    Class_Motor_PD42S1 Motor_Wheel[4];
```

| 行 | 讲解 |
| --- | --- |
| 55–56 | 两个位置 PID 是**完全独立**的对象，但所有 setter 都成对写入相同参数（见 §4.10）。想要 X/Y 增益不同，只能绕过封装直接调 `PID_Global_X.Set_K_P()`。 |
| 54 | 注释"输入 mm，输出 m/s"是**量纲契约**，也是调参时最容易忽略的一句。见 §3.5、§8.4。 |
| 59 | 航向 PID 单独一个，注释"输入 deg，输出 rad/s"。注意它**没有配套 setter**（见 §4.5）——想在线改参数只能绕过封装，直接调 `Chassis.PID_YawAngle.Set_K_P(...)`；不改代码的唯一入口就是 `Init` 里那组常量。 |
| 62 | `OPS` 初始化为 `nullptr`，是**唯一带默认值的指针成员**。`Init` 不判空，而且**第 46 行立刻就要解引用它** → 把 `nullptr` 传进 `Init` 当场出事；若干脆不调 `Init`，则崩在第一个解算周期。注意 F407 上 `0x00000000` 别名到 Flash、可读，所以传 `nullptr` 更可能是"读出启动向量表当航向"而不是 `HardFault`——比崩溃更隐蔽。 |
| 64 | 四台电机以**值数组**持有。每个 `Class_Motor_PD42S1` 内部保存 CAN 句柄、从站地址、减速比、加速度档（约 32–40 B），因此底盘对象自带全部电机状态，不需要额外的管理结构。 |

**封装风格评估**：PID、OPS 指针、电机全部 `public`。这是本工程的统一风格（`Four_whell`、`Stellring_Whell` 同样把 PID 与电机放 `public`）。优点：调试时可以直接看 `Chassis.PID_Global_X.Get_Out()`；缺点：setter 提供的一致性保护可以被绕过，航向 PID 的参数也只能这样改。

### 4.5 公有接口声明（第 66–100 行）

```cpp
66    inline Enum_Chassis_Control_Type Get_Chassis_Control_Type();
68    inline void Set_Chassis_Control_Type(
69        Enum_Chassis_Control_Type __Chassis_Control_Type);
71    // 目标航向采用 OPS 约定，deg，顺时针为正。
72    inline void Set_Target_Angle(float __Target_Angle);
74    // OPS 世界坐标系目标位置，+X 向后、+Y 向左（与 OPS 读数同一坐标系），单位 mm。
75    inline void Set_Target_Global_X(float __Target_Global_X);
76    inline void Set_Target_Global_Y(float __Target_Global_Y);
77    inline void Set_Target_Global_Position(
78        float __Target_Global_X, float __Target_Global_Y);
80    // 同时设置 X、Y 位置 PID 的参数。
81    inline void Set_XY_K_P(float __K_P);
82    inline void Set_XY_K_I(float __K_I);
83    inline void Set_XY_K_D(float __K_D);
84    inline void Set_XY_K_F(float __K_F);
86    inline void Set_XY_I_Out_Max(float __I_Out_Max);
87    inline void Set_XY_Out_Max(float __Out_Max);
89    inline void Set_XY_I_Variable_Speed_A(float __I_Variable_Speed_A);
90    inline void Set_XY_I_Variable_Speed_B(float __I_Variable_Speed_B);
91    inline void Set_XY_I_Separate_Threshold(float __I_Separate_Threshold);
93    void Init(Class_OPS *__OPS);
95    void TIM_2ms_Resolution_PeriodElapsedCallback();
97    // 内部包含 osDelay，必须由 RTOS 任务调用。
98    void Control_PeriodElapsedCallback();
100   void Start_Motor();
```

逐项：

| 行 | 讲解 |
| --- | --- |
| 66 | 唯一的 getter。返回**实际**控制类型（而非手动锁存）。声明 `inline` 且非 `const`——本可以写成 `const`。 |
| 68–69 | 设置"手动控制状态"，语义不是直接赋值，见 §4.8。 |
| 72 | 目标航向，单位 **deg，顺时针为正**（OPS 约定）。注意它与车体系的"逆时针为正"相反，是全文唯一一处混用两种手性的地方，靠 `Get_Shortest_Yaw_Error` + `OPS_Yaw_Direction` 衔接（见 §5.6、§5.7）。 |
| 74–78 | 目标位置的三个入口（分设 X、分设 Y、同时设）。三者在实现上是简单赋值，没有范围、没有 NaN 校验。**注释已按实测方向改正**：+X 向后、+Y 向左——即前进对应更小的 `Target_Global_X`。 |
| 81–91 | **X/Y 双轴联动**的参数 setter，共 9 个。全部成对写入 `PID_Global_X` 与 `PID_Global_Y`。这 9 个是纯"便利接口"，不改变任何行为。 |
| 93 | `Init` 是全类唯一必须显式调用的初始化函数。 |
| 95 | 解算回调。名字里的 `TIM_2ms` 是**调用方的承诺**，模块内部没有任何节拍管理。 |
| 98 | 输出回调。**注意名字不是 `TIM_2ms_Control_...`**——旧文档里的这个名字在源码中不存在。它含 `osDelay`，所以既不是中断回调，也不具备定时器语义。 |
| 100 | `Start_Motor()` 是本次修订前就已存在的接口：逐台发 `Set_Status_ENABLE`（`0xFA`），每台 `osDelay(3)`。组合根把它放在输出任务循环里，见 §7.1。 |

**接口对称性缺陷（重要）**：

| 缺失的接口 | 后果 |
| --- | --- |
| 航向 PID 的 `Set_Yaw_K_P/K_I/K_D` 等 | 航向环参数只能改 `Init` 里的常量（0）或直接访问 `public` 的 `PID_YawAngle`。**默认参数下航向环永远输出 0**，除非改源码或绕过封装。 |
| 航向 PID 的死区 setter | `Dead_Zone = 0.01 deg` 硬编码在 `Init` 里，无法在线调整。 |
| `Get_Angle_Yaw()` / `Get_Target_*()` / `Get_Target_Wheel_Omega()` | 无法从底盘对象读出任何反馈，调试时必须绕过它直接读 `OPS`。串口绘图（`Synex`）也就无法直接挂到这些量上。 |
| 位置/航向 PID 的 `Get_Out()` 快捷方式 | 同上（虽可通过 `public` 成员绕开）。 |
| `Motor_Direction`/`OPS_Yaw_Direction` 的运行时 setter | 两个符号常量只能改源码重编译；对"现场换电机/换 OPS 安装"不友好，见 §9 R17。 |

### 4.6 保护成员：几何常量与内部状态（第 102–135 行）

```cpp
102 protected:
103   // 几何尺寸，单位 m，轮距为半轴距/半轮距。
104   const float Wheel_Radius = 0.0375f;
105   const float Wheel_Point_X = 0.150f;
106   const float Wheel_Point_Y = 0.150f;
108   // OPS 约定下的目标航向，deg，顺时针为正。
109   float Target_Angle = 0.0f;
111   // OPS 世界坐标系目标位置，+X 向后、+Y 向左，单位 mm。
112   float Target_Global_X = 0.0f;
113   float Target_Global_Y = 0.0f;
115   // 与 OPS 共用上电零点，deg，顺时针为正。
116   float Angle_Yaw = 0.0f;
118   // 四轮目标角速度，单位 rad/s，已按电机正方向（逆时针为正）换算。
119   float Target_Wheel_Omega[4] = {};
121   // 手动失能锁定标志，解除后允许 OPS 自动更新模式。
122   bool Manual_Disable = false;
124   Enum_Chassis_Control_Type Chassis_Control_Type =
125       Chassis_Control_Type_NORMAL;
127   void Resolve_PID();
129   void Dynamics_Inverse_Resolution();
131   void Output_To_Motor();
133   float Get_Shortest_Yaw_Error(
134       float target_yaw, float current_yaw);
```

| 行 | 讲解 |
| --- | --- |
| 104–106 | 三个 `const float`，编译期常量，**无法在线标定**。这意味着换一组轮子或改一次轴距就必须重编译。 |
| 104 | 轮半径 **37.5 mm**（旧文档写的 77 mm 是上一代 DJI 车的数据，已过期）。它线性影响所有轮速（`ω = v/R`）：半径写小一半，同样的速度指令会让轮子转快一倍。 |
| 105–106 | 半轴距、半轮距都是 **0.150 m**，`k = 0.300 m`。只有和 `lx + ly` 进入逆解的 `rotation` 项，所以单个值错了可以互相补偿，但 `k` 错了会**同时**影响自转灵敏度与里程计。 |
| 109 | 目标航向，deg，顺时针正。默认 0，但 `Init` 会立刻用当前实测值覆盖（见 §5.3）。 |
| 112–113 | 目标位置，mm，世界系。默认 (0,0)——若 OPS 上电零点不在 (0,0)，**首次调用 `Resolve_PID` 就会产生一个原点方向的巨大误差**，直到调用方写入合理目标。这是"上电即飞车"的隐患之一（由于成员默认 `NORMAL`，这条隐患是**真实可触发**的，见 §6.1）。 |
| 116 | `Angle_Yaw`：**缓存**的实测航向。它每个解算周期从 `pose.Yaw` 刷新，注释强调"与 OPS 共用上电零点"。名字容易误读为"姿态角结构"，其实就是一个 float。 |
| 119 | `Target_Wheel_Omega[4]`：解算的产物、输出的输入，是**两个回调之间唯一的数据通道**；**注意它已经是电机正方向的量**（极性在 `Dynamics_Inverse_Resolution` 内部已乘过 `Motor_Direction`），下游不要再乘一次。 |
| 122 | `Manual_Disable`：锁存标志，语义是"人工否决使能"。默认 `false`（不否决）。 |
| 124–125 | 实际控制类型的成员初始值。这两行是**同一个声明**被 clang-format 折行，不是注释。**当前初值是 `NORMAL`**，与旧文档说的 `DISABLE` 不同，见 §2.5 的警告。 |
| 127–134 | 四个内部方法（含一个求值函数），全部 `protected` 且**非 const**（虽然 `Get_Shortest_Yaw_Error` 逻辑上可 const，`Resolve_PID` 也不修改成员以外的状态）。 |

**一个值得指出的设计点**：几何常量是 `const` 成员，因此**同一个类无法存在两组不同几何参数的对象**（除非复制整个类）。对"只做一台车"的工程没问题，但若要做参数化（例如上位机调试时改轮距），必须改成非 const 或改为静态配置表。

### 4.7 `Get_Chassis_Control_Type`（第 137–144 行）

```cpp
140  inline Enum_Chassis_Control_Type
141  Class_Chassis_MW::Get_Chassis_Control_Type()
142  {
143    return Chassis_Control_Type;
144  }
```

- 返回**实际**类型（经过 OPS 状态融合后的值），不是 `Manual_Disable`。调用方据此判断"现在到底在不在使能状态"。
- 读取单个 `enum`（int）在 Cortex-M4 上是原子字访问，因此即使写方在中断里，读方也不会撕裂。
- 但**有可能读到上一周期的旧值**：解算回调更新类型，输出回调消费类型，两者不同步。调用方读到的值最多滞后一个输出周期（16–24 ms）。
- 未加 `const`，纯风格问题；`inline` 定义在类外，是 RoboWalker 的统一写法（把实现集中在文件末尾，类体保持可读）。

### 4.8 `Set_Chassis_Control_Type`（第 146–161 行）

```cpp
151  inline void Class_Chassis_MW::Set_Chassis_Control_Type(
152      Enum_Chassis_Control_Type __Chassis_Control_Type)
153  {
154    Manual_Disable =
155        (__Chassis_Control_Type == Chassis_Control_Type_DISABLE);
156
157    if (Manual_Disable)
158    {
159      Chassis_Control_Type = Chassis_Control_Type_DISABLE;
160    }
161  }
```

这段 8 行代码是**全模块最精巧也最容易误用**的接口，逐行拆解：

| 行 | 讲解 |
| --- | --- |
| 154–155 | 把入参转换成"是否否决"的布尔量：传 `DISABLE` → 锁存 `true`；传 `NORMAL` → 锁存 `false`。注意这里**完全丢弃了其他任何取值**（若枚举被强转成 3，等价于 NORMAL）。 |
| 157–160 | 只有"否决"这一方向是**立即生效**的：`DISABLE` 会同步把实际类型拉低，不用等下一个 2 ms。 |
| （缺） | 传 `NORMAL` 时**什么都不做**——不置位 `Chassis_Control_Type`，只解锁。真正的使能发生在下一个解算周期（`crt_mw.cpp:73-79`）。 |

由此得到四条语义结论：

1. **`Set(NORMAL)` ≠ 使能。** 它只是"我不再否决了"，最终是否使能由 `OPS->Get_Status()` 决定。OPS 离线时，无论怎么调都不会动——这是调试期"命令下了但车不动"的头号原因。
2. **失能是同步的，使能是异步的。** 安全性上这是正确的取舍（安全指令立即生效）。
3. **默认即为"已解锁"**（`Manual_Disable = false`）。所以只要 OPS 上线，底盘就**自动**进入 NORMAL，不需要显式"解锁"或"启动"动作。对无人值守场景，这是一个需要明确知晓的行为。
4. **存在一个极窄的竞态**：若 `Set(NORMAL)` 恰好在解算回调判断 `Manual_Disable` 之前执行，本周期就会按新值算；反之下一周期。最坏延迟 2 ms，量级可忽略。

### 4.9 目标量 setter（第 163–195 行）

```cpp
166  inline void Class_Chassis_MW::Set_Target_Angle(float __Target_Angle)
167  {
168    Target_Angle = __Target_Angle;
169  }
174  inline void Class_Chassis_MW::Set_Target_Global_X(float __Target_Global_X)
175  {
176    Target_Global_X = __Target_Global_X;
177  }
182  inline void Class_Chassis_MW::Set_Target_Global_Y(float __Target_Global_Y)
183  {
184    Target_Global_Y = __Target_Global_Y;
185  }
190  inline void Class_Chassis_MW::Set_Target_Global_Position(
191      float __Target_Global_X, float __Target_Global_Y)
192  {
193    Target_Global_X = __Target_Global_X;
194    Target_Global_Y = __Target_Global_Y;
195  }
```

四个纯赋值函数。三点说明：

| 观察 | 说明 |
| --- | --- |
| 无范围限制 | 目标 X/Y 可以是任意 mm（包括 1e9），PID 的 `Out_Max = 8 m/s` 会在第一步就削平，所以"不会立刻失控"，但也没有"目标超差就报警"的机制。 |
| 无 NaN 检查 | `alg_basic.h:56` 有现成的 `Basic_Math_Is_Invalid_Float()`，本模块一次都没用。若 OPS 帧解码出 NaN（`dvc_ops` 不做数值校验），NaN 会一路穿过 PID，进入 `Set_Target_Omega`：`fabs(NaN)=NaN`，`std::round(NaN)=NaN`，两个比较都为 false，于是 `Basic_Math_Endian_Reverse_32` 把 NaN 的位模式（`0x7FC00000` 类）当成速度发出去 → 驱动器收到**天文数字转速**而非"停止"。这是真实可触发的故障路径，见 §9 R8。 |
| 无"最小步长/变化率"限制 | 目标可以阶跃。位置环的 P 项会立刻给出大速度，航向环的 D/F 项会给出脉冲（见 §6.2）。 |

### 4.10 X/Y PID 参数 setter（第 197–249 行）

九个函数，全部是"同时写两个 PID"的薄封装。前六个（197–249 行）是增益与限幅，后三个（251–279 行）是变速积分与积分分离，语义在 §4.11 展开：

```cpp
200  inline void Class_Chassis_MW::Set_XY_K_P(float __K_P)
201  {
202    PID_Global_X.Set_K_P(__K_P);
203    PID_Global_Y.Set_K_P(__K_P);
204  }
```

| 行 | 参数 | 作用 | 单位/含义提醒 |
| --- | --- | --- | --- |
| 200–204 | `K_P` | 比例增益 | `(m/s)/mm`。要"1 mm 误差给 1 mm/s"必须填 **0.001** |
| 209–213 | `K_I` | 积分增益 | `(m/s)/(mm·s)`。填 0 = 关闭积分（`Init` 的初始状态） |
| 218–222 | `K_D` | 微分增益 | `(m/s·s)/mm`。误差变化 1 mm/2 ms 就会产生 `500·K_D` 的输出 |
| 227–231 | `K_F` | **前馈** | 见下方专门说明 |
| 236–240 | `I_Out_Max` | 积分**输出**限幅 | 单位是**输出量**（m/s），不是误差。内部按 `±I_Out_Max / K_I` 折算成误差限幅（`alg_pid.cpp:165`） |
| 245–249 | `Out_Max` | 总输出限幅 | 单位 m/s，填 0 表示不限 |
| 254–259 | `I_Variable_Speed_A` | 变速积分内段阈值 | 单位 mm。`A`、`B` **同时为 0** 才关闭变速积分 |
| 264–269 | `I_Variable_Speed_B` | 变速积分外段阈值 | 单位 mm。误差 ≥ B 时积分权重为 0 |
| 274–279 | `I_Separate_Threshold` | 积分分离阈值 | 单位 mm。\|误差\| ≥ 阈值时**把积分清零**（不是冻结），行为较强 |

三个必须理解清楚的语义（源码注释里没写，但在 `alg_pid.cpp` 里可以读到）：

1. **`K_F` 不是"目标值前馈"，而是"目标变化量前馈"。** `alg_pid.cpp:210` 计算的是 `f_out = K_F * (Target - Pre_Target)`——它响应的是**目标在最近一个周期内移动了多少**。对"位置目标长时间不变"的位置环，`K_F` 几乎不产生作用，只在目标阶跃的那一个周期给出一个尖峰。想用它加快跟踪，必须配合目标斜坡。
2. **`I_Out_Max` 限制的是积分项的最终贡献（m/s 量级），而不是积分累加值。** 因为内部先做 `Basic_Math_Constrain(&Integral_Error, ±I_Out_Max/K_I, ...)`，再乘 `K_I`。所以改 `K_I` 时 `I_Out_Max` 的物理含义（最大积分速度补偿）保持不变，这是好设计。
3. **`I_Separate_Threshold` 的"分离"是硬清零。** `alg_pid.cpp:185` 在超阈值时执行 `Integral_Error = 0.0f`。误差反复跨越阈值会造成积分反复重建，实际效果比"冻结"更"抖"，调参时要注意。

### 4.11 变速积分与积分分离 setter（第 251–279 行）

```cpp
254  inline void Class_Chassis_MW::Set_XY_I_Variable_Speed_A(
255      float __I_Variable_Speed_A)
256  {
257    PID_Global_X.Set_I_Variable_Speed_A(__I_Variable_Speed_A);
258    PID_Global_Y.Set_I_Variable_Speed_A(__I_Variable_Speed_A);
259  }
```

三组（A、B、分离阈值）完全同构，都是成对写入 X/Y。要点：

- 这三个参数**只对位置环开放**，航向环没有任何对应 setter（再一次暴露 §4.5 的接口不对称）。
- 变速积分的线性插值区间要求 `A < B`，模块不校验。若填成 `A > B`，`alg_pid.cpp:147-158` 的三个分支会退化为"≤A 时为 1，其余为 0"的阶跃，不会崩，但行为不再是"变速"。
- 从工程实践看，位置环通常**不需要**变速积分（误差本身就平滑），这套参数更像是从速度环代码原样搬过来的。

### 4.12 头文件设计小结

| 维度 | 评价 |
| --- | --- |
| 完整性 | 声明与定义一一对应，15 个 inline + 8 个普通函数，无遗漏、无未用声明 |
| 内联策略 | 所有 getter/setter 内联到类外定义，编译器可完全优化；对 499 行的模块是恰当选择 |
| 构造 | 无用户构造函数。成员全部就地初始化，对象零初始化即可安全存在（但必须 `Init` 才能工作）；`Chassis_Control_Type` 的初值是 `NORMAL`，不是零值 |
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

### 5.2 轮组编号与符号常量（第 5–35 行）

```cpp
5  /**
6   * @brief 轮组编号：a[b] 中 a 为 CAN 从机地址，b 为数组下标
7   *        1[0] 4[3]
8   *        2[1] 3[2]
9   *        俯视图，上排为车头：0=左前、1=左后、2=右后、3=右前。
10  *        车体系：前 X、左 Y、上 Z，绕 +Z 逆时针为正。
11  */
12
13 namespace
14 {
15 /**
16  * @brief OPS 航向符号
17  * @note 俯视顺时针为正时取 +1.0f；若实测逆时针为正，改为 -1.0f。
18  *       该常量同时作用于航向环和坐标变换，两者必须保持一致。
19  */
20 constexpr float OPS_Yaw_Direction = +1.0f;
21
22 /**
23  * @brief 电机正方向到“车轮前滚为正”的映射
24  * @note 约定：从各自轮外侧（电机轴伸端）看，逆时针旋转为正。
25  *       左轮轴朝车体 +Y，正转即车轮前滚，取 +1；
26  *       右轮轴朝车体 -Y，正转时车轮后滚，取 -1。
27  *       若实测四轮转向与上述约定整体相反，把四个符号同时取反。
28  */
29 constexpr float Motor_Direction[4] = {
30     +1.0f, // [0] 左前，从站地址 1
31     +1.0f, // [1] 左后，从站地址 2
32     -1.0f, // [2] 右后，从站地址 3
33     -1.0f, // [3] 右前，从站地址 4
34 };
35 } // namespace
```

四点说明：

- **编号格式已改正**：旧注释 `3[0] 2[3] / 4[1] 1[2]` 里的数字含义不明（看起来像"物理车号"），与 `Init` 的地址 `0x01+i` 对不上。新注释明确 `a` 是从机地址、`b` 是数组下标，与 `Init` 完全一致。
- **`OPS_Yaw_Direction` 是"全局唯一的航向手性开关"**。它同时出现在 `Resolve_PID`（误差符号）和 `Dynamics_Inverse_Resolution`（旋转角符号），所以航向环与坐标变换不会出现"一个对一个反"。**这是本次修订最重要的可维护性改进。**
- **`Motor_Direction` 把电机极性从逆解公式里拿出来**。公式（§3.3）恢复成教科书形式，换电机/改接线时只改这个数组；同时它也只在这一个文件里使用，不会污染其他翻译单元。
- **匿名命名空间**给这两个常量内部链接，不产生外部符号；`constexpr` 保证它们能参与常量折叠。对本模块（单文件使用）是合适的粒度。

### 5.3 `Init`（第 37–62 行）

```cpp
41  void Class_Chassis_MW::Init(Class_OPS *__OPS)
42  {
43    OPS = __OPS;
44
45    // 小车与 OPS 共用上电航向零点，顺时针为正。
46    Angle_Yaw = OPS->Get_Angle_Yaw();
47    Target_Angle = Angle_Yaw;
48
49    // 保留源码中的 X、Y PID 初始化。
50    // 位置输入为 mm，速度输出按 m/s 定义。
51    PID_Global_X.Init(0.0f, 0.0f, 0.0f, 0.0f, 2.0f, 8.0f, 0.002f);
52    PID_Global_Y.Init(0.0f, 0.0f, 0.0f, 0.0f, 2.0f, 8.0f, 0.002f);
53
54    // 航向输入为 deg，角速度输出按 rad/s 定义。
55    PID_YawAngle.Init(
56        0.0f, 0.0f, 0.0f, 0.0f, 0.5f, 2.0f, 0.002f, 0.01f);
57
58    Motor_Wheel[0].Init_Speed_Mode(&hcan1, 0x01U, 1.0f);
59    Motor_Wheel[1].Init_Speed_Mode(&hcan1, 0x02U, 1.0f);
60    Motor_Wheel[2].Init_Speed_Mode(&hcan1, 0x03U, 1.0f);
61    Motor_Wheel[3].Init_Speed_Mode(&hcan1, 0x04U, 1.0f);
62  }
```

| 行 | 讲解 |
| --- | --- |
| 43 | 保存指针。**不判空**，而且紧接着第 46 行就要用它，所以 `nullptr` 会在这里（而不是在解算回调里）第一次被解引用。 |
| 46 | 同步读一次 OPS 航向。这次调用会进入 `dvc_ops` 的 PRIMASK 临界区复制整帧快照（`dvc_ops.cpp:55-66`），并**保存/恢复** PRIMASK，因此在 `Robot_Init` 的 `__disable_irq()` 区间内调用是安全的。 |
| 47 | 把初始目标航向锁定为当前实测航向 → 上电后"保持当前朝向"。这比锁定 0° 合理得多。 |
| 51–52 | 位置 PID 初始化。按 `alg_pid.h:40` 的形参顺序展开：`K_P=0, K_I=0, K_D=0, K_F=0, I_Out_Max=2.0, Out_Max=8.0, D_T=0.002`，其余取默认（死区 0、变速积分关闭、积分分离关闭、不微分先行）。**增益为 0 → 输出恒为 0**；不过组合根会通过 Synex 在线写入 `kp/ki/kd`（`robot.cpp:83-90`），实际增益取决于上位机是否下发。 |
| 51 | `I_Out_Max=2.0` 在 `K_I=0` 时毫无作用（`alg_pid.cpp:160-193` 走 `else` 分支，积分被强制清零）。 |
| 51 | `Out_Max=8.0`（m/s）≈ 29 km/h，对这台车等于不限幅。建议整定时收紧到 0.5–1.0 m/s。 |
| 52 | 与 X 完全相同的参数。想要 X/Y 不同，必须调用 setter 或直接改公有成员。 |
| 55–56 | 航向 PID：`I_Out_Max=0.5, Out_Max=2.0, D_T=0.002, Dead_Zone=0.01`（deg）。`Out_Max=2 rad/s ≈ 115 °/s` 是合理的角速度上限。死区 0.01° 非常小，几乎等于没有死区。**注意航向环没有任何在线 setter**，要整定只能改这里或直接写 `Chassis.PID_YawAngle.Set_K_P()`。 |
| 58–61 | 四台电机初始化：CAN1、从站地址 0x01–0x04、减速比 1.0、加速度档取默认 0。`Init_Speed_Mode` 只记录参数（`dvc_motor_pd42s1.cpp:20-29`），**不发送任何帧**。 |
| 61 | 地址按数组下标递增（`0x01 + i`），与 §3.1 的 `a[b]` 编号格式一致：下标 0↔地址 1、下标 3↔地址 4。 |
| — | **`Init` 没有做的事**（逐条列清，接线时最容易漏）：不使能电机（不发 `0xFA`，由 `Start_Motor` 负责）、不复位 PID 运行状态（无 `Reset()`）、不清 `Target_Wheel_Omega`（幸好是零初始化）、不校验 OPS 在线、不设置 OPS 发送周期、不启动任何定时器。 |

**关于 `Reset()` 缺失的影响**：`Class_PID` 的 `Pre_Now/Pre_Target/Pre_Error` 默认全 0。第一次调用 `TIM_Calculate` 时，D 项 = `K_D·(error − 0)/D_T`，F 项 = `K_F·(Target − 0)`。当前增益为 0 所以无害；一旦开始调 D 或 F，**上电第一个周期会出现一个巨大脉冲**。整定前应先调一次 `Reset(Target, Now)`。

### 5.4 解算回调（第 64–80 行）

```cpp
67  void Class_Chassis_MW::TIM_2ms_Resolution_PeriodElapsedCallback()
68  {
69    Resolve_PID();
70    Dynamics_Inverse_Resolution();
71
72    // 手动失能时保持模式，不随 OPS 在线状态更新。
73    if (!Manual_Disable)
74    {
75      Chassis_Control_Type =
76          OPS->Get_Status() == OPS_Status_ENABLE
77              ? Chassis_Control_Type_NORMAL
78              : Chassis_Control_Type_DISABLE;
79    }
80  }
```

| 行 | 讲解 |
| --- | --- |
| 69 | 先算 PID，刷新 `Angle_Yaw`、三个 PID 的输出。 |
| 70 | 再逆解，消费第 69 行的结果。**顺序不可颠倒**（否则用到上一周期的 PID 输出）。 |
| 72 | 注释点明语义：手动锁存时**保持**当前类型，不被 OPS 状态覆盖。 |
| 73–79 | 唯一融合 OPS 状态的地方。`OPS_Status_ENABLE` 由 `Class_OPS::TIM_100ms_Alive_PeriodElapsedCallback()` 维护（序号一个周期未变化即判离线）。 |
| — | **隐式依赖**：如果集成方忘记每 100 ms 调用 OPS 的存活检测，`Get_Status()` 永远返回 `DISABLE`，底盘**永远不使能**。这不会报错，属于"静默失效"。 |

**一个设计上的优点值得明确指出**：由于控制类型只在 OPS 在线时才可能是 `NORMAL`，而 `Resolve_PID` 永远使用"最后一帧"遥测（即使 OPS 已离线），模块仍不会用陈旧数据驱动电机——输出层会把目标强制成 0。也就是说 `Resolve_PID` 的"不判在线"是可接受的，安全性由状态机兜底。

**一个空隙**：`Resolve_PID` 在 `DISABLE` 下依然运行（见 §6.6），积分与微分历史都在推进，但不对应任何实际输出。

### 5.5 输出回调（第 82–89 行）

```cpp
86  void Class_Chassis_MW::Control_PeriodElapsedCallback()
87  {
88    Output_To_Motor();
89  }
```

- 一行转发，唯一的职责是**提供任务上下文入口**。之所以不直接暴露 `Output_To_Motor`，是为了让"周期回调"这一族命名保持统一（与 `Mecanum_whell`、`Four_whell` 一致）。
- **函数名是 `Control_PeriodElapsedCallback`，不是 `TIM_2ms_Control_...`**（旧文档写错了）。名字里没有任何 `2ms` 承诺，反而更准确：它内部最少阻塞 4×`osDelay(3)`。
- 该函数自身不含任何节拍控制：调用频率完全由调用方决定。组合根把它放在死循环里，靠内部 `osDelay` 自然节流，实测 16–24 ms 一轮（含 `Start_Motor`），见 §6.5。

### 5.6 `Get_Shortest_Yaw_Error`（第 91–103 行）

```cpp
97   float Class_Chassis_MW::Get_Shortest_Yaw_Error(
98       float target_yaw, float current_yaw)
99   {
100    // 取 当前 − 目标，使输出符号直接对应“逆时针为正”的角速度。
101    return Basic_Math_Modulus_Normalization(
102        current_yaw - target_yaw, 360.0f);
103  }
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
| 参数顺序反直觉 | 是 `current − target`，而不是教科书的 `target − current`。这不是笔误，而是**刻意取反**：位置 PID 的误差 `Target − Now` 会产生"正误差 → 正输出"，而这里要的是"当前偏航向正方向 → 输出逆时针正角速度"。取 `current − target` 正好让输出的符号直接对应"逆时针为正的角速度"。 |
| 符号链自洽 | 设当前 170°、目标 −170°（跨 ±180 边界），误差 = 340° → 归化 → −20° → 输出为负 → 顺时针转 → 20° 后到位。**走的是短路径**。 |
| 单位 | deg 进、deg 出；PID 的 `Dead_Zone`、`I_Separate_Threshold` 若用于航向环也都是 deg。 |
| 与 §3.4 的关系 | 航向 PID 输出的是"逆时针为正"的 ω，与 §3.3 的 `ω` 列符号一致。**注意：本函数本身不含 `OPS_Yaw_Direction`，取反发生在调用处（§5.7）**——这样"绝对误差"仍是纯粹的几何量，便于打印/调试。 |
| 一处必须记住的前提 | 上面的符号推导以"OPS 顺时针为正"为前提。若 `OPS_Yaw_Direction = -1`，误差与旋转角会同时取反，整条链路仍然自洽。 |

### 5.7 `Resolve_PID`（第 105–132 行）

```cpp
108  void Class_Chassis_MW::Resolve_PID()
109  {
110    const auto pose = OPS->Get_Telemetry_Data();
111
112    Angle_Yaw = pose.Yaw;
113
114    // OPS 俯视顺时针为正时，误差 (当前 − 目标) > 0 表示航向偏顺时针，
115    // 需要用逆时针（+Z）角速度修正，因此直接送入航向 PID。
116    const float yaw_error =
117        OPS_Yaw_Direction *
118        Get_Shortest_Yaw_Error(Target_Angle, Angle_Yaw);
119
120    PID_YawAngle.Set_Target(yaw_error);
121    PID_YawAngle.Set_Now(0.0f);
122    PID_YawAngle.TIM_Calculate_PeriodElapsedCallback();
123
124    // 位置目标与反馈均使用 OPS 世界坐标，单位 mm。
125    PID_Global_X.Set_Target(Target_Global_X);
126    PID_Global_X.Set_Now(pose.Global_X);
127    PID_Global_X.TIM_Calculate_PeriodElapsedCallback();
128
129    PID_Global_Y.Set_Target(Target_Global_Y);
130    PID_Global_Y.Set_Now(pose.Global_Y);
131    PID_Global_Y.TIM_Calculate_PeriodElapsedCallback();
132  }
```

| 行 | 讲解 |
| --- | --- |
| 110 | **一次快照读全部位姿**。`auto` 推导为 `Struct_OPS_Telemetry_Data`（按值拷贝，约 32 B），全部字段来自同一帧。这是本函数最重要的设计决定，理由见 §6.3。 |
| 112 | 把本周期航向缓存进成员，供逆解使用。注意 `Angle_Yaw` 既被 PID 用（作为误差来源），也被坐标变换用（作为旋转角）——同一个量、两种用途，是有意为之。 |
| 116–118 | 计算最短航向误差（§5.6），再乘 `OPS_Yaw_Direction`。**这一行是航向手性的唯一入口**：改成 −1 后，误差符号与 §5.8 的旋转角符号同时翻转。 |
| 120 | **把误差当作 PID 的目标值**。这是全模块最"取巧"的一行。 |
| 121 | **把反馈固定为 0**。于是 `error = Target − Now = yaw_error − 0 = yaw_error`，PID 内部计算与"常规用法"完全等价。 |
| 122 | 触发一次计算，`Out` 即为 `K_P·e + K_I·∫e + K_D·de/dt + K_F·Δe`。 |
| — | **陷阱**：因为 `Now` 恒为 0，`D_First`（微分先行）模式会失效——`alg_pid.cpp:205` 的 `−K_D·(Now − Pre_Now)/D_T` 恒等于 0。当前 `D_First` 取默认 `DISABLE`，所以没问题；但**任何试图给航向环开启微分先行的改动都会静默地去掉 D 项**。 |
| 125–131 | 位置环是常规用法：`Target` = 世界目标 mm，`Now` = 世界实测 mm。目标方向已按实测轴向改正（+X 向后、+Y 向左），PID 本身不需要知道这件事。 |
| — | **缺失的三件事**：① 没有 NaN/无效值检查（`pose` 任意字段为 NaN 会直接污染输出）；② 没有在线判断（由输出层的状态机兜底，见 §5.4）；③ 没有在 `DISABLE` 时跳过计算（见 §6.6）。 |

### 5.8 `Dynamics_Inverse_Resolution`（第 134–177 行）

```cpp
137  void Class_Chassis_MW::Dynamics_Inverse_Resolution()
138  {
139    // OPS 世界坐标系中的目标线速度，单位 m/s。
140    const float vx_world = PID_Global_X.Get_Out();
141    const float vy_world = PID_Global_Y.Get_Out();
142
143    // ① OPS 世界系 → 上电车体系（固定安装映射，与航向无关）。
144    //    实测：车体前进(+) 使 OPS X 减小，车体左移(+) 使 OPS Y 增大，
145    //    即 车体 +X = OPS −X，车体 +Y = OPS +Y。
146    const float vx_zero = -vx_world;
147    const float vy_zero = +vy_world;
148
149    // ② 上电车体系 → 当前车体系。
150    //    车体系相对上电姿态顺时针转 ψ，则同一矢量的分量逆时针转 ψ，
151    //    直接使用标准旋转矩阵 R(ψ)。
152    const float yaw_rad =
153        OPS_Yaw_Direction * Angle_Yaw * BASIC_MATH_DEG_TO_RAD;
154    const float c = arm_cos_f32(yaw_rad);
155    const float s = arm_sin_f32(yaw_rad);
156
157    const float vx_body = c * vx_zero - s * vy_zero;
158    const float vy_body = s * vx_zero + c * vy_zero;
159
160    // ③ 车体系三自由度 → 四轮“前滚为正”的角速度，单位 rad/s。
161    //    轮序 0=左前 1=左后 2=右后 3=右前，rotation 为自转项 ω·(lx+ly)。
162    const float omega = PID_YawAngle.Get_Out();
163    const float rotation = omega * (Wheel_Point_X + Wheel_Point_Y);
164
165    const float wheel_forward[4] = {
166        (vx_body - vy_body - rotation) / Wheel_Radius, // [0] 左前
167        (vx_body + vy_body - rotation) / Wheel_Radius, // [1] 左后
168        (vx_body - vy_body + rotation) / Wheel_Radius, // [2] 右后
169        (vx_body + vy_body + rotation) / Wheel_Radius, // [3] 右前
170    };
171
172    // ④ 车轮前滚 → 电机正方向：左右电机镜像安装，右轮取反。
173    for (int i = 0; i < 4; i++)
174    {
175      Target_Wheel_Omega[i] = Motor_Direction[i] * wheel_forward[i];
176    }
177  }
```

| 行 | 讲解 |
| --- | --- |
| 139–141 | 取两个位置环的输出，单位 m/s（见 §3.5）。注意这两个量是**OPS 世界系**的分量，不是车体系速度。 |
| 143–147 | **第一级：固定映射 `M`**，世界系 → 上电车体系。按实测轴向写死：`vx_zero = -vx_world`、`vy_zero = +vy_world`。这是一个反射（行列式 −1），**不是旋转**；重装 OPS 时这里是**唯一**需要改的地方（改符号/交换即可，不需要动下面的矩阵）。 |
| 149–153 | **第二级：实时旋转**。`OPS_Yaw_Direction` 先乘进 `yaw_rad`，再统一做 `cos/sin`。这样"航向手性"只在这一行体现；若把 `OPS_Yaw_Direction` 改成 −1，`s` 整体取反，等价于把 `R(ψ)` 换成 `R(-ψ)`。 |
| 152 | deg → rad。用 `BASIC_MATH_DEG_TO_RAD`（`alg_basic` 的 `const float`，非 `constexpr`），所以是一次内存读 + 乘法。 |
| 154–155 | 用 CMSIS-DSP 的 `arm_cos_f32`/`arm_sin_f32` 而不是 `std::cos/sin`：单精度、无异常处理，M4F 上约 30–50 周期，比 libm 快数倍，且不引入 double 运算（F407 的 DP FPU 是单精度）。 |
| 157–158 | 标准旋转矩阵 `R(ψ)`：`vx_body = c·vx_zero − s·vy_zero`、`vy_body = s·vx_zero + c·vy_zero`。这里方向容易搞混，记住一句话：**坐标系顺时针转 ψ，矢量分量逆时针转 ψ**。数学正确性已在 §3.4 用全链路往返验证（误差 3.33e-16）。 |
| 162 | 航向 PID 输出，rad/s，逆时针为正。 |
| 163 | `rotation = ω·(lx+ly)`：把车体角速度换算成"轮心处需要多大的切向线速度"。**四轮用同一个 `lx+ly`**，意味着几何上采用对称的 X 型滚子布局，四个轮心到中心的"等效力臂"相同。 |
| 165–170 | **四条标准逆解式**（`w` 为"前滚为正"的角速度），符号矩阵见 §3.3。除以 `Wheel_Radius` 把 m/s 换成 rad/s。注意 `[0]` 与 `[2]` 的 `vy` 项同号（−），`[1]` 与 `[3]` 的 `vy` 项同号（+）——对角线配对，这是麦轮横移的关键。 |
| 172–176 | **第四步：极性换算**。`Motor_Direction = {+1,+1,−1,−1}`，把"前滚为正"翻译成"电机逆时针为正"。这一步是本次修订新增的，旧代码把它隐含在 ④ 之前的多项式里。 |
| — | **没有轮速限幅**。若 PID 输出达到 `Out_Max=8 m/s`，轮速指令约 213.3 rad/s ≈ 2037 RPM；叠加 ω 的 16 rad/s 后约 2190 RPM，仍低于驱动器上限 6000 RPM。所以"不会因限幅丢失指令"，但也**失去了最后一道保护**——真正的过流/失步保护只能靠驱动器。 |
| — | **没有除零保护**：`Wheel_Radius` 是 const 非零，安全。 |
| — | **没有奇点问题**：麦轮逆解在全向平面内处处可逆，不存在奇异位形（这是麦轮相对舵轮的天然优势）。 |

### 5.9 `Output_To_Motor` 与 `Start_Motor`（第 179–218 行）

```cpp
183  void Class_Chassis_MW::Output_To_Motor()
184  {
185
186    switch (Chassis_Control_Type)
187    {
188      case (Chassis_Control_Type_DISABLE):
189      {
190        // 底盘失能
191        for (int i = 0; i < 4; i++)
192        {
193          Motor_Wheel[i].Set_Status_DISABLE();
194          osDelay(3);
195        }
196        break;
197      }
198      case (Chassis_Control_Type_NORMAL):
199      {
200        for (int i = 0; i < 4; i++)
201        {
202          Motor_Wheel[i].Set_Target_Omega(Target_Wheel_Omega[i]);
203          osDelay(3);
204        }
205        break;
206      }
207    }
208  }
211  void Class_Chassis_MW::Start_Motor()
212  {
213    for (int i = 0; i < 4; i++)
214    {
215      Motor_Wheel[i].Set_Status_ENABLE();
216      osDelay(3);
217    }
218  }
```

| 行 | 讲解 |
| --- | --- |
| 186 | 按实际类型分派。**没有 `default`**：若枚举被破坏成非法值，两个分支都不执行 → 四台电机保持上次目标，且没有任何日志。 |
| 188–197 | `DISABLE` 分支：逐台发 `Set_Status_DISABLE()`（`0xFA` + 状态 1），每台 `osDelay(3)`。**这次是真的失能**（驱动器断使能），不是旧文档描述的"零速保持"。 |
| 193 | 失能帧与 `Start_Motor` 的使能帧是同一个命令码 `0xFA`，仅状态字节不同（0 = 使能，1 = 失能）。 |
| 191–195 | 失能路径本身也要 4×`osDelay(3)` ≈ 8–12 ms，也就是说"紧急停止"的最坏响应时间是 12 ms 再加一个输出周期。 |
| 198–206 | `NORMAL` 分支：逐轮下发目标角速度。 |
| 202 | `Target_Wheel_Omega[i]` 与解算回调共享，无锁（见 §6.7）；且它**已经含电机极性**（§5.8 第 ④ 步）。 |
| 203 | `osDelay(3)` 是**CAN 节流**，不是控制周期。作用见 §6.4；副作用是把控制周期拉长到 8–12 ms。 |
| 211–218 | `Start_Motor()`：逐台发使能帧，每台 `osDelay(3)`。它不检查返回值，也不管 `Chassis_Control_Type`。 |
| — | **组合根的用法有个隐患**：`robot.cpp:202-206` 的任务循环每轮先 `Start_Motor()` 再 `Control_PeriodElapsedCallback()`。于是每一轮都是"先使能、后按类型输出"：`NORMAL` 时没问题；`DISABLE` 时会先使能再失能，电机每 16–24 ms 被切换一次。建议把 `Start_Motor()` 移到 `Init` 之后只调用一次（见 §9 R11）。 |
| — | 每周期无条件重发全部 8 帧，即使目标没变。以 16–24 ms 周期计算，CAN1 负载约 4%–6%，且**给驱动器的指令流是连续的**（某些步进驱动器依赖通信保活，重发可能正是需求）。 |
| — | 没有返回值：`Set_Target_Omega`/`Set_Status_*` 返回 void，发送失败（邮箱不足）**完全静默**。 |

### 5.10 调用关系、栈与时间预算

```text
Chassis_ResolutionTask（2 ms）
 ├── Resolve_PID
 │    ├── Class_OPS::Get_Telemetry_Data   ← PRIMASK 临界区 + 32 B 拷贝
 │    ├── Get_Shortest_Yaw_Error          ← fmod（libm，约 100–200 周期）
 │    └── Class_PID::TIM_Calculate × 3    ← 每个约 40–80 周期
 └── Dynamics_Inverse_Resolution
      ├── arm_cos_f32 / arm_sin_f32       ← 各约 30–50 周期
      ├── 约 20 次浮点乘加
      └── 4 次 Motor_Direction 乘法

Chassis_ControlTask（死循环，每轮 16–24 ms）
 ├── Start_Motor
 │    └── 4 × Set_Status_ENABLE + 4 × osDelay(3)
 └── Control_PeriodElapsedCallback
      └── Output_To_Motor
           ├── 4 × Class_Motor_PD42S1::Set_Target_Omega（或 Set_Status_DISABLE）
           │     ├── fabs / round / 比较 / 字节翻转 / 校验和
           │     └── 2 × CAN_Transmit_Data（8 B + 3 B）
           └── 4 × osDelay(3)             ← 占 95% 以上时间的部分
```

- **栈占用**（编译器 `-fstack-usage` 实测，见 `build/Debug/CMakeFiles/EI.dir/Code/App/Chassis/Mecanum_for_42/crt_mw.cpp.su`）：

| 函数 | 静态栈帧 | 位置 |
| --- | ---: | --- |
| `Init` | **168 B** | 仅启动时 |
| `TIM_2ms_Resolution_PeriodElapsedCallback` | 40 B | 解算任务 |
| `Resolve_PID` | 48 B | ↑ 调用 |
| `Dynamics_Inverse_Resolution` | 64 B | ↑ 调用 |
| `Control_PeriodElapsedCallback` | 24 B | 输出任务 |
| `Output_To_Motor` | 24 B | ↑ 调用 |
| `Start_Motor` | 16 B | 输出任务 |
| `Get_Shortest_Yaw_Error` | 0 B | ↑ 调用 |

  解算路径峰值 ≈ 40 + 48 + 64 + 下游（`fmod`、三个 PID、OPS 快照）≈ **200–300 B**，远在 `configMINIMAL_STACK_SIZE = 128` words（512 B）之上有余量，**可以安全地放在中断上下文中**。输出路径的最深调用链 ≈ **200 B**（`Control` 24 + `Output_To_Motor` 24 + `Set_Target_Omega` 64 + `CAN_Transmit_Data` 80 + `HAL_CAN_AddTxMessage` 32，前三个为 `.su` 实测值）。
- **时间占用**：解算链估计 **15–30 µs**（含一次 `fmod`）；输出链 **16–24 ms**（`Start_Motor` 与 `Output_To_Motor` 各 4×`osDelay(3)`），其中计算部分 <100 µs，其余全是刻意延时。
- **结论**：真正限制控制周期的不是算力，而是 `osDelay`；而且 `D_T = 2 ms` 与实际 16–24 ms 的输出周期相差近一个数量级。做 PID 整定时应把 `D_T` 改成实测周期，或者按 §9 的补丁 C 缩短输出周期。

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
| 在线 | `false` | `NORMAL` | 解算周期末尾赋值 → 输出周期消费 | 2 ms + 16–24 ms |
| 离线 | `false` | `DISABLE` | 同上 | 2 ms + 16–24 ms |
| 任意 | `true` | `DISABLE` | `Set()` 同步赋值 | 立即（下一输出周期） |

三个必须知道的工程含义：

1. **`Set_Chassis_Control_Type(NORMAL)` 不是"启动"**，只是"撤回否决"。OPS 不在线时，它什么也不会发生，而且不会报错。
2. **使能权在 OPS 手里**。这既是安全设计（传感器掉线 → 停），也是调试陷阱（传感器没接通 → 永远不动，且看起来"代码没问题"）。
3. **上电默认已解锁**（`Manual_Disable = false`），而且成员初值是 `NORMAL`。因此只要 OPS 一上线、并且解算任务还没把类型刷成 `DISABLE`，输出任务就可能按 `NORMAL` 发速度帧。若产品的安全策略要求"必须显式启动"，请在 `Robot_Init` 里先调用一次 `Set(DISABLE)`，或把成员初值改回 `DISABLE`（见 §9 R18）。

### 6.2 航向 PID 的"误差当输入"写法与 D 项陷阱

写法（`Resolve_PID`）：

```cpp
const float yaw_error =
    OPS_Yaw_Direction * Get_Shortest_Yaw_Error(Target_Angle, Angle_Yaw);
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

**`osDelay(3)` 的实际效果**：`configTICK_RATE_HZ = 1000`，`osDelay(3)` → `vTaskDelay(3)` → 在 `xTickCount + 3` 的节拍边界唤醒，实际墙钟延时为 **2–3 ms**（取决于调用时刻相对节拍的相位）。这个间隔是所需 222 µs 的 **9–13.5 倍**，因此总线健康时四台电机都能刷新。

**两个失效模式**（都要在上机时排除）：

| 失效条件 | 现象 | 机理 |
| --- | --- | --- |
| 回调被放进中断 | **只有 0 号电机被刷新**，其余三轮永远停在旧目标 | `osDelay` 在中断中立即返回 `osErrorISR`，不延时 → 连发 8 帧，邮箱 3 个：0 号占 2 个，1/2/3 号因剩余 1 个邮箱被驱动丢弃 |
| 总线停摆（无 ACK + 自动重发开启） | 同上，且所有轮子停住 | 邮箱永不释放，`GetTxMailboxesFreeLevel` 恒为 0 |

**改进方向**（按收益排序）：

1. 把 `osDelay(3)` 换成"轮询邮箱余量 + `osDelay(1)`"，输出周期从 8–12 ms 降到 ~4 ms（受 1 ms 节拍下限约束）。
2. 改为**轮转刷新**：每 2 ms 只刷 1 台电机，四轮各 8 ms 一次。输出回调不再阻塞，解算-输出节拍一致；代价是四轮目标在时间上错开 6 ms（转动时略有抖动）。
3. 根本方案：给 `Class_Motor_PD42S1` 增加"组帧入队 + 统一发送"接口，把 8 帧摊到一个 8 ms 的发送窗口里，彻底不阻塞控制周期。

**顺带指出一处工程内不一致**：机械臂模块用的是 `osDelay(3)` 并明确注释"本工程 RTOS 节拍为 1 ms。延时 3 tick，扣除当前 tick 的相位差，仍保证与下一条电机命令间隔至少 2 ms"（`crt_decare.cpp:60-63`）。底盘现在也用 `osDelay(3)`，策略已统一；但底盘还额外在每轮开头调用 `Start_Motor()`（又 4 个 `osDelay(3)`），实际输出周期被拉到 16–24 ms，见 §6.5。

### 6.5 双周期：2 ms 解算 / 16–24 ms 执行

| 环节 | 名义周期 | 实际 | 偏差来源 |
| --- | --- | --- | --- |
| PID 采样（`D_T`） | 2 ms | 2 ms（`Chassis_ResolutionTask` + `osDelay(2)`） | 任务节拍量化，抖动 1 ms |
| 轮速目标更新 | 2 ms | 2 ms | 每次解算都刷新 `Target_Wheel_Omega` |
| **电机指令下发** | — | **16–24 ms**（一轮 `Start_Motor` 4×`osDelay(3)` + `Output_To_Motor` 4×`osDelay(3)`） | 输出任务阻塞在 `osDelay` |
| 控制类型生效 | — | 2 ms + 16–24 ms | 两级滞后 |

**后果一：积分与微分的标定偏差。** PID 内部的 `Integral_Error += D_T·e` 与 `d_out = K_D·Δe/D_T` 都假设真实周期是 2 ms。但**被控对象的实际输入周期是 16–24 ms**，也就是控制回路存在 14–22 ms 的纯滞后。表现出来是：`K_P` 需要比理论值低得多才能稳定，`K_D` 会放大测量噪声（因为 `Δe` 里混入了 2 ms 内的真实位移，除以 2 ms 放大了 500 倍）。这个量级已经接近位置环的振荡边界，**是当前最值得先修的时序问题**。

**后果二：四轮不同步。** 一次输出内，0 号轮在 t、1 号轮在 t+3、2 号轮在 t+6、3 号轮在 t+9 ms 收到指令（每台约 2–3 ms）。原地自转时，这种错位会表现为轻微的车体摆动；直行时影响可忽略。

**后果三：失能响应变慢。** 真正的安全动作（四轮失能）要等"下一个输出周期 + 8–12 ms"，最坏约 36 ms。

**后果四：`Start_Motor` 与 `DISABLE` 打架。** `robot.cpp:202-206` 每轮先 `Start_Motor()`（四轮使能）再 `Output_To_Motor()`（`DISABLE` 时四轮失能）。在失能状态下，电机每 16–24 ms 被"使能→失能"切换一次。虽然不至于让车动起来，但会加速驱动器状态机翻转、增加发热，也让"失能"语义变得不干净。建议把 `Start_Motor()` 移到 `Robot_Init` 末尾只调一次。

### 6.6 失能不冻结 PID

当前流程：**无论什么控制类型，`Resolve_PID` 与 `Dynamics_Inverse_Resolution` 都执行**；`DISABLE` 只在输出层把电机失能（`Set_Status_DISABLE`）。

这带来两个问题（增益为 0 时不会暴露；只要上位机通过 Synex 写入了 `kp/ki`，就会暴露）：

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
| 参与编译 | ✔ | `CMakeLists.txt`；`build/Debug/.../crt_mw.cpp.obj` |
| 实例化 | ✔ | `robot.cpp:20`（`Class_Chassis_MW Chassis;`） |
| `Init` 调用 | ✔ | `robot.cpp:137`（`Chassis.Init(&ops);`） |
| 解算任务 | ✔ | `StartChassis_ResolutionTASK`（`robot.cpp:209-220`），`osDelay(2)`，每轮把 Synex 的目标刷进对象 |
| 输出任务 | ✔ | `StartChassis_ControlTASK`（`robot.cpp:199-207`），死循环，每轮先 `Start_Motor()` 再 `Control_PeriodElapsedCallback()` |
| OPS 实例 | ✔ | `robot.cpp:19`（`Class_OPS ops;`） |
| OPS 串口绑定 | ✔ | `robot.cpp:134-135`（`ops.Init(&huart1)` + `UART_Init(&huart1, ..., 264)`） |
| 目标量来源 | ✔ | Synex（`huart6`）写 `Target_Global_X/Y`、`Target_Yaw`（`robot.cpp:60-117`），解算任务每 2 ms 转发 |
| 参数来源 | ✔ | Synex 写 `kp/ki/kd`（`robot.cpp:80-97`） |
| 电机使能 | ✔ | `Start_Motor()` 每轮发 `0xFA`（位置不合理，见 §6.5） |
| **100 ms 存活检测** | **✘** | 全树没有 `ops.TIM_100ms_Alive_PeriodElapsedCallback()` 调用点 → `OPS_Status` 永远停留在初值 `OPS_Status_ENABLE` |
| 进入最终固件 | ✔ | 已被 `robot.cpp` 引用，不再被 `--gc-sections` 回收 |

结论：**底盘已经在跑**。当前最需要补的不是接线，而是三件事：① 符号约定（本次已改代码，需按 §3.7 逐项确认）；② 100 ms 存活检测缺失（OPS 掉线不会被发现）；③ 输出周期 16–24 ms 与 `D_T = 2 ms` 不符。

### 7.2 当前接线（`robot.cpp`）与待修点

**① 对象与初始化**（`robot.cpp:19-20`、`134-137`）：

```cpp
Class_OPS ops;
Class_Chassis_MW Chassis;

// Robot_Init 内
ops.Init(&huart1);
UART_Init(&huart1, UART_OPS_Call_Back, 264);   // 缓冲需覆盖 263 B 状态帧
Chassis.Init(&ops);
```

**② 解算任务**（`robot.cpp:209-220`）：

```cpp
void StartChassis_ResolutionTASK(void *argument)
{
  for (;;)
  {
    Chassis.Set_Target_Global_X(Target_Global_X);   // Synex 发布的目标
    Chassis.Set_Target_Global_Y(Target_Global_Y);
    Chassis.Set_Target_Angle(Target_Yaw);
    Chassis.TIM_2ms_Resolution_PeriodElapsedCallback();
    osDelay(2U);
  }
}
```

**③ 输出任务**（`robot.cpp:199-207`）：

```cpp
void StartChassis_ControlTASK(void *argument)
{
  for (;;)
  {
    Chassis.Start_Motor();                     // 每轮 4×osDelay(3)
    Chassis.Control_PeriodElapsedCallback();   // 内部再 4×osDelay(3)
  }
}
```

**待修点（按优先级）**：

| # | 问题 | 影响 | 建议 |
| --- | --- | --- | --- |
| 1 | 没有调用 `ops.TIM_100ms_Alive_PeriodElapsedCallback()` | OPS 掉线/没接线时 `Get_Status()` 仍是 `ENABLE`，底盘会继续用最后一帧（或全 0）位姿闭环 | 在解算任务里每 50 个 2 ms 周期调一次（见下） |
| 2 | `Start_Motor()` 放在输出任务循环里 | 每轮"使能→失能"切换；输出周期 +8–12 ms | 移到 `Robot_Init` 末尾，只调用一次 |
| 3 | `D_T = 0.002` 与实际输出周期不符 | I/D 项失真，位置环易振荡 | 缩短输出周期（§9 补丁 C），或把 `D_T` 改成实测值 |
| 4 | 解算用 `osDelay(2)` 而非 `osDelayUntil` | 周期 2–3 ms 抖动，长期累积漂移 | 改成绝对节拍 |

**100 ms 存活检测的最小补法**（放在 `StartChassis_ResolutionTASK` 里）：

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

    if (++div_100ms >= 50)
    {
      div_100ms = 0;
      ops.TIM_100ms_Alive_PeriodElapsedCallback();   // 漏掉这行，OPS 永不掉线
    }

    tick += 2;
    osDelayUntil(tick);                               // 绝对节拍，不累积漂移
  }
}
```

> ⚠ 补上之后行为会**变化**：OPS 若真的没在发帧，底盘会在 100–200 ms 内进入 `DISABLE`（现在是永远 `NORMAL`）。这既是安全改进，也可能让"原本能动"的车突然不动——先把 OPS 通信确认好再加。

### 7.3 参数整定顺序与建议初值

顺序不能颠倒（先符号、后增益、再限幅）：

1. **符号验证**（§7.4 第 2–7 步）——增益全 0 时先确认坐标链与轮向，否则后面所有调参都是在错误的基础上做的。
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

按下表逐步执行，**任何一步不符预期都不要进入下一步**。轮子先架空，`K_P` 从 0 或极小值开始。

| # | 测试 | 预期 | 不符时 |
| --- | --- | --- | --- |
| 1 | CAN 通路：控制类型置 `NORMAL`，抓 CAN1 | 每轮 8 帧有效速度帧 + 4 帧使能帧；ID `0x1001`（扩展帧）；帧头 `0xC5`、帧尾 `0x5C`、校验和正确；地址依次 1–4 | 检查从站地址、`drv_can` 过滤器和 `CAN_Start` |
| 2 | 符号-电机：令 `Global_X` 比实测**小** 100 mm（前进），观察四轮（架空） | 四轮都**前滚**：从各自外侧看，左轮逆时针、右轮顺时针；`Target_Wheel_Omega = [+,+,−,−]` | 四轮转向整体相反 → `Motor_Direction` 四个符号同时取反；只有一侧反 → 查接线/地址 |
| 3 | 符号-横移：令 `Global_Y` 比实测**大** 100 mm（左移） | 左前、右后反转；左后、右前正转；`Target_Wheel_Omega = [−,+,+,−]` | 若变成 `[+,−,−,+]` → 轮位镜像（注释图上排不是车头），或 `vy` 列符号 |
| 4 | 符号-自转：`K_P_yaw=0.05`，目标航向 = 实测 +30° | 误差 = 当前 − 目标 = −30° → PID 输出为负 → ω < 0；**四轮指令全正** `[+,+,+,+]`；车体顺时针转，OPS yaw **增大** 30°（若目标给实测 −30°，则四轮全负、逆时针转、yaw 减小） | 车体转向相反或误差发散 → `OPS_Yaw_Direction` 改为 −1.0f |
| 5 | 轴向-X：手动把车沿车头方向推 500 mm | `Global_X` **减少**约 500，`Global_Y` 基本不变 | `Global_X` 增大 → 固定映射 X 符号反了（§5.8 第 146 行） |
| 6 | 轴向-Y：手动把车向左推 500 mm | `Global_Y` **增加**约 500 | 减小 → 固定映射 Y 符号反了（§5.8 第 147 行） |
| 7 | 航向符号：手动把车头顺时针转 30° | OPS `Yaw` **增加**约 30° | 减小 → 改 `OPS_Yaw_Direction`（与第 4 步同一个开关） |
| 8 | 在线检测：拔掉 OPS 串口 | 1–2 个 100 ms 周期内控制类型变 `DISABLE`，电机失能 | **当前一定不会变**（100 ms 回调没被调度，§7.1），先按 §7.2 补上 |
| 9 | 上下文断言：在输出回调入口加 `configASSERT(xPortIsInsideInterrupt() == 0)` | 不触发 | 说明被挂到了定时器中断 → 立即改回任务 |
| 10 | 时序：翻转 GPIO 包住解算回调 | 约 2 ms 一次 | 检查任务优先级与 `osDelayUntil` |
| 11 | 时序：翻转 GPIO 包住输出回调 | 16–24 ms 一次，且**不阻塞更久** | >24 ms：检查 CAN 是否在重发（终端电阻、波特率、节点掉线） |
| 12 | 闭环：`K_P=0.001`、目标前移 200 mm | 车沿车头方向走约 200 mm 停住，超调小 | 方向反 → 回到第 2–6 步；振荡 → 降 `K_P`、修时序 |

> 第 2–7 步与 §3.7 的"按现象定位"表一一对应。**先全部通过再调增益**，否则调参是在补偿符号错误，越调越乱。

### 7.5 与 OPS 联调的注意事项

1. **`Init` 顺序**：先 `OPS.Init` + `UART_Init`，等收到至少一帧遥测，再 `Chassis.Init(&OPS)`。否则初始航向被锁成 0°。
2. **波特率**：921600 8N1，与 `USART1` 现有配置一致；不要复用 `huart6`（Synex 占用）。
3. **上电零点**：`Target_Angle = Angle_Yaw`、`Target_Global_X/Y = 0`。若 OPS 上电时全局坐标不是 (0,0)，调用方应在使能前把目标设成当前实测值（相当于"原地保持"），否则车会先向原点方向冲。组合根通过 Synex 下发目标，所以**上位机连上后第一件事应该是把 X/Y 目标写成当前实测值**。
4. **目标方向语义**：`Target_Global_X/Y` 是 **OPS 世界坐标**。由于实测 `+X` 指向车后、`+Y` 指向车左，"向前走 100 mm"对应 `Target_Global_X = 实测 X − 100`。如果上位机习惯"前正左正"，应在发布端做一次取反，而不是在底盘里改。
5. **100 ms 存活检测当前没有调度**：`OPS_Status` 停留在初值 `ENABLE`，所以"拔掉 OPS"不会被发现（旧文档写的"漏调用 → 永不使能"与实际相反）。按 §7.2 补上后，掉线会在 100–200 ms 内被识别。
6. **航向回绕**：OPS 的 yaw 在 ±180° 处会突变。`Get_Shortest_Yaw_Error` 的归化已处理该情况，但**日志/上位机显示**若直接用 `Angle_Yaw`，会看到跳变，属正常。

---

## 8 静态验证与数据

本章数字来自独立复核脚本（Python，Python 3 浮点双精度）与本次 `Debug` 构建的编译产物。

### 8.1 逆解与正解往返复核

把代码的完整链路按顺序展开成一个可逆的模型：

```text
世界速度 --M--> 上电车体 --R(ψ)--> 车体 (vx,vy) --逆解--> 四轮前滚 w
        --Motor_Direction--> 电机指令 --反极性--> 四轮前滚 w --正解--> 车体 (vx,vy)
        --反变换--> 世界速度
```

对 73 个航向（−180°…180°，步长 5°）× 6 组车体运动（含纯平动、纯横移、纯自转、混合）做往返，最大偏差 **3.33e-16**；`vx²+vy²` 守恒到浮点极限。

单点抽查（`R = 0.0375`、`k = 0.3`）：

| 车体运动 (vx, vy, ω) | 四轮前滚 w[0..3] | 电机指令 | 正解回代 |
| --- | --- | --- | --- |
| (1, 0, 0) | 26.667 ×4 | (26.667, 26.667, −26.667, −26.667) | (1, 0, 0) |
| (0, 1, 0) | (−26.667, 26.667, −26.667, 26.667) | (−26.667, 26.667, 26.667, −26.667) | (0, 1, 0) |
| (0, 0, 1) | (−8, −8, 8, 8) | (−8, −8, −8, −8) | (0, 0, 1) |
| (0.3, 0.4, −0.5) | (1.333, 22.667, −6.667, 14.667) | (1.333, 22.667, 6.667, −14.667) | (0.3, 0.4, −0.5) |

对照旧版：旧代码的指令符号 = 本版指令 × {−1, −1, +1, +1}，即"左侧两轮取反"。这是**唯一**的公式层差异，来源就是电机极性约定（§3.2）。逆解的分母、`kx/ky` 组合、`ω` 列结构都没有变。

### 8.2 坐标链前向积分复核

方法：给定世界速度 → 按代码计算车体系速度 → 用车体前/左单位向量还原为地面速度 → 与期望比较。

| 当前 yaw ψ | 期望世界速度 | 代码算出的车体系速度 | 还原的地面速度 | 误差 |
| --- | --- | --- | --- | --- |
| 0° | (1, 0) | (−1.0000, 0.0000) | (1.0000, 0.0000) | 0 |
| 45° | (1, 0) | (−0.7071, −0.7071) | (1.0000, 0.0000) | 0 |
| 90° | (1, 0) | (0.0000, −1.0000) | (1.0000, 0.0000) | 0 |
| 180° | (1, 0) | (1.0000, 0.0000) | (1.0000, 0.0000) | 0 |
| −90° | (1, 0) | (0.0000, 1.0000) | (1.0000, 0.0000) | 0 |

全参数扫描（73 个航向 × 4 个世界速度）最大偏差 **3.33e-16**。复合矩阵 `R(ψ)·M` 的行列式恒为 **−1**（反射），所以它保模长但不保"手性"——这正是"OPS 轴向相对车体成镜像"的数学体现。

与旧版对照（旧版 `M` 是 +90° 旋转）：

| 变体 | ψ=90° 时的地面速度（期望 (1,0)） | 结论 |
| --- | --- | --- |
| 旧版 `R(ψ)·M_old`（世界 +X = 车左） | ≈ (0, +1) | 90° 误差 |
| 只用 `R(−ψ)` 且无固定映射 | (0, −1) | 90° 误差，方向随 ψ 变化 |
| **本版：固定映射 `(−1,+1)` + `R(ψ)`** | **(+1, 0)** | ✔ |

### 8.3 时间与带宽预算

| 项 | 数值 | 依据 |
| --- | --- | --- |
| RTOS 节拍 | 1 ms | `configTICK_RATE_HZ = 1000` |
| `osDelay(2)`（解算周期） | 1–2 ms | `vTaskDelay(n)` 在 `tick+n` 边界唤醒 → 实际解算周期 2–3 ms |
| `osDelay(3)`（输出节流） | 2–3 ms | 同上 |
| 解算回调耗时 | 约 15–30 µs | 含 1 次 `fmod`、3 次 PID、2 次 DSP 三角 |
| 输出回调耗时 | 8–12 ms（其中计算 <50 µs） | `Output_To_Motor` 的 4 × `osDelay(3)` |
| 控制任务一轮 | 16–24 ms | `Start_Motor` + `Output_To_Motor` 各 4 × `osDelay(3)` |
| CAN 位率 | 1 Mbit/s（tq = 47.62 ns，21 tq/bit） | APB1 42 MHz / 2 / 21 |
| 单台电机 2 帧 | 222 µs | 131 + 91 bit |
| 一轮 8 帧（速度）+ 4 帧（使能） | 888 + 364 µs | 使能帧 DLC=4，约 91 bit |
| CAN1 负载 | 约 4%–8% | 1.25 ms ÷ (16–24 ms) |
| 邮箱数 | 3（可容纳 1 台电机） | bxCAN |
| 最小安全间隔 | 222 µs | 实际用 2–3 ms，余量 9–13.5× |

### 8.4 量纲与增益换算表

| 量 | 符号 | 单位 | 备注 |
| --- | --- | --- | --- |
| OPS 位置 | `Global_X/Y` | mm | 世界系，+X 向后、+Y 向左 |
| OPS 航向 | `Yaw` | deg，顺时针正 | ±180° 回绕 |
| 位置目标 | `Target_Global_X/Y` | mm | 同一世界系 |
| 位置 PID 输入/输出 | — | mm → m/s | 增益单位 `(m/s)/mm` |
| 航向 PID 输入/输出 | — | deg → rad/s | 增益单位 `(rad/s)/deg` |
| 航向环死区 | `Dead_Zone` | deg | 0.01 |
| 车体系速度 | `vx_body/vy_body` | m/s | 前 / 左 |
| 角速度 | `omega` | rad/s，逆时针正 | — |
| `rotation` | `ω·k` | m/s | 轮心切向线速度 |
| 四轮前滚 | `wheel_forward[i]` | rad/s | 前滚为正 |
| 轮目标 | `Target_Wheel_Omega[i]` | rad/s | 电机正方向（逆时针为正） |
| 几何 | `R`、`lx`、`ly`、`k` | m | **0.0375 / 0.150 / 0.150 / 0.300** |
| 驱动器指令 | — | RPM | `rad/s × 60/(2π) ÷ 减速比` |

**增益换算速查**：

| 想要的物理含义 | 增益取值 | 验算 |
| --- | --- | --- |
| 位置环：1 mm 误差 → 1 mm/s | `K_P = 0.001` | 1 mm × 0.001 = 0.001 m/s ✔ |
| 位置环：1 mm 误差 → 5 mm/s | `K_P = 0.005` | — |
| 照抄旧版速度环 `K_P = 7.0` | 等效 7000 s⁻¹ | 误差 1.14 mm 即撞 `Out_Max = 8 m/s` |
| 航向环：1° 误差 → 1 °/s | `K_P = 0.01745` | 1° × 0.01745 = 0.01745 rad/s ≈ 1 °/s ✔ |
| 轮速换算 | 1 m/s → 26.67 rad/s → 254.6 RPM | `1/0.0375`、`× 60/(2π)` |

### 8.5 控制类型状态真值表

见 §6.1（此处不重复），另附"谁能改变它"的权限表：

| 写入源 | 能写入的值 | 时机 |
| --- | --- | --- |
| 成员初始化 | `NORMAL`（不是 `DISABLE`） | 对象构造 |
| `Set_Chassis_Control_Type(DISABLE)` | `DISABLE` | 立即 |
| `Set_Chassis_Control_Type(NORMAL)` | 不写入（只解锁） | — |
| 解算回调（`Manual_Disable == false`） | `NORMAL` / `DISABLE` | 每 2 ms |

### 8.6 资源占用

| 项 | 数值 | 说明 |
| --- | --- | --- |
| 3 × `Class_PID` | 3 × 80 B = 240 B | 19 个 float + 1 个枚举 |
| 4 × `Class_Motor_PD42S1` | 4 × 32 B = 128 B | 句柄、地址、减速比、边界、标志 |
| 底盘自身成员 | 52 B | 3 个几何常量 + 4 个 float（`Target_Angle`、`Target_Global_X/Y`、`Angle_Yaw`）+ `float[4]` + `bool` + `enum` |
| **实例总 RAM** | **≈ 420 B** | 静态存储期，无堆分配 |
| 栈峰值（解算路径） | **200–300 B** | 编译器实测，见 §5.10 |
| 栈峰值（输出路径） | **≈ 200 B** | 同上 |
| 代码尺寸 | 约 1–1.5 KB | 估算，实际由链接器决定 |
| 本次构建固件占用 | RAM 29,584 / 131,072 B（22.57%）；FLASH 33,936 / 1,048,576 B（3.24%） | `build/Debug/EI.elf` 链接输出 |

余量充足，接线的成本主要在时序和配置，不在资源。

---

## 9 风险与改进建议

### 9.1 风险分级

| 编号 | 严重度 | 问题 | 触发条件 | 后果 | 建议 |
| --- | --- | --- | --- | --- | --- |
| R1 | **致命** | 符号约定三项未逐项验证 | 换电机/换 OPS/改接线 | 方向整体错、横移变自转、航向发散 | 按 §3.7 / §7.4 第 2–7 步逐项确认 |
| R2 | **高** | PID 增益默认全 0 | 上位机未下发参数 | 输出恒 0，车不动 | 按 §7.3 整定，或确认 Synex 已下发 |
| R3 | **高** | `osDelay` 用在中断上下文 | 把输出回调挂到定时器 | 延时被整段跳过（`osDelay` 直接返回 `osErrorISR`，不报错）→ 8 帧挤爆 3 个邮箱 → **每周期只有 1 台电机被刷新**，其余三轮停在旧目标 | 输出只放任务；入口加断言（§7.4 第 9 步） |
| R4 | **高** | 电机极性只改一侧 | 现场只改了左轮或右轮 | 发前进却自转、发自转却前进、发横移不动 | 只改 `Motor_Direction`，四个符号必须同时处理 |
| R5 | **高** | OPS 空指针 / 未 `Init` | 传 `nullptr` 或不调 `Init` | 传 `nullptr` 时崩在 `Init` 第 46 行的解引用（F407 上 `0x00000000` 别名到 Flash、可读，因此更可能是**读出垃圾航向且不崩溃**）；不调 `Init` 则崩在第一个解算周期 | `Init` 内加 `configASSERT(__OPS != nullptr)`；两个回调入口加判空 |
| R6 | **高** | `D_T=2 ms` 与 16–24 ms 执行周期不符 | 默认接线 | I/D 标定失真、回路纯滞后 14–22 ms | 缩短输出周期（§6.4 改进 1/2），或在 `D_T` 中如实填写 |
| R7 | **中** | 失能不冻结 PID | `K_I≠0` 且失能一段时间 | 重新使能冲击 | 补丁 A（§9.2） |
| R8 | **中** | 无 NaN/无效值防护 | OPS 解码异常 | NaN 转成天文数字转速指令而非 0 | 补丁 B |
| R9 | **中** | `Out_Max = 8 m/s` 形同虚设 | 默认 | 失去最后一道速度保护 | 收紧到 0.5–1.0 m/s |
| R10 | **中** | 无电机在线检测、无反馈 | 任一台电机掉线 | 三轮跑一轮停，无人知晓 | 给 `hcan1` 挂 RX 回调；或在驱动层加发送失败计数 |
| R11 | **低** | `DISABLE` 时与 `Start_Motor` 打架 | 输出任务每轮先使能再失能 | 驱动器状态机反复翻转、发热 | 把 `Start_Motor()` 移到 `Init` 后只调一次 |
| R12 | **低** | 4 个 float 跨上下文无保护 | 高并发 | 极偶发的轮速不一致 | 读侧加临界区 |
| R13 | **低** | 两次 CAN 发送非原子 | 邮箱在两次发送之间被释放 | 8 B 与 3 B 两帧顺序可能颠倒 | 驱动层加锁或在两次发送间不释放；检查第二次发送返回值 |
| R14 | **低** | 航向环无 setter、全局无 getter | 调试/整定 | 只能改源码或绕过封装 | 补齐 `Set_Yaw_*` 与 `Get_*` |
| R15 | **文档** | 设计说明与实现不一致（已修订） | 有人照旧文档改代码 | 引入 90°/镜像错误 | 本次已更新三份文档；以本文 §3 为准 |
| R16 | **中** | 100 ms 存活检测未调度 | 默认接线 | OPS 掉线不被发现 | 按 §7.2 补 50 次分频调用 |
| R17 | **中** | 两个符号常量只能改源码 | 现场换电机/换 OPS | 需要重新编译烧录 | 可改成可由上位机写的成员变量，但会牺牲 `constexpr` |
| R18 | **中** | `Chassis_Control_Type` 初值 `NORMAL` | 上电后 OPS 已在线 | 解算任务尚未刷类型时可能短暂发速度帧；目标默认 (0,0) 还会让车朝原点冲 | 初值改回 `DISABLE`，或在 `Robot_Init` 里先 `Set(DISABLE)` |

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

    if (enable)
    {
      Motor_Wheel[i].Set_Target_Omega(Target_Wheel_Omega[i]);
    }
    else
    {
      Motor_Wheel[i].Set_Status_DISABLE();
    }
  }
}
```

效果：总线健康时几乎不等待，输出周期从 8–12 ms 降到 <1 ms；总线异常时退化为每台电机等待，不会静默丢帧。**注意**：这个改法需要包含 `can.h`（已由 `dvc_motor_pd42s1.h` 间接带入），并且等待循环必须有超时保护（上面版本在总线彻底停摆时会每轮最多等 4 个节拍，即 4 ms，不会死等）。若按 §6.4 的"轮转刷新"方案改，则每次只发一台，周期可稳定到 2 ms。

---

## 10 附录

### 10.1 成员变量速查

| 成员 | 类型 | 单位/取值 | 可见性 | 作用 |
| --- | --- | --- | --- | --- |
| `Wheel_Radius` | `const float` | m，**0.0375** | protected | 轮半径 |
| `Wheel_Point_X` | `const float` | m，**0.150** | protected | 半轴距 |
| `Wheel_Point_Y` | `const float` | m，**0.150** | protected | 半轮距 |
| `PID_Global_X/Y` | `Class_PID` | mm → m/s | **public** | 世界系位置环 |
| `PID_YawAngle` | `Class_PID` | deg → rad/s | **public** | 航向环 |
| `OPS` | `Class_OPS *` | — | **public** | 位姿来源，默认 `nullptr` |
| `Motor_Wheel[4]` | `Class_Motor_PD42S1` | rad/s | **public** | 四轮执行器（下标 0–3 ↔ 地址 1–4） |
| `Target_Angle` | float | deg，顺时针正 | protected | 目标航向 |
| `Target_Global_X/Y` | float | mm，+X 向后、+Y 向左 | protected | 目标位置 |
| `Angle_Yaw` | float | deg，顺时针正 | protected | 缓存实测航向 |
| `Target_Wheel_Omega[4]` | float | rad/s，**已含电机极性** | protected | 解算→输出的交接区 |
| `Manual_Disable` | bool | — | protected | 手动否决使能 |
| `Chassis_Control_Type` | enum | 初值 `NORMAL` | protected | 实际控制类型 |

> 文件级常量（不属于类）：`OPS_Yaw_Direction`（`+1` = 俯视顺时针为正）、`Motor_Direction[4]`（`{+1,+1,−1,−1}` = 从轮外侧看逆时针为正）。

### 10.2 接口速查

| 接口 | 上下文 | 阻塞 | 说明 |
| --- | --- | --- | --- |
| `Init(Class_OPS *)` | 启动前 | 否 | 不使能电机、不发帧 |
| `TIM_2ms_Resolution_...()` | 任意（建议任务） | 否 | 纯计算 |
| `Control_PeriodElapsedCallback()` | **必须任务** | **是（8–12 ms）** | 内部 4×`osDelay(3)` |
| `Start_Motor()` | **必须任务** | **是（8–12 ms）** | 4×`Set_Status_ENABLE` + 4×`osDelay(3)`；建议只调一次 |
| `Get_Chassis_Control_Type()` | 任意 | 否 | 读实际类型 |
| `Set_Chassis_Control_Type(x)` | 任意 | 否 | 只能否决，不能强制使能 |
| `Set_Target_Angle/Global_X/Y/Global_Position` | 任意 | 否 | 纯赋值，无校验 |
| `Set_XY_*`（9 个） | 任意 | 否 | 成对写 X/Y PID |
| 保护方法（4 个） | 内部 | — | `Resolve_PID`、`Dynamics_Inverse_Resolution`、`Output_To_Motor`、`Get_Shortest_Yaw_Error` |

### 10.3 行号索引

**`crt_mw.h`（281 行）**

| 行 | 内容 |
| --- | --- |
| 1–6 | 守卫与包含 |
| 8–34 | **坐标与符号约定**（5 条） |
| 36–43 | `Enum_Chassis_Control_Type` |
| 45–50 | 类注释（接口契约） |
| 51–64 | 类声明 + 公有数据成员 |
| 66–100 | 公有接口声明 |
| 102–135 | 保护成员 + 内部方法声明 |
| 137–144 | `Get_Chassis_Control_Type` |
| 146–161 | `Set_Chassis_Control_Type` |
| 163–195 | 目标量 setter（4 个） |
| 197–249 | X/Y PID 参数 setter（6 个） |
| 251–279 | 变速积分 / 积分分离 setter（3 个） |
| 281 | `#endif` |

**`crt_mw.cpp`（218 行）**

| 行 | 内容 |
| --- | --- |
| 1–3 | 包含 |
| 5–11 | 轮组编号注释 |
| 13–35 | 匿名命名空间：`OPS_Yaw_Direction`、`Motor_Direction[4]` |
| 37–62 | `Init` |
| 64–80 | `TIM_2ms_Resolution_PeriodElapsedCallback` |
| 82–89 | `Control_PeriodElapsedCallback` |
| 91–103 | `Get_Shortest_Yaw_Error` |
| 105–132 | `Resolve_PID` |
| 134–177 | `Dynamics_Inverse_Resolution` |
| 179–208 | `Output_To_Motor` |
| 211–218 | `Start_Motor` |

### 10.4 符号与单位约定总表

| 概念 | 符号 | 正方向 | 单位 |
| --- | --- | --- | --- |
| OPS 世界系 X | `Global_X` | **车体后方**（前进使其减小） | mm |
| OPS 世界系 Y | `Global_Y` | **车体左方**（左移使其增大） | mm |
| 车体系 X | `vx_body` | 车头向前 | m/s |
| 车体系 Y | `vy_body` | 车体向左 | m/s |
| 车体角速度 | `omega` | 俯视**逆时针** | rad/s |
| OPS 航向 | `Angle_Yaw` | 俯视**顺时针** | deg，±180° 回绕 |
| 目标航向 | `Target_Angle` | 俯视**顺时针** | deg |
| 航向误差 | `yaw_error` | `OPS_Yaw_Direction × (当前 − 目标)`；正 = 需要逆时针修正 | deg，[−180, 180) |
| 车轮前滚 | `wheel_forward[i]` | 车轮向前滚 | rad/s |
| 电机指令 | `Target_Wheel_Omega[i]` | 从轮外侧看**逆时针** | rad/s |
| 世界→车体固定映射 | `M` | 车体 +X = OPS −X，车体 +Y = OPS +Y（反射） | — |
| 电机极性 | `Motor_Direction` | `{+1, +1, −1, −1}` | — |
| 航向手性 | `OPS_Yaw_Direction` | `+1` = 俯视顺时针为正 | — |

### 10.5 术语

| 术语 | 说明 |
| --- | --- |
| OPS | 里程计定位传感器（Odom1lite OPS V2），串口 921600，输出世界位置 mm 与航向 deg |
| PD42S1 | 42 型闭环步进驱动器，CAN 扩展帧，速度/位置双模式，支持从站地址 0x01 起 |
| 逆解 / 正解 | 车体速度 → 轮速；轮速 → 车体速度 |
| `rotation` | 自转项 `ω·(lx+ly)`，单位 m/s，作为四轮共同叠加量 |
| 车轮前滚为正 | 逆解公式的物理量纲基准；与电机正方向相差一个左右镜像符号 |
| `Motor_Direction` | 把"前滚为正"翻译成"电机逆时针为正"的四个符号 |
| `OPS_Yaw_Direction` | 航向手性开关，同时作用于航向环与坐标变换 |
| 固定映射 `M` | OPS 世界系 → 上电车体系的轴向映射，是反射不是旋转 |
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

*本文档基于静态阅读、独立数学复核（Python 全链路往返，误差 3.3e-16）与 `Debug` 构建验证；**未上机**。上机前务必按 §3.7 / §7.4 逐项确认符号约定。*
