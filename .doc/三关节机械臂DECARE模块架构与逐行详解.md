# 三关节机械臂 Decare 模块（`crt_decare`）：架构与逐行代码详解

> 讲解对象：`Code/App/Arm/crt_decare.h`（84 行）与 `Code/App/Arm/crt_decare.cpp`（108 行）。
> 文档日期：2026-11-16。
> 工程位置：`D:/EI`，STM32F407IGHx（CubeMX 工程 `EI.ioc`）+ FreeRTOS + STM32Cube HAL。
> 数据来源：2026-11-16 00:21 的 `build/Debug` 目标文件与同次 `-fstack-usage` 输出；对象布局用 ST ARM Clang 21.1.1 的 `-Xclang -fdump-record-layouts` 导出复核；编译选项为 `-mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard -Wall -Og -g3 -std=gnu++17`。**未上机，未接实物。**
> 本次同步：①关节接口由"角度"改为直接传"编码器计数"，删除 `lround(角度 × 51200 / 360)`；②夹爪枚举由"枚举值即角度"改为逻辑状态 `Open/Closed`，标定角度移到 `.cpp` 的 `Gripper_Angle_Of`；③`Set_Pose` 增加四参数重载，结构体版本委托给四参数版本；④`robot.cpp` 中关节目标改为 `int` 编码器计数，Serialplot 输出类型改为 `INT32`。

---

## 目录

- 0 结论摘要
- 1 模块概览（定位、两个文件、依赖树、分层、同层对比、设计决定）
- 2 系统架构（三条路径、生命周期、上下文、指令通路、反馈通路、节拍、资源、内存布局）
- 3 硬件与配置契约（CAN2、TIM1、地址、过滤器、违约后果）
- 4 `crt_decare.h` 逐行讲解
- 5 `crt_decare.cpp` 逐行讲解
- 6 关键机制专讲（编码器直传、3 tick 延时、轮询游标、广播回调、Init 时序、夹爪标定、无限位、开环）
- 7 与上层集成（`robot.cpp` 组合根、任务循环、共享变量、接入清单）
- 8 静态验证与数据（尺寸、栈、布局、标定表、运动时间、CAN 负载、注释审计）
- 9 风险、限制与改进建议
- 10 附录（接口速查、行号索引、术语、相关文件）

阅读建议：想快速建立整体印象看第 0、1、2 章；要改代码看第 4、5、9 章；要核对参数看第 3、8 章。

---

## 0 结论摘要

| 维度 | 结论 |
| --- | --- |
| 代码规模 | 头文件 84 行（2 个用户类型 + 1 个常量 + 1 个类声明 + 8 个公有接口），源文件 108 行（8 个函数定义，另有一个匿名命名空间的标定函数）；目标文件代码段 618 B，`.ARM.exidx` 64 B |
| 封装本质 | **组合门面（facade over composition）**：3 × `Class_Motor_PD42S1` + 1 × `Class_Motor_Servo`，对外暴露"三个关节编码器目标 + 夹爪逻辑状态" |
| 职责边界 | 不初始化 CAN/TIM/GPIO、不注册接收回调、不创建任务、不做运动学、不做参数校验、不做零点标定 |
| 单位约定 | 关节：**直接是编码器计数**（51200 counts/圈），模块内不做任何换算；夹爪：`Open/Closed` 逻辑枚举，135°/110° 的标定只在 `.cpp` 的 `Gripper_Angle_Of` 里出现 |
| 时序特征 | 每个关节命令后 `osDelay(3)`（实际 2~3 ms），一次 `Set_Pose` 阻塞 6~9 ms；`ArmTask` 循环约 7~11 ms（均值 ≈9 ms，≈111 Hz） |
| 反馈通路 | CAN2 中断 → 驱动解析 → `Position_Reached` 标志 → **无人读取**，机械臂当前是"开环指令 + 定点轮询" |
| 对象大小 | `Class_Arm_Decare` 136 B（3×32 + 36 + 1 + 3 B 填充），全局唯一实例 |
| 主要风险 | ①上电 `Init` 直接命令三个关节去编码器 0；②从未发送使能/急停；③无软限位（`INT_MAX/INT_MIN`）；④关节索引不校验；⑤`Set_Target_Position` 丢弃发送返回值且不检查空闲邮箱；⑥每约 9 ms 重复下发同一目标；⑦查询调度完全上移，驱动不再节流；⑧非限定枚举 `Open/Closed` 进入全局名字空间（当前工程未发现冲突） |

**一句话总结**：这是一个 192 行的"薄门面"——对下只做四件事（配置三个电机、直接转发编码器目标、把夹爪逻辑状态标定成舵机角度、把 CAN 中断广播给三个驱动），对上只提供"设目标、收反馈"两类能力。相比旧版，它不再承担"角度→编码器"的换算，因此更薄，但调用方必须自己以编码器计数思考。

---

## 1 模块概览

### 1.1 一句话定位

`Class_Arm_Decare` 是机械臂的**应用层组合对象**：持有 CAN2 上的三个 PD42S1 闭环步进（关节 1/2/3，从机地址 0x05/0x06/0x07）与 TIM1_CH1 上的一路 PWM 舵机（夹爪），把"三个关节编码器目标 + 一个夹爪逻辑状态"翻译成各设备驱动能接受的调用序列。

它不负责：

- **外设初始化**：CAN2、TIM1、GPIO 的配置在 `can.c` / `tim.c` / `main.c`；
- **回调注册**：`CAN_Init(&hcan2, ...)` 与 `CAN2_PD42S1_Rx_Callback` 的桥接在 `robot.cpp`；
- **任务调度**：`ArmTask` 的创建与循环体在 `robot.cpp`；
- **运动学**：没有正解、没有逆解、没有插补、没有轨迹规划；
- **安全逻辑**：没有软限位、没有碰撞检测、没有急停、没有使能管理；
- **单位换算**：关节目标必须由调用方以编码器计数给出；夹爪的"状态→角度"标定由本模块的 `.cpp` 内部完成。

### 1.2 两个文件

| 文件 | 行数 | 职责 |
| --- | --- | --- |
| `crt_decare.h` | 84 | 夹爪逻辑状态枚举、位姿结构体、初始化位姿常量、`Class_Arm_Decare` 接口声明、轮询游标成员 |
| `crt_decare.cpp` | 108 | 夹爪标定函数、设备初始化与初始位姿下发、关节/位姿设置接口、轮询游标推进、CAN 接收广播分发 |

包含关系（`→` 表示"包含"）：

```text
crt_decare.cpp
   ├── "crt_decare.h"
   │      ├── "dvc_motor_pd42s1.h"
   │      │      └── "drv_can.h"
   │      │             ├── "sys_timestamp.h" → "tim.h" / HAL
   │      │             ├── "can.h"            → stm32f4xx_hal.h
   │      │             └── <string.h>
   │      └── "dvc_motor_servo.h"
   │             └── "stm32f4xx_hal.h"（提供 TIM_HandleTypeDef、uint8_t）
   ├── "cmsis_os2.h"   （只用 osDelay）
   ├── "tim.h"         （只用 htim1）
   └── <limits>        （std::numeric_limits<int>）
```

设计要点：**头文件只包含设备头，不包含 RTOS 头**。`cmsis_os2.h` 与 `tim.h` 只出现在 `.cpp`，任何包含 `crt_decare.h` 的翻译单元都不会被迫拉进 FreeRTOS 的宏世界。代价是头文件把 `dvc_motor_pd42s1.h` 的整条依赖链一并带给所有包含者。

与旧版相比，`.cpp` 不再包含 `<cmath>`：角度换算删除后，`std::lround` 和 `double` 中间量都不需要了。剩下的 `<limits>` 只服务于 `Init` 里的"无限位"常量。

### 1.3 依赖与分层边界

```text
┌──────────────────────────────────────────────────────────────────────────────┐
│ 应用层 / 组合根                    Code/App/robot.cpp                        │
│   Class_Arm_Decare arm;   ← 全局唯一实例（robot.cpp:17）                     │
│   CAN2_PD42S1_Rx_Callback ← CAN2 回调桥接（robot.cpp:20-24）                 │
│   StartARMTASK            ← 唯一调度者（robot.cpp:118-128）                  │
└──────────────────────────────────────────────────────────────────────────────┘
                │ 使用「编码器计数 + 夹爪逻辑状态」语义，不碰 CAN/协议
┌───────────────▼──────────────────────────────────────────────────────────────┐
│ 应用-设备门面                     Code/App/Arm/crt_decare.*                  │
│   Class_Arm_Decare = 3 × Class_Motor_PD42S1 + 1 × Class_Motor_Servo          │
│   职责：组合、直接转发计数值、夹爪状态标定、调用序列、回调广播、轮询游标     │
└───────────────┬────────────────────────────────────────┬─────────────────────┘
                │ 编码器计数（原样）                     │ 目标角度（度，标定后）
┌───────────────▼────────────────────┐   ┌───────────────▼─────────────────────┐
│ 设备驱动 dvc_motor_pd42s1.*        │   │ 设备驱动 dvc_motor_servo.*          │
│   Set_Target_Position(int)         │   │   Set_Target_Angle(float)           │
│   协议组帧、校验和、分帧发送       │   │   角度→脉宽→CCR 换算、PWM 启停      │
│   查询帧发送、收帧地址过滤         │   │   角度限幅、占空比回读              │
└───────────────┬────────────────────┘   └───────────────┬─────────────────────┘
                │ CAN_Transmit_Data                      │ __HAL_TIM_SET_COMPARE
┌───────────────▼────────────────────┐   ┌───────────────▼─────────────────────┐
│ BSP drv_can.* + HAL CAN            │   │ HAL TIM1 + GPIO（PE9）              │
│   bxCAN 过滤器、发送邮箱、RX0 中断 │   │   1 MHz 计数时钟 / 50 Hz PWM        │
└───────────────┬────────────────────┘   └───────────────┬─────────────────────┘
```

依赖方向自上而下，**没有任何反向依赖**：`dvc_motor_*` 不知道机械臂存在，`drv_can` 不知道电机存在。这一层的存在意义是收敛"三个电机 + 一个舵机"的设备差异与调用序列；关节单位已经与设备驱动一致（编码器计数），因此门面在关节侧几乎是直通。

### 1.4 与同仓库同层模块的对比

同目录层级的另一个应用对象 `Class_Chassis_MW`（`Code/App/Chassis/Mecanum_for_42/crt_mw.*`）用的是同一套范式：

| 维度 | `Class_Arm_Decare` | `Class_Chassis_MW` |
| --- | --- | --- |
| 组合对象 | `Class_Motor_PD42S1 Motor_Joint[3]` + `Class_Motor_Servo Motor_Gripper` | `Class_Motor_PD42S1 Motor_Wheel[4]` + 3 个 `Class_PID` |
| 总线 | CAN2（绝对位置模式） | CAN1（速度模式） |
| 驱动模式 | `Init_Absolute_Position_Mode` | `Init_Speed_Mode` |
| 输入单位 | 关节编码器计数 + 夹爪逻辑状态 | 底盘 mm / deg / rad/s |
| 逐个下发时的延时 | `osDelay(3)`（保证 ≥2 ms） | `osDelay(2)`（保证 ≥1 ms） |
| 调度方式 | 任务内 `while(1)` + `osDelay(2)` | `TIM_2ms_*_PeriodElapsedCallback` 两个回调 |
| 反馈使用 | 解析但**不使用** | 依赖 OPS 遥测闭环 |
| 参数校验 | 声明为调用方责任 | 声明为调用方责任 |

可以看到两点：①"接口内含 `osDelay`、必须在任务上下文调用"是本仓库的应用层惯例；②两个类对"电机之间隔多久"的取值不一致（3 tick vs 2 tick），说明该值是经验值而非统一基准。

### 1.5 七个设计决定

| 设计 | 代码证据 | 带来的效果 | 代价 |
| --- | --- | --- | --- |
| 组合而非继承设备 | `crt_decare.h:53-54` | 四个设备的驱动逻辑零改动即可复用 | 设备对象是 `public`，外部可绕过门面直接调驱动 |
| 关节直传编码器计数 | `crt_decare.h:63,66,72`；`crt_decare.cpp:84` | 门面不再换算，代码最薄；与设备驱动单位一致 | 调用方必须自己换算/标定，单位细节上移到应用层 |
| 夹爪逻辑枚举 + 标定函数 | `crt_decare.h:16-20`；`crt_decare.cpp:16-26` | 标定集中在一处；类型安全；换舵机只改 `.cpp` | 多一次 `switch` 映射（编译器通常会内联） |
| `Set_Pose` 双接口 | `crt_decare.h:69,72` | 预设位姿用结构体、运行期直接传参都自然 | 取成员函数地址时需显式 `static_cast`；两个入口需保持语义一致 |
| 头文件只依赖设备头 | `crt_decare.h:9-10` | RTOS 头不外泄 | 间接带入整条 HAL 依赖链 |
| 接口内含 `osDelay` | `crt_decare.cpp:70` | 调用方不必知道"命令之间要隔 2 ms" | 接口有副作用、阻塞 6~9 ms、不能在中断里用 |
| 反馈广播给三个驱动 | `crt_decare.cpp:104-107` | 门面不认识报文格式，扩展第四轴只需加数组元素 | 每条报文被三个驱动各过滤一次（中断上下文） |

---

## 2 系统架构

### 2.1 三条运行路径

模块在运行时的调用方向只有三条，互相之间不共享任何缓冲区：

```text
① 初始化路径（任务上下文，上电后一次）
   StartARMTASK ──► arm.Init() ──► Motor_Joint[i].Init_Absolute_Position_Mode()
                              └──► Motor_Gripper.Init()  → HAL_TIM_PWM_Start()
                              └──► Set_Pose(Arm_Init_Pose) → 3 条 CAN 位置命令 + 1 次 CCR 写

② 指令路径（任务上下文，周期 ≈9 ms / ≈111 Hz）
   ArmTask 循环 ──► Set_Pose(j1, j2, j3, state)
                 └──► Set_Joint_Positions() ──► Set_Joint_Position() ×3
                                                   └──► 每关节 osDelay(3)
                 ──► Process_Position_Query() ──► 轮询第 N 个关节发一帧 0x30 查询

③ 反馈路径（CAN2 RX0 中断上下文，异步）
   CAN2 收帧 ──► HAL_CAN_RxFifo0MsgPendingCallback ──► CAN_Manage_Object.Callback_Function
             ──► CAN2_PD42S1_Rx_Callback ──► arm.CAN_RxCpltCallback()
             ──► Motor_Joint[0..2].CAN_RxCpltCallback()   （各自按从机地址过滤）
             ──► 命中者更新 volatile bool Position_Reached
```

三条路径的交点只有两处：`Class_Arm_Decare` 对象本身，以及 CAN2 硬件。前者由"只在一个任务里调用"保证串行；后者中，两段式位置命令之间由 3 ms 间隔保证不重叠，查询帧在最后一次关节延时之后才发出，也不会插进同一次 `Set_Target_Position` 的两帧之间。

### 2.2 对象生命周期

```text
定义  Class_Arm_Decare arm;            （robot.cpp:17，全局静态存储期）
  │    静态存储期，设备对象按类内默认值构造（无用户构造函数），
  │    Query_Motor_Index=0
  ▼
main() → MX_CAN2_Init / MX_TIM1_Init  （外设就绪）
  ▼
Robot_Init() → CAN_Init(&hcan2, Extended, CAN2_PD42S1_Rx_Callback)   （robot.cpp:85）
  │    此时 CAN2 已启动，回调已绑定，但没有任何对象持有句柄
  ▼
osKernelStart() → StartARMTASK 开始运行
  ▼
arm.Init()                            （robot.cpp:120）
  │    ① 三次 Init_Absolute_Position_Mode（只写成员，不发报文）
  │    ② Motor_Gripper.Init(...)（标定 135° → 写 CCR + 启动 PWM）
  │    ③ Set_Pose(Arm_Init_Pose)（发 3 条位置命令 + 写 1 次 CCR）
  ▼
while(1) { Set_Pose(...); Process_Position_Query(); osDelay(2); }   （持续到掉电）
```

关键点：**`Init()` 是"配置 + 立即运动"的混合体**。它结束时就已把"三个关节去编码器 0、夹爪张开"两条指令发到了总线上，调用方无法选择"只初始化不动作"。

### 2.3 运行上下文与时基

| 上下文 | 触发源 | 优先级 | 本模块在其中做什么 |
| --- | --- | --- | --- |
| `ArmTask` 任务 | `osThreadNew(StartARMTASK, ...)` | `osPriorityAboveNormal` | `Init`、`Set_Pose`、`Process_Position_Query` 全部在这里 |
| CAN2 RX0 中断 | `CAN2_RX0_IRQHandler` → `HAL_CAN_IRQHandler(&hcan2)` | 抢占优先级 5 | `CAN_RxCpltCallback` 分发 + 三个驱动各自过滤 |
| HAL 时基 | TIM6 更新中断 → `HAL_IncTick()` | 由 HAL 配置 | 本模块与 PD42S1 驱动均不调用 `HAL_GetTick()`；仅 HAL CAN 等底层库内部可能用它做超时 |
| RTOS 时基 | SysTick → FreeRTOS tick | 最低 | `osDelay(3)` / `osDelay(2)` 的计时依据，1 tick = 1 ms |
| TIM1 PWM | 纯硬件，无中断 | — | 只需写 CCR，波形由硬件持续输出 |

时基事实（均已核对配置）：

- `FreeRTOSConfig.h:68` → `configTICK_RATE_HZ = 1000`，即 **1 tick = 1 ms**；
- `stm32f4xx_hal_timebase_tim.c` → TIM6 分频到 1 MHz、周期 999 → `HAL_GetTick()` 步进 1 ms；
- `tim.c:48` → TIM1 `PSC = 167`，168 MHz / 168 = **1 MHz 计数时钟**；`Period = 19999` → 周期 20 ms → **50 Hz**；
- `can.c:74-78` → CAN2 `Prescaler = 2`、`BS1 = 16`、`BS2 = 4`，42 MHz / 2 / (1+16+4) = **1 Mbit/s**。

### 2.4 指令通路：一次 `Set_Pose` 到底发生了什么

以 `Set_Pose(12800, 0, -6400, Open)` 为例（三个参数依次是关节 1/2/3 的编码器目标，最后是夹爪状态），完整的调用链与时间线：

```text
t=0.0ms  Set_Pose(12800, 0, -6400, Open)
           Set_Joint_Positions(12800, 0, -6400)
             Set_Joint_Position(0, 12800)
               Motor_Joint[0].Set_Target_Position(12800)      ← 原样转发，无换算
                 → 组 13 字节命令  C5 05 F2 00 19 01 2C 00 00 32 00 <sum> 5C
                 → CAN_Transmit_Data(hcan2, 0x1001, buf, 8)   第 1 帧
                 → CAN_Transmit_Data(hcan2, 0x1001, buf+8, 5) 第 2 帧
               osDelay(3)                     ← 阻塞，实际 2~3 ms
t≈2.5ms    Set_Joint_Position(1, 0)           → 编码器 0，同样 2 帧 + osDelay(3)
t≈5.0ms    Set_Joint_Position(2, -6400)       → 编码器 -6400，同样 2 帧 + osDelay(3)
t≈7.5ms    Set_Gripper_State(Open)
             Gripper_Angle_Of(Open) = 135.0f  ← 唯一的"状态→角度"标定
             Motor_Gripper.Set_Target_Angle(135.0f)
               pulse = 500 + 2000×135/180 = 2000 µs
               CCR = 2000×1e6/1e6 = 2000
               __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 2000)  ← 不阻塞
返回
```

如果改用结构体接口，调用写成 `Set_Pose({{12800, 0, -6400}, Open})` 或先构造 `Struct_Arm_Pose`，内部会委托给同一个四参数版本，时序完全一致。

两个必须注意的细节：

1. **每个关节命令是两条 CAN 帧**（前 8 字节 + 后 5 字节），两条帧使用**同一个扩展 ID 0x1001**，靠载荷里的从机地址区分设备。因此两条帧必须在时间上连续，中间不能插入别的电机的帧——这正是"应用层串行调度 + 3 ms 间隔"存在的根本原因。
2. **夹爪指令不阻塞**。舵机只写一次 CCR，波形由 TIM1 硬件持续输出；而关节命令之间必须等，二者不对称。

### 2.5 反馈通路：从帧到"被丢弃"

```text
PD42S1 回复（扩展帧，DLC=7，ID 0x1001）
   │
   ▼  CAN2 RX0 中断
HAL_CAN_RxFifo0MsgPendingCallback(&hcan2)        drv_can.cpp
   │  ① IDE/RTR 过滤（只收扩展数据帧）
   │  ② 打时间戳 SYS_Timestamp.Get_Current_Timestamp()
   │  ③ 回调非空则调用
   ▼
CAN2_PD42S1_Rx_Callback(Header, Buffer)          robot.cpp:20
   ▼
Class_Arm_Decare::CAN_RxCpltCallback()           crt_decare.cpp:101
   │  对 Motor_Joint[0]、[1]、[2] 依次调用（广播）
   ▼
Class_Motor_PD42S1::CAN_RxCpltCallback()         dvc_motor_pd42s1.cpp:175
   │  ① 帧头/从机地址/命令码/状态/帧尾/校验和 全部比对
   │  ② 命中：Position_Reached = (rx_data[4] == 0x01)
   ▼
volatile bool Position_Reached                     ← 到此为止，全工程无人读取
```

**结论**：反馈链路在驱动层是完整的（有格式校验、有校验和、有 `volatile` 语义），但应用层从未调用 `Get_Position_Reached()`，也没把结果用于判断、超时或重发。因此"三关节机械臂"当前的运行性质是**开环指令 + 定点轮询**，`Position_Reached` 属于预留能力。

### 2.6 一个循环的节拍预算

`StartARMTASK` 的循环体是 `Set_Pose` → `Process_Position_Query` → `osDelay(2)`。按 1 ms tick 推导（`osDelay(n)` 的实际阻塞时间落在 `(n-1, n]` ms 区间内）：

```text
循环开始
  ├─ Set_Joint_Position(0): 组帧+入邮箱 ≈ 数 µs，然后 osDelay(3) → 2~3 ms
  ├─ Set_Joint_Position(1): 同上                             → 2~3 ms
  ├─ Set_Joint_Position(2): 同上                             → 2~3 ms
  ├─ Set_Gripper_State:  一次 CCR 写                         → <1 µs
  ├─ Process_Position_Query: 无条件发一帧 5 B 查询           → <10 µs
  └─ osDelay(2)                                              → 1~2 ms
循环结束
```

| 项 | 最小 | 最大 | 备注 |
| --- | --- | --- | --- |
| 三次关节延时 | 6 ms | 9 ms | 每次 `osDelay(3)` ∈ (2, 3] ms |
| 循环尾部延时 | 1 ms | 2 ms | `osDelay(2)` ∈ (1, 2] ms |
| 计算与发送 | ≈0.05 ms | ≈0.1 ms | 组帧 + `HAL_CAN_AddTxMessage` |
| **合计** | **≈7 ms** | **≈11 ms** | 均值 ≈9 ms → **≈111 Hz** |

CAN 上的指令刷新率约 111 Hz。`Process_Position_Query` 每次循环都发一帧查询并推进一个电机的游标，所以**每个关节的位置查询周期 ≈ 3 × (7~11) ms = 21~33 ms（典型 ≈30 ms，≈33 Hz）**。

### 2.7 资源所有权与串行化

| 资源 | 拥有者 | 访问者 | 保护机制 |
| --- | --- | --- | --- |
| `hcan2` 发送邮箱（3 个） | `drv_can` 无显式所有权 | 仅 `ArmTask`（经驱动） | 隐式：单任务串行 + 3 ms 间隔 |
| `hcan2` 接收 FIFO0 | `drv_can` 的 `CAN2_Manage_Object` | CAN2 RX0 中断 | 单生产者（中断）/单消费者（回调） |
| TIM1 CH1 + PE9 | `Class_Motor_Servo` 实例 | 仅 `ArmTask` | 无并发（同任务内顺序调用） |
| `Query_Motor_Index` | `Class_Arm_Decare` | 仅 `ArmTask` | `protected`，单任务访问 |
| `Position_Reached` | 各 `Class_Motor_PD42S1` | 中断写 / 任务读 | `volatile`（单字节标志） |
| `Arm_Init_Pose` | 无（编译期常量） | 所有包含者 | `inline constexpr`，只读 |

注意 `Motor_Joint` 与 `Motor_Gripper` 是 `public` 成员：外部可以绕过门面直接调用 `arm.Motor_Joint[0].Set_Target_Position(999999)`。当前仓库没有这样的调用点，但这是封装上的一处"开口"。

### 2.8 内存布局（Clang 记录布局导出，`-mcpu=cortex-m4` 实测）

| 类型 | 大小 | 字段偏移 |
| --- | --- | --- |
| `Struct_Arm_Pose` | 16 B | `Joint_Encoder` 0（12 B），`Gripper_State` 12（1 B，`enum : uint8_t`），填充 13~15 |
| `Class_Motor_PD42S1` | 32 B（9 个字段） | 句柄 0，从机地址 4，ID 8，齿轮比 12，加速度 16，速度 18，上限 20，下限 24，到位标志 28 |
| `Class_Motor_Servo` | 36 B | 句柄 0，通道 4，计数频率 8，ARR 12，脉宽 16/20，最大角 24，目标角 28，占空比 32 |
| `Class_Arm_Decare` | 136 B | `Motor_Joint[3]` 0~95，`Motor_Gripper` 96~131，`Query_Motor_Index` 132，填充 133~135 |

`Struct_Arm_Pose` 仍是 16 B：`enum` 的底层类型改成 `uint8_t` 后只占 1 字节，但结构体对齐要求 4 字节，12 + 1 向上补齐到 16。也就是说这次改枚举**没有省内存**，收益是语义清晰与类型约束。

整个机械臂对象占 **136 B 的 `.data`**（全局唯一实例；因类内默认值非零，链接器将其放在 `.data` 而非 `.bss`），再加上驱动内部没有动态分配，这一层的内存开销可以忽略。

---

## 3 硬件与配置契约

本章列出模块**默认成立、但代码本身不检查**的外部前提。

### 3.1 CAN2 位时序（1 Mbit/s）

`can.c:73-84`：

| 参数 | 值 | 换算 |
| --- | --- | --- |
| 内核时钟 | APB1 = 42 MHz | SYSCLK 168 MHz / 4 |
| `Prescaler` | 2 | tq = 2/42 MHz ≈ 47.6 ns |
| `BS1` | 16 tq | 传播段 + 相位段 1 |
| `BS2` | 4 tq | 相位段 2 |
| `SJW` | 1 tq | 重同步跳宽 |
| 每 bit | 1 + 16 + 4 = 21 tq | 21 × 47.6 ns = 1 µs |
| **波特率** | **1 Mbit/s** | 42 MHz / 2 / 21 |
| `AutoBusOff` | ENABLE | 总线关闭自动恢复 |
| `AutoRetransmission` | ENABLE | 失败自动重发（影响见 9.1 的 R5） |
| `TransmitFifoPriority` | DISABLE | 按邮箱号优先级发送（0 最高），同一次调用的两帧必然按 0→1 顺序发出 |

一条扩展帧的名义位时间（N 个数据字节）为 `67 + 8N` bit（含 3 bit 帧间隔，不含填充位），在 1 Mbit/s 下：

| 帧 | 字节数 | 名义时间 | 对应调用 |
| --- | --- | --- | --- |
| 扩展帧 8 B | 8 | 131 bit ≈ 131 µs | 位置命令第 1 段 |
| 扩展帧 7 B | 7 | 123 bit ≈ 123 µs | 查询回复 |
| 扩展帧 5 B | 5 | 107 bit ≈ 107 µs | 位置命令第 2 段、查询命令 |
| 扩展帧 3 B | 3 | 91 bit ≈ 91 µs | 驱动中若干短命令 |

### 3.2 TIM1 CH1（50 Hz PWM，1 MHz 计数）

`tim.c:47-100`：

| 参数 | 值 | 说明 |
| --- | --- | --- |
| 定时器 | TIM1（高级定时器） | 需要 MOE，`HAL_TIM_PWM_Start` 内部已使能 |
| `PSC` | 167 | 168 MHz / 168 = 1 MHz，1 count = 1 µs |
| `Period` | 19999 | 20 ms → 50 Hz |
| 通道 | CH1，PWM1 模式，高电平有效 | `OCPolarity = HIGH`，`OCFastMode = DISABLE` |
| 引脚 | PE9（AF1） | `tim.c:259-268` |
| CCR 预装载 | **已使能** | `HAL_TIM_PWM_ConfigChannel` 内部置 `CCMR1.OC1PE`，新 CCR 在**下一个更新事件**生效 |
| 启动 | 只在 `Class_Motor_Servo::Init` 中调用 | 上电后到 `arm.Init()` 之间 PE9 无波形 |

### 3.3 从机地址与物理通道

| 关节 | 设备 | 地址/通道 | 所属总线 | 位置反馈 |
| --- | --- | --- | --- | --- |
| 关节 1 | PD42S1 | 从机 0x05 | CAN2，Tx ID 0x1001 扩展帧 | 0x30 查询命令 DLC=5，回复 DLC=7 |
| 关节 2 | PD42S1 | 从机 0x06 | 同上 | 同上 |
| 关节 3 | PD42S1 | 从机 0x07 | 同上 | 同上 |
| 夹爪 | 位置型舵机 | TIM1_CH1 / PE9 | — | 无（纯输出） |

地址 0x05~0x07 与底盘四个轮的 0x01~0x04（`crt_mw.cpp:33-36`，CAN1）不冲突，即使将来合并到同一条总线也不会撞地址。

### 3.4 过滤器与中断

- `CAN_Init(&hcan2, Extended, CAN2_PD42S1_Rx_Callback)` 使用默认参数 `FilterID1 = 0, FilterID2 = 0`，即**掩码为 0 的 32 位掩码过滤器**：所有扩展数据帧都进 FIFO0，只用 IDE/RTR 两位拒绝标准帧与遥控帧（`drv_can.cpp:130-145`）。
- 因此从机地址过滤完全由驱动软件完成（三个驱动各比一次 `rx_data[1]`）。
- CAN2 过滤器组起始编号 14（`drv_can.cpp:102-110`），这是 F4 双 CAN 的硬件约束。
- `CAN2_RX0_IRQn` 抢占优先级 5（`can.c:158`）：数值上等于 `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY = 5`（`FreeRTOSConfig.h:142`），即处在"允许调用 FreeRTOS API"的边界上；又小于 SysTick 的 15，因此比 RTOS 时基中断更优先。当前回调里没有调用任何 FreeRTOS API。

### 3.5 违反契约的后果

| 契约 | 违反后的现象 | 代码是否检查 |
| --- | --- | --- |
| `CAN_Init` 已调用且回调已绑定 | 发得出去、收不回来（`Position_Reached` 永远为 false） | 否 |
| TIM1 计数频率 1 MHz、ARR 19999 | 舵机角度与实际脉宽成比例偏移（例如配成 2 MHz，所有脉宽翻倍，可能超出舵机行程） | 否（`Init` 传入 1000000，但 `Auto_Reload` 从硬件读取，二者不校验一致性） |
| 舵机最大转角与实际规格一致 | 超过 `Max_Angle` 的指令会被静默限幅（舵机停在一端）；或脉宽超规格导致堵转 | 否（默认 180°） |
| 同一 CAN2 只有本模块在发 | 其他模块的帧可能插进两段式命令之间，导致驱动器拼帧失败 | 否 |
| 关节索引 0~2 | 越界写，破坏相邻内存（UB） | 否 |
| 单任务串行调用 | 并发调用时两段式命令互相插入 | 否 |
| 上位机下发的是编码器计数而非角度 | 按角度输入会被当成计数，实际行程缩小约 142 倍（90° 只走 0.63°），容易误判为电机没响应 | 否（`robot.cpp` 直接把 `INT32` 输入当计数） |

---

## 4 `crt_decare.h` 逐行讲解

### 4.1 文件头、包含守卫与依赖（第 1~10 行）

| 行 | 代码 | 讲解 |
| --- | --- | --- |
| 1~4 | `/** @file crt_decare.h ... */` | 文件级 Doxygen 注释，只写了文件名与一句话摘要，是仓库里最简的一档。 |
| 5 | 空行 | — |
| 6 | `#ifndef CRT_DECARE_H` | 包含守卫，宏名与文件名一致。 |
| 7 | `#define CRT_DECARE_H` | — |
| 8 | 空行 | — |
| 9 | `#include "dvc_motor_pd42s1.h"` | 关节驱动。这条包含同时带进 `drv_can.h` → `sys_timestamp.h` / `can.h`，因此本头文件**间接**依赖了 BSP 与 HAL 的相当一部分。 |
| 10 | `#include "dvc_motor_servo.h"` | 夹爪驱动。它带进 `stm32f4xx_hal.h`，所以本头文件能用 `uint8_t` 却不显式包含 `<cstdint>`——这是依赖传递包含，属于脆弱写法。 |

### 4.2 夹爪状态枚举（第 12~20 行）

```cpp
12: /**
13:  * @brief 夹爪开合状态
14:  * @note 枚举只表示逻辑状态，对应的舵机目标角度在 crt_decare.cpp 内标定。
15:  */
16: enum Enum_Gripper_State : uint8_t
17: {
18:   Open = 0, // 张开
19:   Closed,   // 闭合
20: };
```

| 行 | 讲解 |
| --- | --- |
| 12~15 | 注释明确：**枚举只表示逻辑状态**，角度是 `.cpp` 的标定细节。类型名里不再暗示任何物理量。 |
| 16 | 非限定作用域枚举（`enum`，不是 `enum class`），固定底层类型为 `uint8_t`。选择非限定枚举是为了与仓库其他 `Enum_*` 风格一致，代价是 `Open`/`Closed` 进入外层作用域，并且可以隐式转成整数。 |
| 17 | `{` |
| 18 | `Open = 0`：张开。显式写 0，使"零初始化的 `Struct_Arm_Pose`"落在张开状态，而不是一个未定义的枚举值。 |
| 19 | `Closed`：闭合，自动等于 1。两个值连续，便于将来做 `switch` 或小表映射。 |
| 20 | `};` |

三个值得说明的推论：

1. **枚举值不再等于角度**。135°/110° 只出现在 `crt_decare.cpp` 的 `Gripper_Angle_Of` 中。换舵机、改机械结构时只改那个函数，枚举类型和调用点不变。
2. **默认零值是安全的**。旧版枚举是 135/110，零初始化得到 0°，不在枚举定义里，会落到舵机最小脉宽；新版零值就是 `Open`，行为明确。当然，`static_cast<Enum_Gripper_State>(42)` 仍可产生非法值，那是调用方违约。
3. **`sizeof(Enum_Gripper_State) == 1`**。但放进 `Struct_Arm_Pose` 后不改变结构体大小（见 2.8），所以这不是省内存，而是表达"取值只有两个、范围很小"。

### 4.3 位姿结构体（第 22~32 行）

```cpp
22: /**
23:  * @brief 机械臂预设位姿
24:  * @note 关节目标位置为 PD42S1 编码器计数，每转 51200 计数，
25:  *       以各驱动器的当前零点为参考；夹爪为逻辑开关状态。
26:  *       数组下标 0、1、2 依次对应从机 0x05、0x06、0x07。
27:  */
28: struct Struct_Arm_Pose
29: {
30:   int Joint_Encoder[3];
31:   Enum_Gripper_State Gripper_State;
32: };
```

| 行 | 讲解 |
| --- | --- |
| 22~27 | 注释定义了**单位与下标映射**：关节是编码器计数（每圈 51200），夹爪是逻辑状态。下标 `[0]↔0x05`、`[1]↔0x06`、`[2]↔0x07` 由 `Init` 的调用顺序和 `Set_Joint_Positions` 的传参顺序共同保证，**没有运行时校验**。 |
| 24 | "以各驱动器的当前零点为参考"——明确这是**绝对位置**，不是相对增量。驱动器零点由 PD42S1 自身保持，本工程不做零点标定。 |
| 28 | `struct` 而非 `class`：纯数据聚合，无成员函数、无私有成员。 |
| 30 | `int Joint_Encoder[3]`：三个关节目标，单位编码器计数。类型与 `Class_Motor_PD42S1::Set_Target_Position(int)` 完全一致，门面不需要任何转换。用 C 数组而非 `std::array`，符合仓库整体风格。 |
| 31 | `Gripper_State`：逻辑枚举，不含角度。 |
| 32 | `};` |

结构体实测 16 B：`Joint_Encoder` 占 0~11，`Gripper_State` 占第 12 字节，13~15 是填充。它是**按值传递的语义**（`Set_Pose` 收 `const&`，调用点通常构造临时对象）。

命名上，`Struct_Arm_Pose` 现在装的是"执行器目标"而非几何位姿：关节是 counts、夹爪是状态，两者单位不同。这个名字是历史沿用；若以后重构，`Struct_Arm_Target` 会更准确，但改名会波及所有调用点，本次未做。

### 4.4 初始化位姿常量（第 34~36 行）

```cpp
34: // 初始化位姿：三个关节暂定编码器 0，夹爪张开。
35: inline constexpr Struct_Arm_Pose Arm_Init_Pose = {
36:     {0, 0, 0}, Open};
```

| 行 | 讲解 |
| --- | --- |
| 34 | 注释里的"**暂定**"是重要信号：作者知道编码器 0 不是经过验证的安全位。 |
| 35 | `inline constexpr`：C++17 的内联变量，保证所有翻译单元共享同一个实体、不违反 ODR，且可作为编译期常量。 |
| 36 | 聚合初始化：`{ {0,0,0}, Open }`，外层对应结构体，内层对应数组。 |

实现细节：常量 16 B，本次编译产物中**没有生成独立的 `.rodata` 段**，说明三个 0 与枚举 `Open` 都被编译器直接内联成立即数，不占额外 RAM 或 Flash 段。

### 4.5 类注释：六条调用约定（第 38~49 行）

```cpp
38: /**
39:  * @brief CAN2 三关节机械臂，TIM1 CH1 PWM 舵机夹爪
40:  * @note 调用约定：
41:  *       1. Init 前完成 CAN2、TIM1 和 GPIO 初始化，并调用
42:  *          CAN_Init(&hcan2, CAN_Frame_Type::Extended, 回调)。
43:  *       2. TIM1 计数频率为 1 MHz，ARR = 19999，CH1 尚未启动。
44:  *       3. Init 在 RTOS 任务中调用一次，随后才能调用控制接口。
45:  *       4. Init 和关节控制接口包含任务延时，不在中断或关中断时调用。
46:  *       5. 同一 CAN2 的命令发送、查询及本类接口由调用方串行调度，
47:  *          每条电机命令提交前保证至少有两个空闲发送邮箱。
48:  *       6. 调用方保证关节索引、枚举及编码器计数合法，不做运行时参数校验。
49:  */
```

| 条 | 内容 | 评价 |
| --- | --- | --- |
| 1 | 前置初始化 + 回调注册 | 准确，且点明 `CAN_Frame_Type::Extended` 是 PD42S1 的协议要求。 |
| 2 | TIM1 时基与外设状态 | 与 `tim.c` 一致；"CH1 尚未启动"解释了为什么 `Servo.Init` 里要自己 `HAL_TIM_PWM_Start`。 |
| 3 | 一次性初始化 | 准确，但没有说明**重复调用会怎样**（会重复下发 0 计数，且把 `Query_Motor_Index` 复位）。 |
| 4 | 含延时、禁止在中断/临界区调用 | 准确且重要。`osDelay` 依赖调度器，不能在 `osKernelStart()` 之前调用。 |
| 5 | 串行调度 + "保证两个空闲邮箱" | 前半句成立，查询调度已完全上移到应用层；后半句在本类内没有实现——`Set_Target_Position` 不检查邮箱，只有 `Set_Target_Omega` 检查 `< 2`，实际保证来自 3 ms 间隔（见 9.1 的 R5）。 |
| 6 | 不做参数校验 | 准确，是有意的实时路径取舍。但"编码器计数合法"没有定义范围，见 9.1 的 R2。 |

### 4.6 类声明与公有数据成员（第 50~54 行）

```cpp
50: class Class_Arm_Decare
51: {
52: public:
53:   Class_Motor_PD42S1 Motor_Joint[3];
54:   Class_Motor_Servo Motor_Gripper;
```

| 行 | 讲解 |
| --- | --- |
| 50 | 类名 `Class_Arm_Decare`，遵循仓库 `Class_<模块>_<对象>` 命名法。`Decare` 在代码与注释中均无定义，推断为机械臂型号/项目代号。 |
| 51 | `{` |
| 52 | `public:` —— 设备对象放在**公有区**，上层可以取用任意单个电机的接口（单独使能、查询、调速度模式）。 |
| 53 | `Motor_Joint[3]`：C 数组组合，下标即关节号。数组让"遍历三个关节"成为可能（`CAN_RxCpltCallback` 的 range-for、`Process_Position_Query` 的模 3 游标都依赖它）。 |
| 54 | `Motor_Gripper`：单个舵机对象，与关节数组并列。它不同构（不是 PD42S1），所以不能塞进同一个数组。 |

**封装程度评价**：这是"组合式封装"而非"信息隐藏式封装"。设备对象公有，说明作者把类定位为**装配体**而不是**不透明门面**；真正的私有状态只有轮询游标 `Query_Motor_Index`。这种风格在本仓库是主流（`Class_Chassis_MW` 的 `Motor_Wheel[4]` 也是 public）。

### 4.7 公有接口（第 56~78 行）

```cpp
56:   // 舵机物理最大转角默认 180 度，应按实际舵机规格传入。
57:   // 初始化设备后，内部发送一次 Arm_Init_Pose，不执行零点标定。
58:   void Init(float Gripper_Max_Angle = 180.0f);
59:
60:   void Set_Gripper_State(Enum_Gripper_State State);
61:
62:   // Joint_Index 为 0~2；Target_Encoder 为输出轴绝对目标位置，单位编码器计数。
63:   void Set_Joint_Position(uint8_t Joint_Index, int Target_Encoder);
64:
65:   // 一次传入三个关节的绝对目标编码器位置，依次发送，不等待机械运动完成。
66:   void Set_Joint_Positions(int Joint1, int Joint2, int Joint3);
67:
68:   // 一次设置三个关节的绝对目标编码器位置和夹爪状态。
69:   void Set_Pose(const Struct_Arm_Pose &Pose);
70:
71:   // 直接传参版本，避免在调用点构造聚合体。
72:   void Set_Pose(int Joint1, int Joint2, int Joint3,
73:                 Enum_Gripper_State Gripper_State);
74:
75:   void Process_Position_Query();
76:
77:   void CAN_RxCpltCallback(const CAN_RxHeaderTypeDef &Rx_Header,
78:                           const uint8_t *Rx_Buffer);
```

| 行 | 讲解 |
| --- | --- |
| 56 | `Gripper_Max_Angle` 是**舵机规格参数**：它决定 135° 对应多少 µs。 |
| 57 | "不执行零点标定"是准确的：`Init_Absolute_Position_Mode` 只写成员，不发送 `Clear_State()`（0xFB）或任何零点命令。随后发的 0 计数是相对**驱动器已有零点**的绝对位置。 |
| 58 | `Init` 带默认参数 180°：调用点写 `arm.Init()` 即可。默认参数只能写在头文件。 |
| 60 | `Set_Gripper_State`：参数是逻辑枚举而非 `float`，编译器挡住"随手传 135"；要传任意角度必须显式 `static_cast<Enum_Gripper_State>`，契约上不允许。 |
| 62~63 | 单关节接口：索引 0~2，目标直接是编码器计数。注释里的"输出轴绝对目标位置"与驱动 `Set_Target_Position` 的语义完全对齐。 |
| 65~66 | 一次传三个编码器目标。三个 `int` 形参而非数组引用：调用点写起来自然；代价是无法直接传数组。 |
| 68~69 | 结构体版 `Set_Pose`：预设位姿、常量、状态快照用它最自然；收 `const&`，避免复制 16 B。 |
| 71~73 | 四参数版 `Set_Pose`：运行期控制用它，调用点不用构造临时聚合体。两个重载同名不同参，C++ 按实参个数/类型决定，无运行期开销。 |
| 75 | `Process_Position_Query` 无参数：轮询对象由内部游标决定，让"均匀轮询"成为类的内聚职责。 |
| 77~78 | `CAN_RxCpltCallback` 形参与 `drv_can.h` 的 `CAN_Callback` typedef 相同，但加了 `const`。这是更好的签名（明确不改报文），代价是函数类型不同，不能在 `robot.cpp` 直接把成员函数地址交给 `CAN_Init`，需要一个去掉 const 的中转函数——这正是 `CAN2_PD42S1_Rx_Callback` 存在的原因。 |

**重载是否会有问题？** 不会。两个 `Set_Pose` 符号经过 name mangling 后包含参数类型，链接器不会冲突；调用点按参数个数即可唯一确定。需要注意的只有一种情况：取重载函数地址（`&Class_Arm_Decare::Set_Pose`）时必须先 `static_cast` 到确定的函数指针类型。当前工程没有这种用法。

**两个入口如何保持一致？** 结构体版在 `.cpp` 中直接调用四参数版，而不是各写一套。这样只有一份真正的实现，后续加关节或改发送顺序不会出现"一个入口改了、另一个忘了"的分叉。

### 4.8 保护成员与结尾（第 80~84 行）

```cpp
80: protected:
81:   uint8_t Query_Motor_Index = 0U;
82: };
83:
84: #endif // CRT_DECARE_H
```

| 行 | 讲解 |
| --- | --- |
| 80 | `protected:` 而非 `private:`：允许将来派生（例如"带力传感器的机械臂"）访问游标。 |
| 81 | `Query_Motor_Index` 是全类唯一的私有状态，用类内初始化 `= 0U` 保证默认初始化不依赖构造函数。 |
| 82 | `};` |
| 84 | `#endif` 带注释，便于长文件阅读。 |

### 4.9 头文件设计小结

| 维度 | 评价 |
| --- | --- |
| 自包含性 | 中。`uint8_t`、`TIM_HandleTypeDef`、`CAN_RxHeaderTypeDef` 都靠传递包含，没有自己包含 `<cstdint>`。 |
| 依赖最小化 | 中。头文件只用两个设备类型，却必须包含整条 `drv_can` 链；若改用前向声明 + 指针成员，可以把依赖推到 `.cpp`，但会失去对象直接组合的便利。 |
| 接口最小性 | 好。8 个公有接口覆盖"初始化 / 单关节 / 三关节 / 整机位姿（两种入口）/ 单夹爪 / 轮询 / 中断"，没有多余 setter/getter。 |
| 可测试性 | 差。设备对象是具体类型（非接口），无法在 PC 上用假对象替换；这是嵌入式仓库的普遍取舍。 |
| 可扩展性 | 好。加第四轴只需把 `[3]` 改成 `[4]` 并补一行 `Init` + 一处 `Set_Joint_Position`，range-for 与模 3 游标同步改即可。 |
| 文档质量 | 好。类注释把"外部必须做什么"写清楚了，是这一层最有价值的文档。 |

---

## 5 `crt_decare.cpp` 逐行讲解

### 5.1 文件头与包含（第 1~11 行）

| 行 | 代码 | 讲解 |
| --- | --- | --- |
| 1~4 | `/** @file crt_decare.cpp ... */` | 与头文件同款最简注释。 |
| 6 | `#include "crt_decare.h"` | 首先包含自身头文件，可及早发现头文件不自包含的问题。 |
| 8 | `#include "cmsis_os2.h"` | 只用 `osDelay`。放在 `.cpp`，避免把 FreeRTOS 语义暴露给所有包含者。 |
| 9 | `#include "tim.h"` | 为了 `htim1` 的 extern 声明。同样只在 `.cpp`。 |
| 11 | `#include <limits>` | `std::numeric_limits<int>::max()/lowest()`，用于"无限位"常量。 |

与旧版相比，`<cmath>` 已被删除：关节不再做角度换算，`std::lround` 与 `double` 中间量都不再需要。缺少的包含仍是 `<cstdint>`（`uint8_t` 靠传递包含），当前能编译，但属于隐形依赖。

### 5.2 夹爪标定函数（第 13~27 行）

```cpp
13: namespace
14: {
15: // 夹爪标定：逻辑状态对应的舵机目标角度，单位度。
16: constexpr float Gripper_Angle_Of(Enum_Gripper_State State)
17: {
18:   switch (State)
19:   {
20:     case Open:
21:       return 135.0f;
22:     case Closed:
23:       return 110.0f;
24:   }
25:   return 135.0f;
26: }
27: } // namespace
```

| 行 | 讲解 |
| --- | --- |
| 13~14 | 匿名命名空间：函数只在本翻译单元可见，不污染头文件、不产生外部链接符号。 |
| 15 | 注释明确这里是**唯一**的夹爪角度标定处。改舵机、改机械结构只改这里。 |
| 16 | `constexpr`：编译期可求值。本次目标文件中没有独立的 `Gripper_Angle_Of` 符号，说明它被内联进 `Init` / `Set_Gripper_State`，运行期没有函数调用开销。 |
| 18~24 | `switch` 覆盖两个枚举值。用 `switch` 而不是数组下标，好处是将来新增 `Half_Open` 时 `-Wswitch` 能提醒补映射；用数组则可能悄悄越界。 |
| 25 | 兜底返回 135°（张开）。按类契约调用方只传合法枚举，这一行是防御性代码，避免非法 `static_cast` 落到未定义行为。 |
| 27 | `}` |

这段代码是"逻辑状态"与"物理角度"之间**唯一的桥**。它把旧版写在枚举里的 135/110 搬到了实现层，使头文件、`robot.cpp` 和串口协议都不再依赖具体角度。

### 5.3 `Init`（第 29~56 行）

```cpp
29: void Class_Arm_Decare::Init(float Gripper_Max_Angle)
30: {
31:   constexpr uint8_t acceleration_rpm_per_second = 25U;
32:   constexpr uint16_t speed_rpm = 300U;
33:   // Keep the existing unrestricted joint encoder command range until joint limits are defined.
34:   const int max_encoder = std::numeric_limits<int>::max();
35:   const int min_encoder = std::numeric_limits<int>::lowest();
36:
37:   Motor_Joint[0].Init_Absolute_Position_Mode(
38:       &hcan2, 0x05U, acceleration_rpm_per_second, speed_rpm,
39:       max_encoder, min_encoder);
40:   Motor_Joint[1].Init_Absolute_Position_Mode(
41:       &hcan2, 0x06U, acceleration_rpm_per_second, speed_rpm,
42:       max_encoder, min_encoder);
43:   Motor_Joint[2].Init_Absolute_Position_Mode(
44:       &hcan2, 0x07U, acceleration_rpm_per_second, speed_rpm,
45:       max_encoder, min_encoder);
46:   Query_Motor_Index = 0U;
47:
48:   Motor_Gripper.Init(
49:       &htim1,
50:       TIM_CHANNEL_1,
51:       Gripper_Angle_Of(Arm_Init_Pose.Gripper_State),
52:       Gripper_Max_Angle,
53:       1000000U);
54:
55:   Set_Pose(Arm_Init_Pose);
56: }
```

| 行 | 讲解 |
| --- | --- |
| 29 | 定义签名与声明一致，默认参数只在头文件出现。 |
| 31 | `acceleration_rpm_per_second = 25`：位置模式加速度，单位 RPM/s，协议字段取值 0~200。25 是偏保守的值（见 8.4）。 |
| 32 | `speed_rpm = 300`：位置模式巡航速度上限，单位电机 RPM。 |
| 33 | 英文注释与文件其他中文注释风格不统一；含义是"在关节限位确定前，保持现有的不受限编码器命令范围"。这是 34~35 行的免责说明。 |
| 34 | `max_encoder = INT_MAX`（2147483647）：驱动的软件上限。 |
| 35 | `min_encoder = INT_MIN`（-2147483648）：下限同理。用 `lowest()` 而非 `min()` 是严谨写法。 |
| 37~39 | 关节 1：绑定 `&hcan2`、从机 `0x05`、加速度 25、速度 300、上下限无限。**只写成员，不发报文**。 |
| 40~42 | 关节 2：`0x06`，其余相同。 |
| 43~45 | 关节 3：`0x07`，其余相同。 |
| 46 | `Query_Motor_Index = 0U`：轮询游标复位。这也让 `Init` 不是幂等的——重复调用会把轮询起点拉回关节 1。 |
| 48~53 | 舵机初始化六参数：TIM1 句柄、CH1、默认角 `Gripper_Angle_Of(Open) = 135.0f`、物理最大角 `Gripper_Max_Angle`（默认 180）、计数频率 `1000000`（必须与 `tim.c` 的 PSC 一致）、脉宽范围默认 500~2500 µs。 |
| 51 | 不再有 `static_cast<float>(枚举)`：角度由标定函数给出，语义清楚。 |
| 53 | `1000000U` 是**硬编码的时基约定**，与 `tim.c:48` 的 `PSC = 167` 强耦合。改 TIM1 分频必须同步改这里，代码无法自动发现。 |
| 55 | `Set_Pose(Arm_Init_Pose)`：**初始化即运动**。走结构体版 → 四参数版，三个关节被命令到编码器 0，夹爪再次被命令到 135°（与 51 行重复设置一次，无害但冗余）。 |
| 56 | `}`。函数返回时已阻塞约 6~9 ms（三次 `osDelay(3)`）。 |

`Init` 的时序细节：

```text
进入 Init
 ├─ 三次 Init_Absolute_Position_Mode：纯内存写，可忽略
 ├─ Servo.Init：
 │    ├─ 记录句柄/通道/频率/ARR
 │    ├─ Gripper_Angle_Of(Open) → 135.0f → CCR = 2000（写入预装载寄存器）
 │    └─ HAL_TIM_PWM_Start → 使能 CC1E、MOE、启动计数器
 │         注意：OC1PE 已使能，CCR 的有效值要等第一个更新事件才更新，
 │         所以启动到首次溢出之间（≤20 ms）输出为 0% 占空比
 └─ Set_Pose(Arm_Init_Pose)：
      ├─ 关节 0/1/2 各发 2 帧位置命令，帧间 osDelay(3)
      └─ Set_Gripper_State(Open) 再写一次 CCR（值相同）
返回
```

### 5.4 `Set_Gripper_State`（第 58~61 行）

```cpp
58: void Class_Arm_Decare::Set_Gripper_State(Enum_Gripper_State State)
59: {
60:   Motor_Gripper.Set_Target_Angle(Gripper_Angle_Of(State));
61: }
```

| 行 | 讲解 |
| --- | --- |
| 58 | 参数按值传枚举（1 B），无性能问题。 |
| 60 | 一行完成：逻辑状态 → 标定角度 → 驱动内部限幅 → 计算脉宽/CCR → 写寄存器。**不阻塞**，因为舵机是纯输出设备。 |
| 61 | `}`。栈用量为 0（`.su` 显示 `0 static`），说明标定与调用被完全内联/尾调用优化。 |

这一层现在是"类型安全 + 标定集中"：调用方写 `Set_Gripper_State(Open)`，既不会误传 135，也不会把角度单位泄漏到应用层。

### 5.5 `Set_Joint_Position`（第 63~71 行）

```cpp
63: void Class_Arm_Decare::Set_Joint_Position(
64:     uint8_t Joint_Index, int Target_Encoder)
65: {
66:   Motor_Joint[Joint_Index].Set_Target_Position(Target_Encoder);
67:
68:   // 本工程 RTOS 节拍为 1 ms。延时 3 tick，扣除当前 tick 的相位差，
69:   // 仍保证与下一条电机命令间隔至少 2 ms。
70:   osDelay(3U);
71: }
```

| 行 | 讲解 |
| --- | --- |
| 63~64 | `Joint_Index` 无校验直接用于下标（符合类注释第 6 条）；`Target_Encoder` 是有符号 `int`，与驱动接口一致。 |
| 66 | **原样转发**。旧版这里有一行 `std::lround(Angle * 51200 / 360)`，现在没有了。门面不改变数值、不改变单位、不引入浮点。 |
| 68~69 | 注释解释了 `osDelay(3)` 而不是 `osDelay(2)` 的原因（详见 6.2）。 |
| 70 | `osDelay(3U)`：阻塞当前任务 3 个 tick，**不可在中断里调用**。 |
| 71 | `}` |

这次改动让本函数从 96 B 降到 28 B、栈峰值从 24 B 降到 16 B；`Set_Joint_Positions` 从 208 B 降到 60 B。省下来的主要是 `double` 乘法/除法、`lround` 调用和参数转换。

### 5.6 `Set_Joint_Positions`（第 73~79 行）

```cpp
73: void Class_Arm_Decare::Set_Joint_Positions(
74:     int Joint1, int Joint2, int Joint3)
75: {
76:   Set_Joint_Position(0U, Joint1);
77:   Set_Joint_Position(1U, Joint2);
78:   Set_Joint_Position(2U, Joint3);
79: }
```

| 行 | 讲解 |
| --- | --- |
| 73~74 | 换行只是为了不超过行宽限制。 |
| 76 | 关节 1 → 从机 0x05。 |
| 77 | 关节 2 → 0x06。 |
| 78 | 关节 3 → 0x07。 |
| 79 | `}` |

**顺序是本函数的全部内容**。三行调用串行执行，每行内部含 `osDelay(3)`，所以整体阻塞 6~9 ms。如果将来要做"三关节尽量同步"，需要改成"三帧连发 + 一次延时"，但那会突破"每条命令至少隔 2 ms"的约定。

### 5.7 `Set_Pose` 的两个重载（第 81~93 行）

```cpp
81: void Class_Arm_Decare::Set_Pose(
82:     int Joint1, int Joint2, int Joint3, Enum_Gripper_State Gripper_State)
83: {
84:   Set_Joint_Positions(Joint1, Joint2, Joint3);
85:   Set_Gripper_State(Gripper_State);
86: }
87:
88: void Class_Arm_Decare::Set_Pose(const Struct_Arm_Pose &Pose)
89: {
90:   Set_Pose(
91:       Pose.Joint_Encoder[0], Pose.Joint_Encoder[1], Pose.Joint_Encoder[2],
92:       Pose.Gripper_State);
93: }
```

| 行 | 讲解 |
| --- | --- |
| 81~86 | 四参数版本是**唯一实际实现**：先下发三个关节，再设夹爪。 |
| 88~93 | 结构体版本只做字段拆包，然后调用四参数版本。单一实现路径保证两个入口行为不可能分叉。 |
| 90~92 | 拆成三个 `int` 传给下层，保持"下层只认识编码器计数"的边界。 |

两个重载的调用示例：

```cpp
// 结构体入口：预设位姿、状态快照
arm.Set_Pose(Arm_Init_Pose);
arm.Set_Pose({{12800, 0, -6400}, Open});

// 四参数入口：运行期直接控制
arm.Set_Pose(jiont1, jiont2, jiont3, gripper_state);
```

重载在编译期解析，链接期符号包含参数类型，不会冲突；唯一要注意的是取函数地址时要写 `static_cast<void (Class_Arm_Decare::*)(int, int, int, Enum_Gripper_State)>(&Class_Arm_Decare::Set_Pose)`，当前工程没有这种用法。

**顺序语义**：关节先动、夹爪后设。三条位置命令的发送时间差 2~3 ms，相对机械运动时间可忽略，实际运动近似同时开始。重复下发同一目标的影响见 9.1 的 R6。

### 5.8 `Process_Position_Query`（第 95~99 行）

```cpp
95: void Class_Arm_Decare::Process_Position_Query()
96: {
97:   Motor_Joint[Query_Motor_Index].Process_Position_Query();
98:   Query_Motor_Index = static_cast<uint8_t>((Query_Motor_Index + 1U) % 3U);
99: }
```

| 行 | 讲解 |
| --- | --- |
| 95 | 无参接口。 |
| 97 | 只对**当前游标**指向的关节调用驱动的查询函数。驱动侧无状态：每次调用直接发一帧 5 字节查询（`C5 addr 30 SUM 5C`，DLC=5）。 |
| 98 | 轮询推进：`(i+1) % 3`，取模保证 0→1→2→0。`static_cast<uint8_t>` 是显式窄化。 |
| 99 | `}` |

驱动侧实现（`dvc_motor_pd42s1.cpp:162-173`）只有组帧与一次 `CAN_Transmit_Data(..., 5U)`；**何时查、查哪个关节完全由应用层游标决定**。三个关键推论：

1. **一个循环只查一个关节，每次调用都发帧**。每个关节的查询周期 ≈ 3 × 循环周期 ≈ **21~33 ms（典型 ≈30 ms、≈33 Hz）**。
2. **查询与指令共用同一游标语义**：`Query_Motor_Index` 是"下一个要查的关节"，不是"当前关节"。
3. **查询结果无人使用**（见 2.5）。本函数当前的实际作用是"每轮往总线上发一条查询帧，三轮覆盖三个关节，让 `Position_Reached` 有机会更新"。

### 5.9 `CAN_RxCpltCallback`（第 101~108 行）

```cpp
101: void Class_Arm_Decare::CAN_RxCpltCallback(
102:     const CAN_RxHeaderTypeDef &Rx_Header, const uint8_t *Rx_Buffer)
103: {
104:   for (auto &motor : Motor_Joint)
105:   {
106:     motor.CAN_RxCpltCallback(Rx_Header, Rx_Buffer);
107:   }
108: }
```

| 行 | 讲解 |
| --- | --- |
| 101~102 | 签名用 `const`，与 `CAN_Callback` typedef（非 const）不同，因此需要 `robot.cpp:20-24` 的桥接函数。 |
| 104 | range-for 遍历三个关节（`auto &` 解出 `Class_Motor_PD42S1&`）。 |
| 106 | 广播：每个驱动各自判断"这是不是发给我的帧"。判据在 `dvc_motor_pd42s1.cpp:175-198`：扩展帧、数据帧、DLC=7、帧头 0xC5、地址、命令 0x30、状态 0x01、帧尾 0x5C、校验和。 |
| 108 | `}` |

**执行成本**（中断上下文，优先级 5）：三条分支 × 约 10 次比较 ≈ 几十个周期，加上函数调用开销，可忽略。真正的代价是**每条报文都被三个驱动各解析一次**：扩到 6 轴会变成 6 次全比较，仍是微秒级，但属于"可优化点"。

**为什么不在这里按地址分发？** 因为分发需要门面知道报文格式（`rx_data[1]` 是从机地址），就把协议细节泄漏到应用层。当前写法让门面**只知道有 N 个电机**，不知道报文长什么样。

---

## 6 关键机制专讲

### 6.1 编码器直传：角度换算去哪了

旧版在 `Set_Joint_Angle` 里做 `lround(角度 × 51200 / 360)`；现在这条换算被删除，调用方直接给编码器计数：

| 物理量 | 编码器计数 | 说明 |
| --- | --- | --- |
| 1 圈 | 51200 | PD42S1 的分辨率 |
| 1° | ≈142.2222 | 51200 / 360 |
| 90° | 12800 | 常用直角位 |
| 180° | 25600 | 半圈 |
| -90° | -12800 | 负方向 |

当前代码中没有"度"这个单位：`Set_Joint_Position`、`Set_Joint_Positions`、`Set_Pose` 以及 `Struct_Arm_Pose::Joint_Encoder` 全部是 counts。这样做的好处：

- 门面与设备驱动单位一致，零换算、零浮点、零 `double` 软浮点调用；
- 代码尺寸与栈都下降（见 8.1、8.2）；
- 上层如果本来就以 counts 规划轨迹（或从上位机接收 counts），不会引入二次量化误差。

代价：

- **调用方必须知道单位**。`robot.cpp` 的串口调试值现在是 counts，输入 `90` 会得到约 0.63°，而不是 90°；这是最容易踩的坑。
- 若以后需要角度接口，建议新增一个**独立的** `Set_Joint_Angle(uint8_t, float)` 包装函数做换算，而不是把换算塞回编码器接口，这样两种语义都显式存在。

### 6.2 为什么是 `osDelay(3)` 而不是 `osDelay(2)`

FreeRTOS 的 `vTaskDelay(n)` 语义是"唤醒时刻 = 当前 tick 计数 + n"，不是"至少 n 毫秒"。设调用发生在第 k 个 tick 之后、相位为 φ（0 ≤ φ < 1 ms），则实际阻塞时间为：

```text
实际阻塞 = (k + n) − (k + φ) = n − φ
```

当 n = 3、φ → 1 ms 时，阻塞时间趋近 **2 ms**；当 φ = 0 时是 **3 ms**。所以 `osDelay(3)` 的保证是"**至少 2 ms**"，`osDelay(2)` 只能保证 1 ms。作者用 3 tick 换来了"即使调用点刚好落在 tick 末尾，也仍有 2 ms 间隔"的确定下界。

为什么需要 2 ms？因为位置命令是**两段式**（8 B + 5 B，间隔几十微秒），在 1 Mbit/s 上两帧合计约 238 µs，2 ms 留了约 8 倍余量，覆盖 HAL 调度开销、邮箱优先级仲裁和下一条命令的组帧时间。若总线上有重发（`AutoRetransmission = ENABLE`），2 ms 也可能不够——这是 R5 的成因之一。

对比：`Class_Chassis_MW::Output_To_Motor` 用 `osDelay(2)`，只保证 1 ms。两处不一致，说明该值是经验值。

### 6.3 轮询游标为什么放在门面而不是驱动

PD42S1 驱动没有任何查询状态（查询缓冲、时间戳、在途标志均已删除），每次调用只发一帧；但三个驱动仍然**不知道彼此存在**。如果让每个驱动自己决定何时查询，可能出现"三个驱动同时发查询"的突发；放在门面做游标，天然得到"轮流、均匀"的查询节奏。

这是一个典型的**调度上移**决策：驱动只管"怎么发一帧查询"，门面管"什么时候轮到谁"。代价是必须有人周期性调用 `Process_Position_Query`（当前是 `ArmTask`）；任务停摆时查询也停，但此时指令也停了，语义一致。

### 6.4 广播式回调分发的取舍

| 方案 | 优点 | 缺点 |
| --- | --- | --- |
| **当前：广播 + 各自过滤**（`crt_decare.cpp:104-107`） | 门面不认识协议；增加设备只需加数组元素；驱动自包含 | 每条帧被 N 个驱动解析；中断里 O(N) |
| 按地址查表分发 | O(1)；中断负载固定 | 门面必须知道"从机地址在载荷第 2 字节"，协议泄漏到应用层；新增设备要改门面 |
| 注册表（`std::map<addr, handler>`） | 兼顾两者 | 需要动态容器或静态表，代码量翻倍，收益在这个规模下不明显 |

当前选择对 3 个设备是合理的；如果扩到 12 轴且中断负载敏感，再考虑第二种。

### 6.5 `Init` 的三段式时序

```text
① 配置（纯内存，不发报文）
   三个 Init_Absolute_Position_Mode → 驱动内部只赋值
   意义：让"后面的第一条命令"有正确的地址、加速度、速度上限

② 夹爪上线（立即生效）
   Servo.Init → 标定 135° → 写 CCR、启动 PWM
   意义：夹爪在上电后立刻被驱动到 135°（张开），处于确定的机械状态

③ 下发初始位姿（开始运动）
   Set_Pose(Arm_Init_Pose) → 三条位置命令
   意义：让三个关节进入确定的编码器 0 位姿
```

风险在于第 ③ 步：**"确定的 0 counts"未必是"安全的位姿"**。如果机械臂上电时关节停在 90°（12800 counts），`Init` 会让它立刻向 0 运动约 90° 的行程（按 8.4 的估算约 1.5 s）。这在台架上可能只是"吓一跳"，在整机上可能撞结构。注释里的"暂定"说明这是已知待办。

### 6.6 夹爪：从逻辑状态到波形的四级映射

```text
Open / Closed（逻辑枚举，1 B）
   │  Gripper_Angle_Of：switch 标定
   ▼
135.0f / 110.0f（度）
   │  Set_Target_Angle 内 clamp 到 [0, Max_Angle]（默认 180）
   ▼
Calculate_Output：
   pulse = 500 + (2500 − 500) × 135/180 = 2000 µs
   compare = 2000 × 1e6 / 1e6 = 2000
   duty = 2000 / (19999 + 1) = 10.0%
   ▼
__HAL_TIM_SET_COMPARE(TIM1, CH1, 2000)
   │  写预装载寄存器，等下一个更新事件生效（≤20 ms）
   ▼
PE9 输出：每 20 ms 一个 2000 µs 的高电平脉冲
```

| 角度 | 脉宽 | CCR | 占空比 | 对应状态 |
| --- | --- | --- | --- | --- |
| 0° | 500 µs | 500 | 2.5% | —（不在枚举内） |
| 110° | 1722.2 µs | 1722 | 8.61% | `Closed` |
| 135° | 2000 µs | 2000 | 10.0% | `Open` |
| 180° | 2500 µs | 2500 | 12.5% | —（物理极限） |

两个实现细节：

1. **CCR 有预装载**（`OC1PE = 1`），新角度不是"立即生效"，而是"下一个 PWM 周期生效"——最坏 20 ms 延迟。对夹爪（机械时间常数远大于 20 ms）无影响。
2. **首次启动的第一个周期没有脉冲**：CCR 预装载要等更新事件才搬进有效寄存器，而有效寄存器初值为 0。`Servo.Init` 后最多 20 ms 内 PE9 保持低电平。若在意，可在 `HAL_TIM_PWM_Start` 前调用 `HAL_TIM_GenerateEvent(&htim1, TIM_EVENTSOURCE_UPDATE)` 先人为产生一次更新事件。

### 6.7 "无限位"是怎么来的

```cpp
const int max_encoder = std::numeric_limits<int>::max();     // 2147483647
const int min_encoder = std::numeric_limits<int>::lowest();  // -2147483648
```

驱动的 `Set_Target_Position` 会先把目标裁剪到 `[Min_Encoder, Max_Encoder]`，再用 `int64_t` 取绝对值避免 `INT_MIN` 取负溢出（`dvc_motor_pd42s1.cpp:80-121`）。所以这两个常量表示"**不裁剪**"，而不是"限位在 ±2147483647 个计数"。

后果：`Set_Joint_Position(0, 142222222)` 会把约 2778 圈的目标原样下发。驱动器会按 25 RPM/s 加速，约 12 s 后到达 300 RPM（=1800°/s）并继续转下去——机械臂会持续转到底（撞结构或扯线）。**这是当前最需要在软件层补上的保护。**

### 6.8 "开环"的确切含义

| 层面 | 状态 |
| --- | --- |
| 指令是否闭环 | 否。位置命令发出去后不做任何确认、不重发、不超时 |
| 位置是否可见 | 是，但只有"是否到位"这一个布尔量（`Position_Reached`），没有实际位置 |
| 该布尔量是否被用 | 否，全工程无 `Get_Position_Reached()` 调用 |
| 驱动器内部是否闭环 | 是。PD42S1 是闭环步进，丢步由它自己补偿，这是"开环指令"仍然可用的物理基础 |
| 机械臂层是否有安全监控 | 无 |

所以"开环"是**相对机械臂控制层**而言的：指令方向开环，执行机构内部闭环。在负载稳定、行程已知、有机械限位的场合够用；一旦需要"动作完成后再做下一步"，就必须把 `Position_Reached` 接进状态机。

---

## 7 与上层集成（当前仓库状态）

### 7.1 组合根：`robot.cpp`

```cpp
17: Class_Arm_Decare arm;

20: static void CAN2_PD42S1_Rx_Callback(CAN_RxHeaderTypeDef &Header,
21:                                    uint8_t *Buffer)
22: {
23:   arm.CAN_RxCpltCallback(Header, Buffer);
24: }

26: int jiont1 = 0;
27: int jiont2 = 0;
28: int jiont3 = 0;

30: Enum_Gripper_State gripper_state = Closed;

85:   CAN_Init(&hcan2, CAN_Frame_Type::Extended, CAN2_PD42S1_Rx_Callback);
87:   Synex.Init(&huart6, Serialplot_Checksum_8_ENABLE, 4, (char **)Variable_Assignment_List, Serialplot_Data_Type_INT32);

118: void StartARMTASK(void *argument)
119: {
120:   arm.Init();
121:
122:   for (;;)
123:   {
124:     arm.Set_Pose(jiont1, jiont2, jiont3, gripper_state);
125:     arm.Process_Position_Query();
126:     osDelay(2U);
127:   }
128: }
```

| 位置 | 作用 | 评价 |
| --- | --- | --- |
| `robot.cpp:17` | 全局实例，静态存储期 | 与仓库其他对象一致；`Init` 前对象已按类内默认值构造，安全 |
| `robot.cpp:20-24` | const → 非 const 的桥接 | 必要的适配层，只有一行转发 |
| `robot.cpp:26-30` | 关节目标 + 夹爪状态 | 关节改为 `int` 编码器计数；夹爪是逻辑枚举 |
| `robot.cpp:85` | 绑定 CAN2 回调 | 正确；`FilterID` 用默认 0 表示收全部扩展帧 |
| `robot.cpp:87` | Serialplot 输出类型 `INT32` | 与三个 `int` 变量匹配；若仍用 `FLOAT`，上位机会把整数位模式解释成浮点 |
| `robot.cpp:120` | `arm.Init()` 在任务里调用 | 正确（`osDelay` 需要调度器已启动） |
| `robot.cpp:124` | 每轮无条件下发当前目标 | 走四参数入口，简单直接；缺点是重复下发（R6） |
| `robot.cpp:126` | `osDelay(2U)` | 与类内 3 tick 延时叠加，形成 7~11 ms 循环 |

任务属性（`robot.cpp:102-108`）：

| 项 | 值 | 说明 |
| --- | --- | --- |
| 名称 | `ArmTask` | — |
| 栈 | `1024 × 4` = 4096 B | 远大于本模块约 192 B 的逐函数栈合计，余量充足 |
| 优先级 | `osPriorityAboveNormal` | 与 `SynexTask` 同级 |

串口输入解析（`robot.cpp:40-72`）：`jiont1/2/3` 直接 `static_cast<int>(Synex.Get_Variable_Value())`。Serialplot 的变量值本身是 `float`（文本解析结果），整数 counts 在 2^24 范围内可精确表示；若输入小数会被截断。第 3 通道（索引 3）是夹爪，每收到一次就翻转 `Open/Closed`。

### 7.2 共享变量的并发属性

`jiont1/2/3`、`gripper_state` 是**文件作用域全局变量**，存在跨上下文访问：

| 变量 | 类型 | 写者 | 读者 | 保护 |
| --- | --- | --- | --- | --- |
| `jiont1/2/3` | `int`（4 B） | `UART_Synex_Call_Back`（UART 中断） | `StartARMTASK` | 无（依赖 32 位对齐访问原子性） |
| `gripper_state` | `Enum_Gripper_State`（1 B） | 同上 | `StartARMTASK` | 无（M4 单字节存储是原子的） |

在 Cortex-M4 上，对齐的 32 位读写和单字节读写都是硬件原子操作，不会读到"半个值"。但严格来说：

1. 变量没有 `volatile`，跨上下文共享在 C++ 标准层面是 data race；当前因为循环内有外部函数调用，编译器必须重新读取，属于"碰巧正确"。
2. 中断可能在三个关节变量之间插入，导致"新一轮下发混合了上一轮的三个目标"。对当前手动调试场景影响很小；若将来做轨迹流式下发，建议改为"一次性快照 + 序号"或 `std::atomic`。

另外注意拼写：`jiont1/2/3` 应为 `joint`。它同时出现在串口变量名表（`"jiont1"`）与 C++ 变量名里，改名需要两边同步。

### 7.3 接入自检清单

| # | 检查项 | 通过条件 |
| --- | --- | --- |
| 1 | `MX_CAN2_Init()`、`MX_TIM1_Init()` 在 `Robot_Init()` 之前 | `main.c` 中顺序正确 |
| 2 | `CAN_Init(&hcan2, Extended, 回调)` 已调用 | 否则收不到反馈（指令仍可发） |
| 3 | `Init` 在调度器启动后、任务内调用一次 | 否则 `osDelay` 无效 |
| 4 | 三个驱动器从机地址配置为 0x05/0x06/0x07 | 用上位机确认 |
| 5 | 舵机 `Gripper_Max_Angle` 与实际规格一致 | 否则 135° 对应的脉宽偏移 |
| 6 | 机械臂上电位姿接近编码器 0 | 否则 `Init` 会产生大幅自动运动 |
| 7 | 总线两端 120 Ω 终端电阻、波特率 1 Mbit/s | 用示波器/CAN 分析仪确认 |
| 8 | PE9 与舵机信号线连接、共地 | 否则无 PWM 输出 |
| 9 | `ArmTask` 栈 ≥ 1 KB | 当前 4 KB，满足 |
| 10 | 无人并发调用本类接口 | 当前仅 `ArmTask` 调用，满足 |
| 11 | 查询节奏由应用层控制 | 每轮 `ArmTask` 至多调用一次 `Process_Position_Query` |
| 12 | 每条电机命令提交前 ≥2 个空闲邮箱 | 当前仅 `Set_Target_Omega` 检查；`Set_Target_Position` 未检查，依赖 3 ms 间隔 |
| 13 | 上位机输入是**编码器计数** | 当前 Serialplot 为 `INT32`；输入角度会被当成计数，行程缩小约 142 倍 |

---

## 8 静态验证与数据

> 本章数据来自 2026-11-16 00:21 的 `build/Debug` 产物：编译器 ST ARM Clang 21.1.1，选项 `-mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard -Wall -Og -g3 -std=gnu++17`。`crt_decare.cpp.obj` 生成于 00:21:26，晚于源文件最后修改时间（`crt_decare.h` 00:19:53、`crt_decare.cpp` 00:20:38、`robot.cpp` 00:21:08）。对象布局用 `-Xclang -fdump-record-layouts` 导出，栈数据来自同次 `-fstack-usage`。

### 8.1 编译与尺寸

整体链接结果（Debug 预设）：

| 项 | 结果 |
| --- | --- |
| 构建 | `scripts/build.ps1 -Preset Debug` 成功 |
| FLASH | 31572 B / 1 MB（3.01%） |
| RAM | 28432 B / 128 KB（21.69%） |
| 产物 | `build/Debug/EI.elf` |

`crt_decare.cpp.obj` 的段数据：

| 段 | 大小 | 说明 |
| --- | --- | --- |
| `.text`（8 个函数段） | 618 B | 见下方逐函数表 |
| `.ARM.exidx` | 64 B | 8 个函数 × 8 B |
| `size` 的 text 列 | 682 B | = 618 + 64（该列把 exidx 计入） |
| `.data` / `.bss` / `.rodata` | 0 / 0 / 0 | 无静态数据、无常量段 |
| 对象实例 | `Class_Arm_Decare` 136 B（0x88），全局 1 个（`robot.cpp.obj` 的 `.data`，符号 `arm`） |

逐函数代码尺寸（符号表实测）：

| 函数 | 大小 |
| --- | --- |
| `Init` | 236 B |
| `Set_Pose(const Struct_Arm_Pose&)` | 96 B |
| `Set_Pose(int, int, int, Enum_Gripper_State)` | 88 B |
| `Set_Joint_Positions` | 60 B |
| `Process_Position_Query` | 42 B |
| `CAN_RxCpltCallback` | 36 B |
| `Set_Gripper_State` | 32 B |
| `Set_Joint_Position` | 28 B |
| **合计** | **618 B** |

与旧版对比：旧代码段 720 B，旧 `Set_Joint_Angle` 96 B、`Set_Joint_Angles` 208 B、`Init` 284 B；本次分别降到 28 B、60 B、236 B，主要节省来自删除 `double` 角度换算与 `lround` 调用。匿名命名空间的 `Gripper_Angle_Of` 没有独立符号，已内联到两个调用者中。

### 8.2 栈用量（`-fstack-usage`，单位字节）

> 数据取自 `build/Debug/CMakeFiles/EI.dir/Code/App/Arm/crt_decare.cpp.su`（2026-11-16 00:21 的构建）。

| 函数 | 栈峰值 | 说明 |
| --- | --- | --- |
| `Init` | 72 | 两个 `int` 边界 + 调用三个驱动时的实参保存 |
| `Set_Pose(const Struct_Arm_Pose&)` | 24 | 引用与拆包 |
| `Set_Pose(int, int, int, Enum)` | 24 | 四个形参 + 调用 |
| `Set_Joint_Positions` | 24 | 三个 `int` 形参 + 调用 |
| `CAN_RxCpltCallback` | 24 | 迭代器与引用 |
| `Set_Joint_Position` | 16 | 两个形参 + 调用 |
| `Process_Position_Query` | 8 | 仅游标 |
| `Set_Gripper_State` | 0 | 完全内联/尾调用 |
| **逐函数合计** | **192 B** | 不是最深调用链，只是各函数局部量的和 |

最深调用链 `Init → Set_Pose(const&) → Set_Pose(4 参) → Set_Joint_Positions → Set_Joint_Position → Set_Target_Position → CAN_Transmit_Data → HAL_CAN_AddTxMessage` 的局部变量合计约 **200~300 B**，相对 4 KB 任务栈不到 10%，栈不是瓶颈。

与旧版对比：`Init` 80→72 B，`Set_Joint_Angles` 48→24 B，`Set_Joint_Angle` 24→16 B；删除 `double` 中间量后栈也略有下降。

### 8.3 对象布局与接口验证

记录布局导出（`-mcpu=cortex-m4`）：

| 类型 | 大小 / 对齐 | 字段偏移 |
| --- | --- | --- |
| `Struct_Arm_Pose` | 16 B / 4 | `Joint_Encoder` 0（12 B）；`Gripper_State` 12（1 B）；填充 13~15 |
| `Enum_Gripper_State` | 1 B | `uint8_t` 底层类型 |
| `Class_Motor_PD42S1` | 32 B / 4 | 句柄 0，地址 4，ID 8，齿轮比 12，加速度 16，速度 18，上限 20，下限 24，到位标志 28 |
| `Class_Motor_Servo` | 36 B / 4 | 句柄 0，通道 4，频率 8，ARR 12，脉宽 16/20，最大角 24，目标角 28，占空比 32 |
| `Class_Arm_Decare` | 136 B / 4 | `Motor_Joint[3]` 0~95，`Motor_Gripper` 96~131，`Query_Motor_Index` 132，填充 133~135 |

接口验证：

- **两个 `Set_Pose` 重载**：`nm` 显示两个独立符号（96 B / 88 B），说明编译器按参数列表正确区分；调用点 `Set_Pose(Arm_Init_Pose)` 与 `Set_Pose(j1, j2, j3, state)` 分别命中结构体版与四参数版。
- **结构体版委托**：`crt_decare.cpp:90-92` 把 `Pose.Joint_Encoder[]` 与 `Pose.Gripper_State` 拆开调用四参数版，没有第二份发送逻辑。
- **标定表**：`Gripper_Angle_Of(Open)` 返回 135.0f，`Gripper_Angle_Of(Closed)` 返回 110.0f；非法值兜底返回 135.0f。两个角度与旧版枚举值一致，因此夹爪实际行为未变。
- **关节单位**：`Set_Joint_Position` 直接把 `int` 传给 `Set_Target_Position`，中间没有浮点或取整；`12800` 仍然是 1/4 圈。

### 8.4 运动时间估算（关键参数体检）

按驱动头文件的语义，`acceleration_rpm_per_second = 25`（RPM/s）、`speed_rpm = 300`（RPM）。从静止到静止做对称梯形/三角形运动，距离 d（圈）、加速度 a = 25/60 = 0.4167 圈/s²：

```text
加速段：d/2 = ½·a·t_a²   →  t_a = √(d/a)
总时间：T = 2·t_a
峰值速度：v_peak = a·t_a
```

| 行程 | 等价编码器计数 | 距离（圈） | 加速段 | 总时间 | 峰值转速 | 是否达到 300 RPM |
| --- | --- | --- | --- | --- | --- | --- |
| 1° | 142 | 0.00278 | 0.082 s | **0.16 s** | 2.0 RPM | 否 |
| 10° | 1422 | 0.0278 | 0.258 s | **0.52 s** | 6.5 RPM | 否 |
| 45° | 6400 | 0.125 | 0.548 s | **1.10 s** | 13.7 RPM | 否 |
| 90° | 12800 | 0.25 | 0.775 s | **1.55 s** | 19.4 RPM | 否 |
| 180° | 25600 | 0.5 | 1.095 s | **2.19 s** | 27.4 RPM | 否 |

**结论**：在当前参数下，**任何小于约 60 圈（21600°）的行程都到不了 300 RPM**——按 25 RPM/s 加速到 300 RPM 需要 12 s、走过 30 圈，往返就是 60 圈，而机械臂的单轴行程通常不足 1 圈。所以 `speed_rpm = 300` 在本应用里几乎永远不起作用，实际运动完全由加速度决定。

可压缩空间：把加速度提到协议上限 200 RPM/s，180° 的运动时间从 2.19 s 降到 0.775 s（约 2.8 倍）；再快就超出协议字段量程。因此 `acceleration = 25` 是"以时间换平稳"的保守值，**调试时应优先调它，而不是调 `speed_rpm`**。

### 8.5 CAN 负载估算

每次 `Process_Position_Query` 都发一帧，`ArmTask` 每轮调用一次，按"单次循环（平均 9 ms）"计：

| 流量 | 帧数 | 时间 |
| --- | --- | --- |
| 位置命令（3 × 2 帧） | 6 | 3 × 238 µs = 714 µs |
| 位置查询（每轮 1 帧 5 B） | 1 | 107 µs |
| 查询回复（每查 1 次回 1 帧 7 B） | 1 | 123 µs |
| **合计** | **8** | **≈944 µs** |
| **总线占用率** | | **944 / 9000 ≈ 10.5%** |

总占用约 10.5%，余量充足。即使进一步做到每轮 3 个关节全查（+2 条查询、+2 条回复 ≈ +460 µs），占用率也只到约 16%。

### 8.6 注释与实现一致性审计

对头文件第 40~48 行的六条约定逐条核对：

| 条 | 声明 | 实现证据 | 结论 |
| --- | --- | --- | --- |
| 1 | `Init` 前完成 CAN2/TIM1/GPIO 初始化并调用 `CAN_Init` | `main.c` 初始化外设；`robot.cpp:85` 调 `CAN_Init`；`robot.cpp:120` 调 `Init` | ✅ 一致 |
| 2 | TIM1 1 MHz、ARR=19999、CH1 未启动 | `tim.c:48` PSC=167、`tim.c:50` Period=19999；`HAL_TIM_PWM_Start` 只在 `dvc_motor_servo.cpp:35` | ✅ 一致 |
| 3 | `Init` 在 RTOS 任务中调用一次 | `robot.cpp:120`，`StartARMTASK` 内 | ✅ 一致 |
| 4 | `Init` 与控制接口含任务延时，禁止中断调用 | `crt_decare.cpp:70` `osDelay(3)`；`Init` 经 `Set_Pose` 间接调用三次 | ✅ 一致 |
| 5 | 同一 CAN2 由调用方串行调度，每条命令前保证 ≥2 个空闲邮箱 | 串行 ✅（仅 `ArmTask`，查询调度已完全上移）；**"保证 2 个空闲邮箱"未实现**——`Set_Target_Position` 无检查，仅 `Set_Target_Omega` 检查 `< 2` | ⚠️ 部分成立 |
| 6 | 调用方保证索引/枚举/编码器计数合法，不做校验 | `Set_Joint_Position` 直接下标、无范围判断 | ✅ 一致 |

另有几条文件内注释需要澄清：

| 位置 | 注释 | 事实 |
| --- | --- | --- |
| `crt_decare.h:14` | "角度在 crt_decare.cpp 内标定" | 准确：135/110 只在 `Gripper_Angle_Of` 出现 |
| `crt_decare.h:57` | "初始化设备后…不执行零点标定" | 准确：没有发送 0xFB 清状态或零点命令。但随后发送的 0 counts 是"驱动器当前零点"的绝对值，不是"当前位置" |
| `crt_decare.h:71-73` | "直接传参版本，避免在调用点构造聚合体" | 准确：四参数版由结构体版和运行期调用共同使用 |
| `crt_decare.cpp:33` | "Keep the existing unrestricted joint encoder command range until joint limits are defined" | 准确，且是作者主动留下的待办 |

---

## 9 风险、限制与改进建议

### 9.1 风险清单

按"后果严重度 × 触发概率"排序。级别：🔴 高 / 🟠 中 / 🟡 低。

| ID | 级别 | 风险 | 代码证据 | 后果 |
| --- | --- | --- | --- | --- |
| R1 | 🔴 | **上电即命令编码器 0** | `crt_decare.cpp:55` + `Arm_Init_Pose` 全 0 | 机械臂从任意上电位姿自动运动到各驱动器零点，可能撞结构/限位。90° 行程约 1.5 s |
| R2 | 🔴 | **无软限位** | `crt_decare.cpp:34-35` 用 `INT_MAX/INT_MIN` | 误传大编码器值（如 `142222222`）会让关节朝极限方向持续运动 |
| R3 | 🔴 | **从未使能/失能/制动** | 全工程无 `Set_Status_ENABLE/Set_Status_DISABLE/Brake` 调用 | 上电是否出力取决于驱动器默认状态；没有软件急停路径 |
| R4 | 🟠 | **关节索引不校验** | `crt_decare.cpp:66` 直接 `Motor_Joint[Joint_Index]` | `Joint_Index > 2` 时越界访问，UB |
| R5 | 🟠 | **发送失败被静默丢弃** | `crt_decare.cpp:66` → `dvc_motor_pd42s1.cpp:119-120` 两处 `(void)CAN_Transmit_Data` | 邮箱满时只发出半条命令，驱动器校验失败丢弃，目标位置静默丢失，无重试、无上报 |
| R6 | 🟠 | **每约 9 ms 重复下发同一目标** | `robot.cpp:124` 无条件 `Set_Pose` | 若驱动器每次都从当前位置重算梯形曲线，运动会被切成小段；需用上位机确认驱动行为 |
| R7 | 🟡 | **`Position_Reached` 未被消费** | 全工程无 `Get_Position_Reached()` 调用 | 无法知道动作是否完成，无法做串行动作序列 |
| R8 | 🟡 | **`Init` 不幂等** | `crt_decare.cpp:46` 复位游标 + `crt_decare.cpp:55` 重复下发 0 | 重复初始化会重新触发运动 |
| R9 | 🟡 | **时基硬编码** | `crt_decare.cpp:53` 传 `1000000U`，与 `tim.c:48` PSC 强耦合 | 改 TIM1 分频后舵机角度全错，无编译期检查 |
| R10 | 🟡 | **共享目标变量非 `volatile`** | `robot.cpp:26-30` | 当前"碰巧正确"；将来加优化/改结构可能读到陈旧值 |
| R11 | 🟡 | **舵机首个周期无脉冲** | CCR 预装载 + `HAL_TIM_PWM_Start` 顺序 | 上电瞬间 ≤20 ms 无脉冲，个别数字舵机可能抖动 |
| R12 | 🟡 | **`CAN_RxCpltCallback` 广播成本 O(N)** | `crt_decare.cpp:104-107` | 3 轴时可忽略；扩到多轴后中断时间线性增长 |
| R13 | 🟡 | **命名不一致** | `crt_decare` / `Class_Arm_Decare` / `Struct_Arm_Pose` / `jiont*` 拼写 | 新人理解成本；`Decare` 无注释说明含义；`Pose` 实际是执行器目标 |
| R14 | 🟡 | **查询调度完全上移，驱动不再节流** | `dvc_motor_pd42s1.h:40-41`；`dvc_motor_pd42s1.cpp:162-173` | 每次调用都立即尝试发一帧（不检查返回值）；紧循环或并发调用会挤占总线和邮箱 |
| R15 | 🟡 | **非限定枚举名进入全局作用域** | `crt_decare.h:16-19` 的 `Open`/`Closed` | 当前工程未发现冲突；将来若在其他头文件定义同名标识符会编译冲突或歧义 |
| R16 | 🟠 | **上位机输入单位变为编码器计数** | `robot.cpp:26-33,87` | 仍按角度输入会被当成计数，行程缩小约 142 倍（90° 只走 0.63°），容易误判为无响应；通道名 `jiont1` 本身不提示单位 |

### 9.2 三个最需要处理的问题

**① 上电运动（R1）**：这是最可能在上电后几秒内造成物理损坏的问题。最小改动是把 `Arm_Init_Pose` 改成"当前上电位姿"或干脆不在 `Init` 里下发位姿：

```cpp
// 建议：Init 只做配置，不产生运动；初始位姿由上层显式下发
void Class_Arm_Decare::Init(float Gripper_Max_Angle)
{
  // ... 三个电机的配置 ...
  Motor_Gripper.Init(
      &htim1, TIM_CHANNEL_1,
      Gripper_Angle_Of(Closed),  // 闭合更安全
      Gripper_Max_Angle, 1000000U);
  // 删除 Set_Pose(Arm_Init_Pose);
}
```

如果必须保留"上电回零"，至少应让第一个目标由外部传入，并在上层做"确认安全后才使能"的流程。

**② 软限位（R2）**：`Init_Absolute_Position_Mode` 已经支持 `max_encoder/min_encoder`，只需把 `INT_MAX/INT_MIN` 换成真实限位。换算只在**初始化配置**里做一次，不进入实时路径：

```cpp
// 例：关节 1 行程 ±170°，换算为编码器计数
const int max_encoder = static_cast<int>(170.0f * 51200.0f / 360.0f);  //  24177
const int min_encoder = -max_encoder;
```

注意当前三个关节共用同一对上下限；若各轴行程不同，需要把 `Init` 改成接收三组限位或按轴配置。

**③ 发送结果可见（R5）**：把 `Set_Target_Position` 改成返回状态，并在门面里聚合：

```cpp
// dvc_motor_pd42s1.h
HAL_StatusTypeDef Set_Target_Position(int target_encoder);
```

```cpp
// dvc_motor_pd42s1.cpp 内部
HAL_StatusTypeDef status = static_cast<HAL_StatusTypeDef>(
    CAN_Transmit_Data(CAN_Handler, CAN_Tx_ID, tx_data, 8U));
if (status == HAL_OK)
{
  status = static_cast<HAL_StatusTypeDef>(
      CAN_Transmit_Data(CAN_Handler, CAN_Tx_ID, &tx_data[8], 5U));
}
return status;
```

配套在 `Set_Joint_Position` 里检查 `HAL_CAN_GetTxMailboxesFreeLevel(CAN_Handler) >= 2`（与 `Set_Target_Omega` 的邮箱检查保持一致）。

### 9.3 建议的接口补充（示意，未实施）

```cpp
// 1) 使能与安全
void Enable();                       // 三个关节 Set_Status_ENABLE
void Disable();                      // 三个关节 Set_Status_DISABLE + 夹爪保持
void Brake();                        // 三个关节 Brake

// 2) 反馈
bool Is_Joint_Reached(uint8_t Joint_Index) const;   // 转发 Get_Position_Reached
void Process_Position_Query();                      // 已有；建议固定每轮一次

// 3) 状态
bool Is_Initialized() const;         // 防止未 Init 就下发

// 4) 可选：角度便捷入口（内部换算，保留编码器核心接口）
void Set_Joint_Angle(uint8_t Joint_Index, float Angle);
```

其中 `Enable/Disable` 优先级最高：它同时解决 R3，也是"上电不动作"方案的前提。第 4 项只是便利包装，不应替换现有的编码器接口。

### 9.4 不建议改动的部分

| 设计 | 理由 |
| --- | --- |
| 逻辑枚举 + `Gripper_Angle_Of` 标定 | 标定集中、类型安全、默认零值安全；换舵机只改一处 |
| 关节直传编码器计数 | 与驱动单位一致、零换算、代码最薄；需要角度时加独立包装即可 |
| 两个 `Set_Pose` 重载 | 预设与运行期都自然；结构体版委托四参数版，只有一份实现 |
| 门面持有具体设备对象（组合） | 嵌入式场景下不必为可测试性引入虚函数；当前写法零开销 |
| 接口内含 `osDelay` | 把 CAN 时序约束封装在模块内是正确的；只需在文档里说清"会阻塞" |
| 广播式回调 | 3 轴的 O(N) 可忽略，换来门面对协议的零认知 |
| 头文件放 `inline constexpr Arm_Init_Pose` | 正确使用 C++17 内联变量，不占存储 |

---

## 10 附录

### 10.1 接口速查

| 接口 | 输入 | 输出/副作用 | 阻塞 | 上下文 |
| --- | --- | --- | --- | --- |
| `Init(float max_angle = 180)` | 舵机行程 | 配置 4 个设备；下发初始目标；启动 PWM | 是，6~9 ms | 任务，一次性 |
| `Set_Gripper_State(Enum)` | 逻辑状态 | 标定角度 → 写 CCR，下一个 PWM 周期生效 | 否 | 任务 |
| `Set_Joint_Position(uint8_t, int)` | 索引 + 编码器计数 | 2 帧 CAN | 是，2~3 ms | 任务 |
| `Set_Joint_Positions(int, int, int)` | 三个编码器计数 | 6 帧 CAN | 是，6~9 ms | 任务 |
| `Set_Pose(const Struct_Arm_Pose&)` | 位姿结构体 | 6 帧 CAN + 1 次 CCR | 是，6~9 ms | 任务 |
| `Set_Pose(int, int, int, Enum)` | 三个计数 + 夹爪状态 | 6 帧 CAN + 1 次 CCR | 是，6~9 ms | 任务 |
| `Process_Position_Query()` | — | 1 帧 5 B 查询（每次调用）+ 游标推进 | 否（仅入发送邮箱） | 任务 |
| `CAN_RxCpltCallback(header, data)` | CAN 帧 | 三个驱动各自解析 | 否 | CAN2 RX0 中断 |

### 10.2 行号索引

| 文件 | 行 | 内容 |
| --- | --- | --- |
| `crt_decare.h` | 12~20 | 夹爪逻辑状态枚举 |
| | 22~32 | 位姿结构体 |
| | 34~36 | 初始化位姿常量 |
| | 38~49 | 六条调用约定 |
| | 50~54 | 类与设备成员 |
| | 56~58 | `Init` |
| | 60 | `Set_Gripper_State` |
| | 62~63 | `Set_Joint_Position` |
| | 65~66 | `Set_Joint_Positions` |
| | 68~69 | `Set_Pose`（结构体） |
| | 71~73 | `Set_Pose`（四参数） |
| | 75 | `Process_Position_Query` |
| | 77~78 | `CAN_RxCpltCallback` |
| | 80~81 | 轮询游标 |
| `crt_decare.cpp` | 13~27 | `Gripper_Angle_Of` 标定函数 |
| | 29~56 | `Init` |
| | 58~61 | `Set_Gripper_State` |
| | 63~71 | `Set_Joint_Position`（直传编码器 + 3 tick） |
| | 73~79 | `Set_Joint_Positions` |
| | 81~86 | `Set_Pose`（四参数，实际实现） |
| | 88~93 | `Set_Pose`（结构体，委托） |
| | 95~99 | `Process_Position_Query` |
| | 101~108 | `CAN_RxCpltCallback` |
| `robot.cpp` | 17 | 全局实例 |
| | 20~24 | CAN2 回调桥接 |
| | 26~30 | 关节目标与夹爪状态 |
| | 32~38 | 串口变量名表 |
| | 40~72 | 串口回调（`INT32` → `int`） |
| | 85 | `CAN_Init` |
| | 87 | Serialplot 类型 `INT32` |
| | 102~108 | `ArmTask` 属性 |
| | 118~128 | `StartARMTASK` |
| `dvc_motor_pd42s1.h` | 19~30 | 位置模式初始化与位置接口声明 |
| `dvc_motor_pd42s1.cpp` | 80~121 | `Set_Target_Position`（组帧/分帧/丢弃返回值） |
| | 162~173 | `Process_Position_Query`（无状态：每次调用发一帧 5 B 查询） |
| | 175~198 | `CAN_RxCpltCallback`（地址过滤 + 校验和） |
| `dvc_motor_servo.cpp` | 14~36 | `Init`（CCR + PWM 启动） |
| | 38~47 | `Set_Target_Angle`（限幅 + 写 CCR） |
| | 49~81 | `Calculate_Output`（脉宽/CCR/占空比） |
| `tim.c` | 47~100 | TIM1 配置 |
| `can.c` | 62~93 | CAN2 配置（1 Mbit/s） |

### 10.3 术语

| 术语 | 含义 |
| --- | --- |
| PD42S1 | 带 CAN 接口的闭环步进电机驱动器，本工程用绝对位置模式 |
| 编码器计数 | PD42S1 的位置单位，每圈 51200 counts；1 count ≈ 0.00703125° |
| 从机地址 | 协议载荷第 2 字节，用于在同一条总线上区分多个驱动器（本工程 0x05/0x06/0x07） |
| 两段式命令 | 13 字节的位置命令被拆成 DLC=8 和 DLC=5 两条同 ID 的扩展帧连续发送 |
| CCR | 捕获/比较寄存器值，PWM1 模式下决定高电平持续的计数个数 |
| OC1PE | 输出比较预装载使能位，置位后 CCR 写入在下一个更新事件才生效 |
| 调度上移 | 查询帧的发送时机与频率由应用层（`ArmTask` + 门面游标）决定；驱动每次调用只发一帧 |
| 开环指令 | 指令发出后不确认、不重发、不判断到位 |
| 标定映射 | 夹爪逻辑状态 `Open/Closed` → 舵机角度 135°/110° 的映射，只在 `Gripper_Angle_Of` 中 |
| 重载 | 两个同名 `Set_Pose`，按参数列表在编译期选择；结构体版委托四参数版 |

### 10.4 相关文件

| 文件 | 与本模块的关系 |
| --- | --- |
| `Code/App/robot.cpp` | 组合根：实例、回调桥接、任务调度、串口调试 |
| `Code/Module/Device/Motor/Motor_PD42S1/dvc_motor_pd42s1.*` | 关节驱动（协议、分帧、查询） |
| `Code/Module/Device/Motor/Motor_Servo/dvc_motor_servo.*` | 夹爪驱动（角度→PWM） |
| `Code/BSP/Driver/CAN/drv_can.*` | CAN 初始化、过滤器、发送、RX0 中断分发 |
| `Core/Src/can.c` | CAN2 位时序（1 Mbit/s）、GPIO、中断优先级 |
| `Core/Src/tim.c` | TIM1 1 MHz / 50 Hz、PE9 复用 |
| `Core/Src/main.c` | 外设初始化顺序（`Robot_Init` 之前） |
| `Core/Inc/FreeRTOSConfig.h` | 1 ms tick、优先级、堆大小 |
| `Code/App/Chassis/Mecanum_for_42/crt_mw.*` | 同层参照：同样的组合式应用对象 |

---

*本文档于 2026-11-16 按当前源码同步：关节接口为编码器直传，夹爪为逻辑状态 + `.cpp` 标定，`Set_Pose` 提供结构体与四参数两个重载。若后续修改 `crt_decare.{h,cpp}`，第 4、5、8、10 章的行号需再次同步。*


