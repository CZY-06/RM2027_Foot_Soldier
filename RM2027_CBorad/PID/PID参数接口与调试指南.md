# PID 接口、配置参数与调参指南

本目录提供可复用的实例化 PID 算法，保存每个控制对象的系数、积分、滤波与误差历史。本文合并了函数速查、配置字段、当前启用状态和 VOFA+ 波形调试方法。

一次只调整一个环节。先确认目标、反馈、输出和实际周期单位，再观察饱和、振荡、响应速度和稳态误差，按文中对应参数说明修改。

## 本目录内容

# PID 调用指南

函数、配置字段、运行状态和启用情况见 [PID 接口速查表](PID参数接口与调试指南.md)。

## 文件与当前状态

本目录位于 `/home/czy/D/RM2027_Foot_Soldier/RM2027_CBorad/PID`，提供标准 C 的位置式 PID。每个被控对象建立独立的 `PID_HandleTypeDef`，分别保存配置、积分、滤波和误差历史。

VOFA+ 的 14 通道 JustFloat 波形发送已接入 C 板主循环，默认观察右前轮 ID1。连接方法、通道表和调参步骤见 [VOFA+ 波形观察与 PID 调参指南](PID参数接口与调试指南.md)。

2026 年 12 月 9 日已加入六类可配置优化，以及后续功率控制使用的外部输出反馈接口。PlatformIO 和 CubeIDE 均已配置本目录的源文件及头文件路径。

| 优化方向 | 配置方式 | 当前底盘默认状态 |
| --- | --- | --- |
| 滤波 | 反馈、微分、输出分别设置时间常数 | 时间常数均为零，直通 |
| 变速积分 | 设置完整积分及停止积分的误差阈值 | 关闭 |
| 积分分离 | 设置阈值，并选择冻结或清零 | 关闭 |
| 微分先行 | DerivativeOnMeasurement | 关闭，Kd=0 |
| 前馈 | FeedforwardEnabled，逐周期传入前馈 | 关闭 |
| 抗饱和 | 条件积分、回算或仅积分限幅 | 条件积分 |
| 外部限流反馈 | BackCalculationGain，计算后回传最终给定 | 接口可用，回算增益为零 |

底盘当前从第一周期直接运行 PI，Kp=8、Ki=10、Kd=0，每轮输出限幅 ±10000，积分项限幅 ±3000。新增选项采用全零默认值，便于逐项调参。此前实物条件为悬空、尚未安装云台，新增参数的实际效果需上板确认。

## 调用关系

```text
键盘 / 遥控器 → 运动解算 → 四轮目标转子 rpm
    ↓
Chassis_SpeedControl_Update()，每轮一个独立句柄
    ↓
反馈滤波 → P / 积分优化 / D → 前馈叠加
    ↓
内部抗饱和、输出滤波及限幅
    ↓
后续功率模块分配最终电流 → CAN 发送
    ↓
成功提交后将最终指令交给 PID_ApplyOutputFeedback()
```

`Chassis_Control` 处理目标死区、换向和停止状态。通用 PID 计算误差对应的控制输出。功率分配在上述流程中留出了接口位置，当前尚未实现功率模块。

## 基本配置

`PID_StructInit()` 将 Kp、Ki、Kd 设为零，将 OutputLimit、IntegralLimit 设为 1。Optimization 全零时保持原来的矩形积分、误差微分和条件积分抗饱和。

| 成员 | 含义 | 条件 |
| --- | --- | --- |
| Kp | 每单位误差对应的比例输出 | 非负有限数 |
| Ki | 每单位误差每秒累积的积分输出 | 非负有限数 |
| Kd | 每单位误差变化率对应的微分输出 | 非负有限数 |
| OutputLimit | 最终输出绝对值上限 | 有限数且大于零 |
| IntegralLimit | 积分输出绝对值上限 | 0 至 OutputLimit |
| Optimization | PID_OptimizationTypeDef 优化参数 | 见下表 |

当前输入使用减速器前的转子 rpm，输出使用 C620 电流原始给定。Kp 单位为给定/rpm，Ki 为给定/(rpm·s)，Kd 为给定·s/rpm。其他用途可使用不同输入输出单位，但目标与反馈必须保持一致。

## 优化参数

| Optimization 成员 | 单位和用法 |
| --- | --- |
| FeedbackFilterTimeS | 反馈低通时间常数，秒，零直通 |
| DerivativeFilterTimeS | 微分低通时间常数，秒，零直通 |
| OutputFilterTimeS | 输出低通时间常数，秒，零直通 |
| VariableIntegralLow | 完整积分误差绝对值上限，和输入同单位 |
| VariableIntegralHigh | 停止积分误差绝对值下限，零关闭，启用时必须大于 Low |
| IntegralSeparationThreshold | 积分分离误差阈值，零关闭 |
| SeparationMode | PID_INTEGRAL_SEPARATION_FREEZE 冻结，PID_INTEGRAL_SEPARATION_CLEAR 清零 |
| DerivativeOnMeasurement | true 使用反馈负微分，false 使用误差微分 |
| FeedforwardEnabled | true 时将外部前馈加入总输出 |
| AntiWindup | PID_ANTI_WINDUP_CONDITIONAL、PID_ANTI_WINDUP_NONE 或 PID_ANTI_WINDUP_BACK_CALCULATION |
| BackCalculationGain | 回算增益，单位 1/s，外部输出反馈也使用此参数 |

所有浮点配置均需有限且非负。回算式内部抗饱和要求 BackCalculationGain 大于零。外部输出反馈可与条件积分配合，需配置正的 BackCalculationGain 才会修正积分。

### 滤波

三类滤波均使用实际采样时间计算一阶低通权重。

```text
alpha = elapsedS / (timeConstantS + elapsedS)
filtered = alpha × input + (1 - alpha) × previous
```

第一次反馈采样直接初始化为当前反馈。首次微分为零。输出滤波从复位后的零输出开始。复位会同时清除三类历史。

### 变速积分

误差绝对值不超过 Low 时，积分增量权重为 1。位于 Low 与 High 之间时线性减小，达到或超过 High 时为 0。

```text
积分增量 = Ki × error × elapsedS × weight
```

该实现对正负误差使用相同区间。积分消退速度也会受到变速权重影响。

### 积分分离

误差绝对值达到或超过阈值时停止误差积分。FREEZE 保留已有积分，CLEAR 清除已有积分。

冻结模式仍允许抗饱和回算修正已有积分。清零模式在分离期间维持零积分，内部回算和外部输出反馈均遵守此约定。变速积分与积分分离同时启用时，先判断分离条件。

### 微分先行

```text
误差微分 D = Kd × (error - previousError) / elapsedS
微分先行 D = -Kd × (filteredFeedback - previousFeedback) / elapsedS
```

选择微分先行后，目标阶跃不会直接进入 D 项。微分计算后可以继续进行微分低通滤波。首次计算和复位后的第一次计算将 D 项设为零。Kd=0 时 D 项输出为零。

### 前馈

前馈按周期由调用者传入，使用与最终输出一致的单位。PID_Calculate() 相当于传入零前馈，使用 PID_CalculateWithFeedforward() 可提供非零前馈。

```text
总请求 = P + I + D + feedforward
```

FeedforwardEnabled 开启后参与叠加。前馈与其他项一起接受滤波、限幅和抗饱和处理。前馈函数或物理模型由应用根据实际设备建立。

### 内部抗饱和

CONDITIONAL 以包含前馈的总请求判断饱和。超过正上限且误差为正，或低于负上限且误差为负时，停止本周期积分增长。

BACK_CALCULATION 先计算实际输出，再按差值修正积分，修正值用于下一周期。

```text
积分修正 = min(BackCalculationGain × elapsedS, 1) × (本次输出 - 总请求)
```

启用输出滤波时，滤波引起的输出差也包含在回算中。NONE 继续执行积分硬限幅和最终输出限幅。

回算修正用于 Ki>0 的实例。Ki=0 时仍可通过显式调用 PID_TrackOutput() 预置积分。

## 函数接口

```c
void PID_StructInit(PID_InitTypeDef *init);
bool PID_Init(PID_HandleTypeDef *handle, const PID_InitTypeDef *init);
void PID_Reset(PID_HandleTypeDef *handle);
float PID_Calculate(PID_HandleTypeDef *handle, float target,
                    float feedback, float elapsedS);
float PID_CalculateWithFeedforward(PID_HandleTypeDef *handle, float target,
                                   float feedback, float feedforward, float elapsedS);
bool PID_ApplyOutputFeedback(PID_HandleTypeDef *handle, float appliedOutput, float elapsedS);
void PID_TrackOutput(PID_HandleTypeDef *handle, float target,
                     float feedback, float output);
```

PID_Init() 校验配置并清除状态，失败时返回 false 且原句柄保持原值。计算函数必须在初始化成功后使用，elapsedS 必须是正的秒数，10 ms 对应 0.010f。

输入或中间计算出现非有限值时复位并返回零。PID_Reset() 保留配置并清除运行状态，应用停车时还需实际发送零给定。

## 四轮独立实例示例

```c
#include "PID.h"

static PID_HandleTypeDef wheelPID[4];

bool WheelPID_Init(void)
{
  PID_InitTypeDef PID_InitStructure;
  PID_StructInit(&PID_InitStructure);
  PID_InitStructure.Kp = 8.0f;
  PID_InitStructure.Ki = 10.0f;
  PID_InitStructure.Kd = 0.0f;
  PID_InitStructure.OutputLimit = 10000.0f;
  PID_InitStructure.IntegralLimit = 3000.0f;

  for (unsigned i = 0U; i < 4U; i++)
  {
    if (!PID_Init(&wheelPID[i], &PID_InitStructure))
    {
      return false;
    }
  }
  return true;
}

void WheelPID_Update(const float targetRPM[4], const float feedbackRPM[4],
                     float elapsedS, float current[4])
{
  for (unsigned i = 0U; i < 4U; i++)
  {
    current[i] = PID_Calculate(&wheelPID[i], targetRPM[i], feedbackRPM[i], elapsedS);
  }
}
```

### 逐项配置示例

下面为配置字段的填写示例，数值用于展示接口。需要按轮速响应调整，当前底盘默认未启用这些新增选项。

```c
PID_InitTypeDef PID_InitStructure;
PID_StructInit(&PID_InitStructure);
PID_InitStructure.Kp = 8.0f;
PID_InitStructure.Ki = 10.0f;
PID_InitStructure.Kd = 0.0f;
PID_InitStructure.OutputLimit = 10000.0f;
PID_InitStructure.IntegralLimit = 3000.0f;

/* 示例反馈滤波时间常数 10 ms。 */
PID_InitStructure.Optimization.FeedbackFilterTimeS = 0.010f;

/* 示例误差在 50 rpm 内完整积分，达到 200 rpm 停止积分。 */
PID_InitStructure.Optimization.VariableIntegralLow = 50.0f;
PID_InitStructure.Optimization.VariableIntegralHigh = 200.0f;

/* 示例 300 rpm 开始冻结积分。 */
PID_InitStructure.Optimization.IntegralSeparationThreshold = 300.0f;
PID_InitStructure.Optimization.SeparationMode = PID_INTEGRAL_SEPARATION_FREEZE;

/* 需要 D 项时再配置 Kd，微分滤波示例时间常数为 10 ms。 */
PID_InitStructure.Optimization.DerivativeOnMeasurement = true;
PID_InitStructure.Optimization.DerivativeFilterTimeS = 0.010f;

/* 前馈随计算调用传入，单位为 C620 原始给定。 */
PID_InitStructure.Optimization.FeedforwardEnabled = true;

/* 示例内部抗饱和采用条件积分，外部限流使用 5/s 回算增益。 */
PID_InitStructure.Optimization.AntiWindup = PID_ANTI_WINDUP_CONDITIONAL;
PID_InitStructure.Optimization.BackCalculationGain = 5.0f;
```

当前底盘的初始化结构体同样有 Optimization 成员。在 `Chassis_SpeedControl_StructInit()` 中配置后，会逐轮传给通用 PID。

## 功率控制接入约定

调用顺序为每轮计算电流请求、四轮集中分配功率、提交最终电流帧，然后把最终给定反馈给各轮 PID。

| 数据 | 含义 |
| --- | --- |
| Output | PID 本周期返回的请求输出，保持为请求值 |
| AppliedOutput | 外部模块回传的最终给定 |
| UnconstrainedOutput | 本周期计算的 P、I、D、前馈总请求 |
| OutputFeedbackPending | 本次计算是否仍允许接收一次最终输出反馈 |

PID_ApplyOutputFeedback() 使用 appliedOutput 与 Output 的差值修正积分，修正量用于下一周期。内部回算已处理的输出差不会被重复叠加。反馈值应为最终下发指令，通常取功率分配及整数化后的电流给定，和 PID 输出使用同一单位。

每次成功计算后至下一次计算前最多处理一次反馈。无效输入、超出 OutputLimit 的外部值或重复反馈返回 false。复位、目标死区清零后不可反馈。调用者应传入同一个控制周期的时间，不回传电流测量值。

BackCalculationGain=0 时，可记录 AppliedOutput，积分不做外部回算。成功提交 CAN 邮箱只能说明指令已提交，实际反馈仍需结合 CAN 发送结果和电调状态判断。发送失败时当前底盘进入停车并复位 PID。

底盘提供对应接口。

```c
float Chassis_SpeedControl_UpdateWithFeedforward(Chassis_SpeedControl_HandleTypeDef *handle,
                                                float targetRPM, float measuredRPM,
                                                float feedforward, float elapsedS);
bool Chassis_SpeedControl_ApplyOutputFeedback(Chassis_SpeedControl_HandleTypeDef *handle,
                                            float appliedCurrent, float elapsedS);
```

通用 PID_TrackOutput() 用于手动输出转入自动控制时预置积分，按实际给定减比例项反推，并同步反馈及微分历史。功率限制正常运行时使用 ApplyOutputFeedback 接口。

## 当前默认值与后续调参

当前默认值位于 `Chassis_SpeedControl_StructInit()`，Kp=8、Ki=10、Kd=0、CurrentLimit=10000、IntegralLimit=3000，优化参数为零，内部抗饱和为条件积分。

依次记录目标转速、反馈转速、电流请求及最终给定，每次启用一项观察。正的 BackCalculationGain 和各阈值、时间常数需结合实测确定。新增选项的软件检查不代表实际整车动态已经验证。

## 参考资料

- 湖南大学跃鹿战队的变速积分、微分先行、滤波和积分处理。[controller.c](/home/czy/E:/basic_framework/modules/algorithm/controller.c)
- USTC-RoboWalker 的积分分离、变速积分和前馈接口。[alg_pid.cpp](/home/czy/E:/robowalker_train/02_electrical_plus/02_damiao_mc02/03_usb_cdc/test_mc02_bsp/User_File/1_Middleware/Algorithm/PID/alg_pid.cpp)
- 吉林大学 TARS_Go 的自定义前馈与串级 PID。[pid.cpp](/home/czy/E:/UIML/tools/controller/pid.cpp)
- 本次实现按标准 C、实际采样时间和当前四轮接口组织，参数命名与参考库分别核对。详细方法与署名见 [底盘控制接口参数与调试指南.md](../Extern/Classic/底盘控制接口参数与调试指南.md)。
- 通用接口。[PID.h](PID.h)
- 通用实现。[PID.c](PID.c)
- 底盘接入。[Chassis_SpeedControl.c](../Extern/Classic/Chassis_SpeedControl.c)
- 网页使用。[键控网页使用指南.md](../trash_can/Test/Classic/底盘测试入口与调试指南.md)

---

## PID 接口速查表

## 通用 PID 函数

| 函数 | 参数意义 | 用途 |
| --- | --- | --- |
| `PID_StructInit(&PID_InitStructure)` | `PID_InitStructure`：`PID_InitTypeDef` 配置结构体 | 填零增益及默认限幅 |
| `PID_Init(&PID_Handle, &PID_InitStructure)` | `PID_Handle`：独立句柄；`PID_InitStructure`：PID 配置 | 校验并初始化，返回 `bool` |
| `PID_Reset(&handle)` | PID 句柄 | 清积分和算法历史，保留配置 |
| `PID_Calculate(&handle, target, feedback, elapsedS)` | 目标、反馈、周期秒数 | 无前馈计算，返回限幅输出 |
| `PID_CalculateWithFeedforward(&handle, target, feedback, ff, elapsedS)` | 目标、反馈、输出单位前馈、周期秒数 | 带前馈计算，返回限幅输出 |
| `PID_ApplyOutputFeedback(&handle, appliedOutput, elapsedS)` | 最终执行输出、周期秒数 | 外部限流后回算积分，返回 `bool`，每周期最多一次 |
| `PID_TrackOutput(&handle, target, feedback, output)` | 目标、反馈、外部给定 | 用外部给定预置积分，衔接手动/自动控制 |

## 底盘速度环函数

| 函数 | 参数意义 | 用途 |
| --- | --- | --- |
| `Chassis_SpeedControl_StructInit(&Chassis_SpeedControl_InitStructure)` | 速度环配置输出 | 当前默认 Kp=8、Ki=10、Kd=0，电流限幅 10000，积分限幅 3000 |
| `Chassis_SpeedControl_Init(&Chassis_SpeedControl_Handle, &Chassis_SpeedControl_InitStructure)` | 单轮句柄、速度环配置 | 初始化一个独立轮位 |
| `Chassis_SpeedControl_Reset(&handle)` | 单轮句柄 | 停车、换向或失联时清历史 |
| `Chassis_SpeedControl_Update(&handle, targetRPM, measuredRPM, elapsedS)` | 目标/反馈转子 rpm、周期秒数 | 计算 C620 电流给定 |
| `Chassis_SpeedControl_UpdateWithFeedforward(&handle, targetRPM, measuredRPM, ff, elapsedS)` | 目标/反馈 rpm、C620 前馈、周期秒数 | 带前馈计算轮速环 |
| `Chassis_SpeedControl_ApplyOutputFeedback(&handle, appliedCurrent, elapsedS)` | 最终电流给定、周期秒数 | 将下游限幅结果回传 PID |

## 优化配置字段

字段位于 `PID_InitTypeDef.Optimization` 或底盘配置的同名成员内。过滤时间单位为秒，积分阈值使用输入误差单位，当前底盘误差单位为 rpm。

| 字段 | 意义 | 启用条件 |
| --- | --- | --- |
| `FeedbackFilterTimeS` | 反馈低通时间常数 | 大于 0 |
| `DerivativeFilterTimeS` | D 项低通时间常数 | 大于 0 且 Kd 大于 0 |
| `OutputFilterTimeS` | 输出低通时间常数 | 大于 0 |
| `VariableIntegralLow` | 完整积分误差阈值 | 与 High 配对 |
| `VariableIntegralHigh` | 停止积分误差阈值 | 大于 Low；0 关闭 |
| `IntegralSeparationThreshold` | 积分分离阈值 | 大于 0 |
| `SeparationMode` | 大误差时冻结或清除积分 | FREEZE 或 CLEAR |
| `DerivativeOnMeasurement` | true 微分反馈，false 微分误差 | Kd 大于 0 时生效 |
| `FeedforwardEnabled` | 允许叠加外部前馈 | 使用 WithFeedforward 并提供 ff |
| `AntiWindup` | 内部抗饱和方式 | CONDITIONAL、NONE、BACK_CALCULATION |
| `BackCalculationGain` | 内外部回算增益，单位 1/s | 内部回算模式要求大于 0 |

## 当前状态

四轮各用一个速度 PI 实例。条件积分抗饱和已启用，滤波、变速积分、积分分离、微分、前馈和回算默认关闭。VOFA+ 数据接口见 [VOFA+ 调参指南](PID参数接口与调试指南.md)。

---

## VOFA+ 波形观察与 PID 调参指南

适用工程为 `/home/czy/D/RM2027_Foot_Soldier/RM2027_CBorad`，硬件为 C 板、M3508 与 C620。编写日期为 2026 年 12 月 9 日。

本文中的接线和参数来自当前工程，VOFA+ 的操作和协议来自文末官方资料。调参顺序、初始尝试值和波形布局是针对本工程提出的实验方案，需要结合实测修正。

## 1. 先弄清当前工程能做什么

| 项目 | 当前状态 |
| --- | --- |
| 四轮独立速度闭环 | 已接入，默认 Kp=8、Ki=10、Kd=0 |
| PID 计算周期 | 10 ms，积分和微分使用实际经过的秒数 |
| 电流给定上限 | 每轮 ±10000，积分项上限 ±3000 |
| 默认串口输出 | USART1，115200、8N1，文本诊断，约每 500 ms 一行 |
| JustFloat 波形 | 将 CLASSIC_VOFA_ENABLED 设为 1 后编译烧录，目标采样频率 100 Hz |
| VOFA+ 多通道波形 | 已接入 14 通道，默认观察右前轮 ID1 |
| 在 VOFA+ 上修改 Kp、Ki、Kd | 需要专门的参数接收和应用逻辑 |

**波形发送已接入主循环。开启波形输出并编译烧录后，可按第 5 节配置 VOFA+，在线参数接收与应用接口仍待实现。**

现在车辆处于机械维修阶段，可以先安装软件、确认串口权限、理解通道和参数。实际调整闭环需要恢复电机和 CAN 反馈；当前底盘程序要求四轮反馈在线。

相关代码可以从下面几个入口开始读。

- [PID 实现](PID.c) 和 [PID 接口](PID.h) 保存每个实例的 P、I、D 和输出。
- [底盘速度控制](../Extern/Classic/Chassis_SpeedControl.c) 设置默认参数、目标死区和换向复位。
- [四轮应用](../Extern/Classic/Chassis_Wheels.c) 生成目标转速、调用四个控制器并发送 CAN。
- [主循环与串口输出](../Core/Src/main.c) 调用接收、控制，并根据编译开关选择波形或文本输出。

## 2. 连接与软件配置

### 2.1 接线

沿用现有 Horco DAP 的 CDC 串口和 C 板四针串口接口。外壳丝印 UART2 对应本工程的 USART1。

| DAP 端 | C 板端 |
| --- | --- |
| TX | 四针接口第 1 针 RX，PB7 |
| RX | 四针接口第 2 针 TX，PA9 |
| GND | 四针接口第 3 针 GND |

第 4 针是 5V，供电方式按现有接线确定。首次排查可以先确认共地、TX/RX 交叉接线，以及板子已供电。

当前串口参数已由 CubeMX 工程配置好。使用本文的 115200 示例时，可直接使用下表参数。

| VOFA+ 设置 | 数值 |
| --- | --- |
| 通信方式 | 串口 |
| 端口 | 实际枚举的 Horco CDC，例如 `/dev/ttyACM0` |
| 波特率 | 115200 |
| 数据位 | 8 |
| 校验 | None |
| 停止位 | 1 |
| 流控 | None |
| 波形解析协议 | JustFloat |
| 原文本模式或十六进制查看 | RawData |

在 VOFA+ 打开串口前，关闭网页的串口连接和 `pio device monitor`。同一 CDC 端口的接收数据应由当前使用的上位机独占。

### 2.2 Linux 权限排查

先确认设备名和权限。

```bash
ls -l /dev/ttyACM*
id -nG
```

如果再次出现权限不足，可沿用之前的临时授权方法，将下面设备名换成实际端口。

```bash
sudo setfacl -m "u:$(id -un):rw" /dev/ttyACM0
```

设备重新插拔后，应重新确认设备名和权限。串口被其他软件占用时，先关闭占用程序再连接。

### 2.3 现在就能做的串口检查

1. 打开 VOFA+，选择串口及上述参数。
2. 编译烧录当前工程，协议选择 JustFloat，然后打开串口。
3. 应出现 14 个通道，先看通道 0 的时间和通道 13 的采样序号持续增加。
4. 板子单独供电也可以先验证波形收发。若电调供电和 CAN 接线尚未恢复，通道 11 的底盘在线位可能不完整，速度目标和输出为零。

`ET08 online=... targetRPM=[...]` 是原文本模式的状态日志。JustFloat 需要二进制浮点帧，FireWater 需要符合其格式的数值行。绘制波形前应先匹配发送格式与协议引擎。[S1][S2][S3]

## 3. 用哪个协议、观察哪些量

### 3.1 本文采用 JustFloat、100 Hz

JustFloat 将多个小端 32 位浮点数连续发送，再添加四字节帧尾。STM32F407 当前工程可以用 `float` 数组形成载荷。[S2]

```text
float 通道 0 | float 通道 1 | ... | float 通道 13 | 00 00 80 7F
```

当前发送 14 个通道，每帧 14 × 4 + 4 = 60 字节。100 Hz 对应约 6000 字节/秒。

115200、8N1 每个字节在线路上占 10 bit，理论容量为 11520 字节/秒。示例流量约占 52%，一帧线路发送时间约 5.21 ms，计算中尚未计入其他输出。接入时让 USART1 TX 由波形函数独占，原状态文本输出切换为波形通道中的状态量。

这是 100 Hz 的观测，不代表提高了闭环计算频率。当前闭环本来就是 10 ms 一次。若实际发送间隔不稳定，应先排查循环耗时和链路，波形中的时间通道可用于检查采样间隔。

### 3.2 通道表

先观察右前轮 ID1。四轮序号按右前、左前、左后、右后排列，代码下标为 0、1、2、3。

| 通道 | 建议名称 | 数据及单位 |
| --- | --- | --- |
| 0 | time_s | 板端采样时间，s |
| 1 | target_rpm | 选中电机的目标转子转速，rpm |
| 2 | actual_rpm | CAN 反馈的实际转子转速，rpm |
| 3 | error_rpm | 目标减实际转速，rpm |
| 4 | P_out | 比例项，C620 原始电流给定单位 |
| 5 | I_out | 积分项，已经包含 Ki |
| 6 | D_out | 微分项，已经包含 Kd |
| 7 | pid_request | PID 输出，经内部限幅后的电流请求 |
| 8 | can_command | 最近成功提交到 CAN 邮箱的电流给定 |
| 9 | current_feedback | C620 返回的电流原始值 |
| 10 | source | 0 空闲、1 遥控、2 键盘、3 单轮固定电流测试 |
| 11 | can_online | CAN 在线位图，15 表示四轮在线，31 表示四轮和 ID5 在线 |
| 12 | stopping | 1 表示正在执行停车流程 |
| 13 | sample_no | 采样帧序号，用于观察连续性 |

当前速度环反馈是减速器前的转子 rpm。计算轮子输出轴 rpm 时，再除以 `268/17`。

`pid_request`、`can_command` 和 `current_feedback` 分别反映计算请求、CAN 提交值和电调测量值。CAN 邮箱提交完成后，仍需结合原状态中的 TxOK 和实际反馈确认发送结果。

## 4. 已接入的波形发送代码

当前实现复用 USART1，使用主循环轮询 TXE 逐字节发送。代码位于 `Extern/Classic/Chassis_Wheels.c` 中，以便读取文件内的 `speedControllers`。发送过程中保持缓冲区内容固定，下一帧在上一帧发送完毕后再生成。

下面代码已加入源码，对应本文件第 3 节的 14 通道表，可用于阅读和移植。

### 4.1 Chassis_Wheels.c 的实现

```c
#include <string.h>

#define VOFA_CHANNEL_COUNT 14U
#define VOFA_SAMPLE_MS     10U
#define VOFA_MOTOR_INDEX    0U  /* 0 右前，1 左前，2 左后，3 右后。 */

_Static_assert(sizeof(float) == 4U, "JustFloat requires 32-bit float");
_Static_assert(VOFA_MOTOR_INDEX < 4U, "Invalid wheel index");

/**
  * @brief  在主循环中发送所选轮位的 JustFloat 波形。
  * @note   USART1 TX 由本函数负责，采样间隔为 10 ms。
  */
void Classic_VofaPoll(void)
{
  static uint8_t frame[VOFA_CHANNEL_COUNT * sizeof(float) + 4U];
  static size_t position = sizeof(frame);
  static uint32_t lastSampleTick;
  static uint32_t sampleNumber;

  if (testCAN == NULL)
  {
    return;
  }

  if (position < sizeof(frame))
  {
    if ((USART1->SR & USART_SR_TXE) != 0U)
    {
      USART1->DR = frame[position++];
    }
    return;
  }

  uint32_t now = HAL_GetTick();
  if (now - lastSampleTick < VOFA_SAMPLE_MS)
  {
    return;
  }
  lastSampleTick = now;

  const unsigned index = VOFA_MOTOR_INDEX;
  float channel[VOFA_CHANNEL_COUNT];
  uint32_t mask = __get_PRIMASK();
  __disable_irq();
  channel[0] = (float)now * 0.001f;
  channel[1] = classic_status.TargetRPM[index];
  channel[2] = classic_status.Feedback[index].RotorRPM;
  channel[3] = channel[1] - channel[2];
  channel[4] = speedControllers[index].PID.Proportional;
  channel[5] = speedControllers[index].PID.Integral;
  channel[6] = speedControllers[index].PID.Derivative;
  channel[7] = speedControllers[index].PID.Output;
  channel[8] = classic_status.QueuedCurrent[index];
  channel[9] = classic_status.Feedback[index].CurrentRaw;
  channel[10] = (float)classic_status.Source;
  channel[11] = (float)classic_status.OnlineMask;
  channel[12] = (float)classic_status.Stopping;
  channel[13] = (float)sampleNumber++;
  __set_PRIMASK(mask);

  memcpy(frame, channel, sizeof(channel));
  const uint8_t tail[4] = {0x00U, 0x00U, 0x80U, 0x7FU};
  memcpy(frame + sizeof(channel), tail, sizeof(tail));
  position = 0U;
}
```

低通滤波开启后，`error_rpm` 仍表示原始目标与原始反馈的差；PID 内部 P 项会使用滤波后的反馈。分析滤波效果时，要结合 `PID.FilteredFeedback`，可将它临时替换到一个不使用的通道。

帧序号以 float 发送，精确表达整数的范围有限。长时间记录可重新开始采集；100 Hz 下连续运行约 46 小时后，float 帧序号不能逐个整数精确表示。

### 4.2 声明和主循环调用

`Extern/Classic/Chassis_Wheels.h` 中已有声明。

```c
void Classic_VofaPoll(void);
```

`Applacation/Classic/Classic_App.c` 根据 `CLASSIC_VOFA_ENABLED` 选择波形或文本输出。开关定义在 `Extern/Classic/Chassis_Wheels.h`，默认值为 0。

```c
#ifndef CLASSIC_VOFA_ENABLED
#define CLASSIC_VOFA_ENABLED 0U  /* 底盘测试输出文本诊断。1 输出 JustFloat 波形。 */
#endif
```

改为 0 后重新编译烧录，运行 `PollSerialDiagnostics()`，可恢复网页中的文本状态、单轮测试记录。改为 1 后重新编译烧录，运行 `Classic_VofaPoll()`。代码通过条件编译保证每次只选择一个 USART1 TX 发送器。

这里的遥控接收仍由 USART3 运行。USART1 的键控接收仍由 `PollKeyboard()` 处理，波形发送使用 TX，不会主动修改已有 RX 配置。

### 4.3 想先用 FireWater 理解格式

FireWater 接受带前缀、逗号分隔数值和换行的文本，例如下面这行可以表达三个采样值。[S3]

```text
pid:300.000000,280.000000,20.000000\n
```

这里的 `\n` 表示实际换行字符。固件用 `"pid:%f,%f,%f\n"` 格式化时会生成换行。当前 PlatformIO 使用的 C 库打印浮点数可能需要额外链接选项，而 JustFloat 可直接发送内存中的 float 数组，因此本文的接入代码采用 JustFloat。

## 5. 在 VOFA+ 中把图画出来

按第 4.2 节将 `CLASSIC_VOFA_ENABLED` 设为 1 并重新编译烧录后，按以下步骤配置 VOFA+。界面按官方文档描述，具体布局随安装版本可能有所不同。[S1][S4][S5]

1. 关闭占用串口的网页和串口监视器，启动 VOFA+。
2. 选择实际的 CDC 端口，设置 115200、8N1，并选择 JustFloat。
3. 打开串口，数据栏应出现 14 个通道。可按照第 3 节给通道重命名。
4. 从控件栏拖入波形图，右键打开 Y 轴绑定，勾选要显示的通道。
5. X 轴选择时间 T，缓冲控制区 Δt 设置为 **10 ms**；若输入框显示秒单位，则填 **0.010**。核对实际输入框的单位。
6. 点击 Auto 调整纵轴范围，将时间滚动位置移到最右侧查看最新数据。
7. 先显示最近约 2～5 秒，观察稳定后再拉长窗口。

建议添加四个图，每个图只放单位相同或便于直接比较的量。

| 图 | 绑定通道 | 用途 |
| --- | --- | --- |
| 速度图 | 1、2 | 目标转速与实际转速 |
| 误差图 | 3 | 起步、稳态和扰动后的误差 |
| 控制输出图 | 4、5、6、7、8 | 分别看 P/I/D、内部输出和 CAN 给定 |
| 状态图 | 10、11、12 | 判断失去控制来源、CAN 离线及停车状态 |

电流反馈通道 9 可以单独画图，或与通道 8 比较。速度和电流混在一个纵轴时，小幅误差容易被大数值电流覆盖。

VOFA+ 的时间轴按配置的采样间隔换算。观察通道 0 和通道 13，确认时间递增与序号连续；若采样间隔明显偏离 10 ms，应先处理发送或主循环调度。游标和测量操作可用于读取时间差及峰值。[S4]

**观察波形期间，用 ET08 给运动请求。** 打开 VOFA+ 后，网页已经释放同一个 CDC 端口。用遥控器保持一个稳定目标，再观察响应，比快速反复拨杆更适合比较 PID 参数。

## 6. Kp、Ki、Kd 分别控制什么

本工程的基础计算采用下面的形式。积分项已经包含 Ki，程序每次调用传入实际 `elapsedS`。

```text
e = target_rpm - actual_rpm
P = Kp × e
I = I + Ki × e × elapsedS
D = Kd × (e - previous_e) / elapsedS
output = 对 P + I + D 进行抗饱和处理和输出限幅
```

当启用微分先行、滤波或前馈时，实际处理顺序见 [PID 调用指南](PID参数接口与调试指南.md)。

| 参数 | 增大时通常带来的变化 | 波形观察重点 |
| --- | --- | --- |
| Kp | 相同转速误差下输出更大，响应可能更快 | 上升速度、超调、振荡、电流是否饱和 |
| Ki | 持续误差使积分建立得更快 | 稳态误差是否减小，过冲和回落是否变慢 |
| Kd | 对快速变化增加阻尼，效果受噪声和滤波影响 | 超调变化、D 项尖峰、输出抖动 |
| CurrentLimit | 限制最终电流请求的绝对值 | `pid_request`、`can_command` 的平顶 |
| IntegralLimit | 限制积分项能够贡献的电流 | `I_out` 是否长期贴住 ±3000 |

这些变化依赖被控对象，参数需要通过同一工况的曲线对照确定。PI 的离散公式、参数单位和限幅行为以本工程代码为准。条件积分和回算处理执行器饱和的基本思路可参考 [S6]。

## 7. 当前怎样修改参数才会生效

### 7.1 通过源码修改并重新烧录

当前可直接使用的方式是修改 `Chassis_SpeedControl_StructInit()`，重新编译和烧录。

```c
*init = (Chassis_SpeedControl_InitTypeDef){
  .Kp = 8.0f,
  .Ki = 10.0f,
  .CurrentLimit = 10000.0f,
  .IntegralLimit = 3000.0f,
  .TargetDeadbandRPM = 1.0f,
  .Kd = 0.0f,
  .Optimization = {
    .AntiWindup = PID_ANTI_WINDUP_CONDITIONAL
  }
};
```

上面是当前初值。调参实验时可按第 8 节更改 Kp 和 Ki。

当前四轮初始化都调用同一组默认参数，因此这样改会影响四轮。需要单独研究某个轮位时，在四轮初始化循环中为该轮设置单独的 `speedInit`，并在每轮开始时重新填默认值，避免上一个轮位的覆盖值带到下一轮。

参数会被复制进控制器。修改已初始化之后的临时 `speedInit`，不会自动改变控制器中的参数。底盘句柄还有 `Init` 与内嵌 `PID.Init` 两份配置，重新调用 `Chassis_SpeedControl_Init()` 可以同时同步它们并复位历史。修改运行中的参数应在停车状态下由控制主循环完成。

### 7.2 VOFA+ 的参数控件如何使用

VOFA+ 可以把数值控件与发送命令绑定，例如字符串命令中的 `%f` 会用控件参数替换。但 C 板需要收到完整命令、解析、校验并应用，整个链路才成立。[S5]

**当前固件的 USART1 RX 使用单字节键控协议，尚未接入 PID 文本命令。** `KI=10` 中的字符 `1` 可能触发现有单轮测试命令。接入专门的参数协议前，请通过源码和重新烧录调参。

后续在线调参接口可以约定完整的一行表示轮位及三个增益，例如 `PID 1 8.0 10.0 0.0` 加换行。实现时应完成以下环节。

1. 串口接收器按完整帧或完整行识别命令，统一分发键控与参数命令。
2. 校验轮位、字段数量、数值范围和有限性。
3. 在主循环确认空闲、停车过程已结束、最终给定为零后应用新配置。
4. 调用对应轮位的 `Chassis_SpeedControl_Init()` 同步配置并复位状态。
5. 用约定的数据帧回传实际生效值，避免向 JustFloat 采样流随意插入文本。

本节描述接口接入要求，在线参数命令本身尚待实现。

## 8. 一次可以复现的调参流程

### 8.1 恢复机械后先确定实验条件

- 首轮保持此前的悬空、未安装云台条件，记录轮子是否装好和供电电压。
- 观察 `source`、`can_online`、`stopping`，确认实际进入速度闭环。
- 先检查目标和反馈的符号，正目标下正常转动时，所选电机的反馈也应为正。
- 选中一轮记录波形，之后依次核对另外三轮。
- 四轮相同目标下的机械阻力、接线方向或反馈差异，应先记录并检查。

单轮固定电流按钮的 `source=3` 绕过速度 PID。观察该模式可以研究起转给定，但 PID 调参时使用 `source=1` 或 `source=2` 的速度闭环。

### 8.2 固定目标和重复动作

选一个能稳定起转、且输出没有长期饱和的目标。作为悬空初次尝试，可把键控平移目标设置为 0.20 m/s，对当前几何约对应每轮 280 rpm；该数值是实验建议值，当前源码的平移设置为 1.00 m/s。

首次记录可以做以下动作。

```text
静止记录 1～2 s → 固定低速保持 2～3 s → 回中停车 → 等待完全停止
```

选好一组参数后，重复相同动作至少三次。后续可以用两个同方向的非零目标做阶跃，例如约 300 rpm 到 600 rpm，再返回 300 rpm。使用手动摇杆时同时记录目标曲线，只有目标稳定的片段适合比较误差和振荡。

当前目标接近零、换向、控制来源切换和停车会复位控制器。回中后的零电流停车包含机械惯性和滑行过程，因此同方向的非零阶跃更适合观察控制器的减速跟踪。

### 8.3 先调 P

1. 记录当前 `8 / 10 / 0` 的波形作为基线。
2. 做独立 P 实验时，将 Ki、Kd 设为 0。可从当前 Kp 的一半，即 4.0，开始观察。
3. 目标和载荷固定，每轮只调整 Kp。例如按 10%～20% 的幅度逐步增加。
4. 记录上升速度、峰值、振荡和输出限幅情况。
5. 若振荡增强或明显过冲，退回上一组稳定值再比较。

P 控制存在稳态误差是可能的。低速时如果纯 P 输出不足以克服起转阻力，应同时查看目标、误差和给定值，确认实验目标是否合适。

### 8.4 再调 I

1. 固定选好的 Kp，Kd 保持 0。
2. Ki 可从当前值的较小部分开始尝试，例如 2.0，再逐步比较 4.0、6.0。这里的数值用于举例，最终以曲线为准。
3. 保持目标足够长，观察 `I_out` 如何建立，以及稳态误差是否减小。
4. 若达到目标后持续超调、回落很慢，降低 Ki，并检查是否发生输出饱和。
5. 若积分长期贴住上限仍有明显误差，先判断输出能力、目标和机械负载，再决定积分上限。

### 8.5 根据波形决定是否加入 D

先评价 PI 的结果。需要进一步抑制超调时，再尝试小的 Kd，并同时观察反馈噪声。

本工程已有微分先行和微分滤波接口。例如下面配置表达了一个待验证的尝试方向。

```c
init->Kd = init->Kp * 0.005f;  /* 示例 Td=5 ms，Kd/Kp 的单位为秒。 */
init->Optimization.DerivativeOnMeasurement = true;
init->Optimization.DerivativeFilterTimeS = 0.010f;
```

若 D 项和电流出现尖峰、速度又没有改善，先回到原有 PI，对比后再决定滤波与 D 的组合。

## 9. 从波形判断“速度被限住”

| 观察结果 | 优先核对的内容 |
| --- | --- |
| 目标和实际都稳定在较低速度 | 目标速度设置、摇杆行程和解算结果 |
| 目标较高，实际偏低，CAN 给定长期 ±10000 | 输出限幅和负载；同时检查供电、传动和电调状态 |
| 目标较高，实际偏低，给定未到限幅，积分还在增长 | 积分建立速度和保持目标的时间 |
| I 项贴住 ±3000，仍有持续误差 | 积分上限、P 项输出和实际负载 |
| 目标突然归零，source=0 或 stopping=1 | 先排查控制权、输入超时及停车条件 |
| can_online 的低四位不全为 1 | 电机反馈时效、CAN 接线及对应电调 |
| 目标平稳，实际和电流周期性摆动 | 闭环振荡、测量噪声或机械周期性阻力 |
| CAN 给定正常，实际几乎不动 | 反馈对应关系、电机起转、供电及机械连接 |

速度接近目标后，P 项随误差减小，稳定时由剩余 P 项和 I 项提供所需给定。判断输出是否受限时，应同时观察速度误差和给定平顶。

### 可以记录的指标

- 上升时间，目标阶跃后实际速度从该阶跃幅度的 10% 到 90% 所用时间；达不到阈值时记录为未达到。
- 超调量，正向阶跃可用 `(实际峰值 - 新目标) / 阶跃幅度 × 100%`。
- 调节时间，实际速度进入约定误差带并持续保持的时间。
- 稳态误差，取最后一段稳定片段的误差均值，并同时记录波动范围。
- 饱和持续时间，给定贴近上限的连续时长。

误差带可以先约定为阶跃幅度的 ±5% 或 ±20 rpm 中的较大值，作为本轮实验的统一比较标准。它是建议的记录口径，最终性能指标应结合整车需求确定。

## 10. 六类优化怎样结合波形逐项试

| 优化 | 适合先观察的现象 | 初次实验方法 |
| --- | --- | --- |
| 反馈滤波 | 目标固定时反馈有高频抖动 | 尝试 0.005～0.010 s 时间常数，对比误差噪声与响应延迟 |
| 变速积分 | 大误差阶段积分增长较多 | 按实测误差设置 Low/High，再观察接近目标时积分是否充分 |
| 积分分离 | 大幅阶跃后积分造成长时间回落 | 先用 FREEZE，记录超调和进入小误差区后的恢复 |
| 微分先行与微分滤波 | 需要抑制超调，或目标变化引起 D 尖峰 | 配合小 Kd 单独测试，看 D 项和速度改善 |
| 前馈 | 不同稳定目标对应的维持电流有可重复关系 | 先采集转速与稳态给定，再辨识关系并比较误差 |
| 回算抗饱和 | 输出受限后积分恢复慢，或后续功率分配削减给定 | 对比 PID 请求与最终给定，观察积分回落 |

当前默认已经采用条件积分抗饱和。优化实验每次只改变一种处理方式，并保留可回退的参数记录。滤波也会引入延迟，观察波形变平滑的同时要比较上升和调节时间。

输出滤波属于滤波选项之一，适合另做对照。若它使加速和减速明显迟缓，需要重新权衡时间常数。各字段、阈值边界和回算单位见 [PID 调用指南](PID参数接口与调试指南.md)。

战队源码出处和相应代码段见 [PID 优化方法与战队源码参考](../Extern/Classic/底盘控制接口参数与调试指南.md)，其中包括跃鹿、RoboWalker、TARS_Go 等资料。

## 11. 常见问题与记录模板

| 现象 | 检查步骤 |
| --- | --- |
| 串口打不开 | 确认端口、权限，关闭网页和其他串口监视器 |
| RawData 有状态文本，JustFloat 没有曲线 | 核对 CLASSIC_VOFA_ENABLED 是否为 1，以及当前板上固件是否重新烧录 |
| JustFloat 接收区出现乱码 | 以十六进制查看二进制字节，并检查 00 00 80 7F 帧尾 [S2] |
| 有通道但图为空 | 在波形图右键绑定 Y 轴，点 Auto，移到最新数据位置 [S1][S4] |
| 时间刻度明显不对 | 核对 Δt 单位和真实采样间隔 |
| 波形出现长空白或阶梯 | 查看时间、序号及控制周期，检查发送是否赶不上采样 |
| 只看到零目标和零输出 | 查看 source、stopping、CAN 在线位，以及遥控状态 |
| 波形看起来正常，改 Kp 无效果 | 核对烧录产物、修改位置，以及参数是否复制到了运行实例 |
| 低速正常，快速拨杆后停止 | 先观察输入、控制来源和停车状态，再分析 PID 波形 |

每一组实验记录下面这些信息，截图时带上目标、实际转速、P/I 项、输出和状态。

```text
日期 / 操作人
固件版本 / 编译时间
轮位与电调 ID
悬空或落地 / 云台安装状态 / 供电电压
目标动作与实际目标转速
Kp / Ki / Kd
CurrentLimit / IntegralLimit
各优化开关和参数
实际采样间隔
上升时间 / 超调 / 调节时间 / 稳态误差 / 饱和持续时间
截图或数据文件名
本次结论与下一步只改哪一个参数
```

悬空参数用于当前条件下的比较。恢复落地、安装云台或改变载荷后，应重复相同动作确认结果，并另存对应参数记录。

## 12. 资料来源

以下网页已按编写日期核对。英文页面中的具体软件参数不能直接当作本工程 PID 的配置值。

**[S1] VOFA+ 官方快速开始**，串口调试、协议引擎及波形绑定。

```text
https://vofa.plus/docs/learning/start/quick_start/
```

**[S2] VOFA+ 官方 JustFloat 协议**，小端浮点数组及帧尾。

```text
https://www.vofa.plus/docs/learning/dataengines/justfloat/
```

**[S3] VOFA+ 官方 FireWater 协议**，带换行的数值文本格式。

```text
https://www.vofa.plus/docs/learning/dataengines/firewater/
```

**[S4] VOFA+ 官方波形图说明**，Δt、坐标绑定、游标及测量。

```text
https://vofa.plus/docs/learning/widgets/wave/
```

**[S5] VOFA+ 官方数据、命令、参数说明**，通道命名及控件参数替换。

```text
https://www.vofa.plus/docs/learning/start/data_cmd_parameter/
```

**[S6] MathWorks 官方抗积分饱和示例**，条件积分、回算和跟踪的概念。

```text
https://www.mathworks.com/help/simulink/slref/anti-windup-control-using-a-pid-controller.html
```
