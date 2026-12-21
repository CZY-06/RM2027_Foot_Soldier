# 云台 Yaw 与颈部俯仰执行接口及调参说明

本目录封装下板 Yaw、上板颈部升降、俯仰水平随动和手动控制。应用或测试入口负责输入、CAN 帧分发和遥测，执行模块维护机构状态、目标与电机命令。

| 文件 | 内容 |
| --- | --- |
| `Yaw_Axis.c/.h` | 下板 Yaw 相对角外环、MIT 速度控制、反馈与接管 |
| `Neck_Pitch_Control.c/.h` | 上板颈部行程 PI、到位 MIT 位置保持、俯仰水平随动与手动控制、参数与故障状态 |
| `Fold_Sequence.c/.h` | 下板折叠前协调，处理俯仰水平、Yaw 回正、折叠许可、取消和超时 |
| `Gimbal_Attitude.c/.h` | 独立上板 BMI088 采样实例与 CAN1 姿态快照发布 |

## 颈部与俯仰执行模块

2026 年 12 月 20 日从 `trash_can/Test/Gimbal/Fold_Angle_Test.c` 提取执行逻辑。`Neck_Pitch_Control` 使用上板 CAN2，颈部设备/反馈为 1/1，俯仰为 2/2。`Applacation/Gimbal/Upper_Gimbal.c` 将 CAN1 升降命令交给执行模块并回传遥测。

### 接口速查表

| 接口 | 参数、返回值与用途 |
| --- | --- |
| `NeckPitch_StructInit(config)` | 填写 `NeckPitch_InitTypeDef` 默认参数，调用者随后覆盖本次配置 |
| `NeckPitch_Init(motorBus, config)` | 传入已完成外设基础初始化的上板 CAN2 和配置，成功返回 `HAL_OK`，参数、过滤器或 CAN 启动失败返回 `HAL_ERROR`。初始化双轴与 PI，配置过滤器并启动反馈通知 |
| `NeckPitch_SetAction(action)` | 动作为 `NECK_PITCH_STOP/FOLD/RAISE`，每次有效调用刷新命令时间戳。调用者持续转交有效输入，200 ms 无更新触发链路故障 |
| `NeckPitch_SetPitchIntent(enabled, pitchPermille)` | 提交本周期俯仰输入许可和 −1000～1000 的杆量，接口将越界杆量截到该范围。禁用时停止目标积分并保留当前目标 |
| `NeckPitch_PermitFold()` | 接收下板独立折叠许可，仅在本次预动作中有效，许可有效时间为 100 ms，动作心跳由 `SetAction` 刷新 |
| `NeckPitch_ParseFeedback(can, header, data)` | 板级 FIFO0 回调传入 CAN2 句柄、帧头和 8 字节存储区，解析参数与双轴反馈 |
| `NeckPitch_Poll()` | 由唯一控制入口持续调用，执行状态检查和电机排程 |
| `NeckPitch_ReadStatus(out)` | 复制 `NeckPitch_StatusTypeDef` 快照，成功返回 `true`，空指针或未初始化返回 `false`，快照供遥测格式化使用 |
| `NeckPitch_UpperRaised()` | 升起过渡要求双轴到位与俯仰水平，进入手动阶段后检查颈部到位、俯仰在允许范围内、双轴反馈新鲜且使能、动作链路有效 |
| `NeckPitch_FeedbackMask()` | 返回双轴在线位图，位 0 为颈部，位 1 为俯仰 |

现有 `FoldAngle_InitTypeDef` 是执行配置的类型别名，`FoldAngle_StructInit/Init/Poll` 继续供原测试固件入口调用。该适配层负责 CAN1、UART1 和电机反馈分发，执行算法通过本目录接口调用。

```c
NeckPitch_InitTypeDef config;
NeckPitch_StructInit(&config);
config.NeckHoldKp = 30.0f;
config.NeckHoldKd = 3.0f;
if (NeckPitch_Init(&hcan2, &config) != HAL_OK) Error_Handler();

/* 有效输入到达后刷新动作，板级回调分发 CAN2 反馈。 */
NeckPitch_SetAction(NECK_PITCH_RAISE);
NeckPitch_Poll();
```

### 行程、到位与换目标

行程使用角度外环 PI，将位置误差换算为目标速度。升起限速为 0.90 rad/s，折叠限速为 0.48 rad/s，MIT Kp=0、Kd=5，速度比例转矩前馈幅值分别受 2.50/3.50 N·m 与 TMAX 限制。

进入 0.05 rad 到位窗口时记录到位并清除 PI 历史。后续颈部指令采用固定目标位置，MIT Kp=30、Kd=3、速度给定为零、转矩前馈为零。位置误差由驱动器位置环纠正，`CommandRadps` 在保持给定提交时归零。到位记录持续有效至新目标、停止或故障。

运行中切换升起/折叠时清除到位与积分状态，重新进入行程 PI。保持误差超过 0.45 rad、超过两端恢复余量 0.30 rad、持续超速、反馈失效或命令链路中断时进入故障。STOP 清除故障锁存。

行程中俯仰随颈部实测角在两组水平标定之间插值，使用既有机械让位和目标变化率限制。当前 ControlTask 每 1 ms 调用，每个时隙最多提交一轴，两轴交替，正常无 CAN 等待时每轴约 2 ms。PI 与目标限速使用实际间隔。

### 升起后的俯仰手动控制

2026 年 12 月 20 日接入同事的手动俯仰逻辑。双轴升起与水平随动完成后，冻结该时刻的水平基准。杆量按 `PitchInputDirection × pitchPermille / 1000 × PitchRateRadps × dt` 积分得到目标偏置，偏置限制在 `±PitchOffsetLimitRad` 内，默认 ±0.35 rad。满杆目标变化率为 1.35 rad/s，MIT 仍使用位置保持 Kp=100、Kd=5。

松杆或撤销手动许可后停止积分，保持已经给出的目标。颈部在到位窗口内的小幅反馈扰动沿用冻结基准。进入手动阶段后，水平随动进展检查改由操作范围判断配合原有反馈、使能、颈部保持和故障检查，俯仰合法偏置可继续报告 `Raised=true`。反馈位置超过偏置范围加到位公差时，升起资格撤销。

每次手动积分时间至多取 50 ms，邮箱忙时保留上次偏置与指令，只有成功入队后提交新的目标和积分时间。切换升起/折叠、STOP 或故障时清除手动阶段与偏置。启用 `RequireFoldPermit` 后，升起转折叠进入俯仰归水平和许可等待，取得许可后执行颈部折叠。

联调输入沿用 CAN1 `0x100` 的 `Enabled/PitchEnabled/PitchPermille/Fold` 字段。`UpperGimbal_Poll()` 先分发本轮板间命令，调用 `UpperTransport_PreparePitch()` 核对命令新鲜度、升起请求和双轴实际状态，再提交输入并轮询执行模块。板间控制帧超时为 100 ms，此时停止手动积分并保持目标。动作链路超时或 STOP 则按双轴停机处理。

直接调用执行模块时，由调用者每轮填写授权状态。

```c
NeckPitch_SetPitchIntent(pitchAllowed, pitchAllowed ? pitchPermille : 0);
NeckPitch_Poll();
```

### 参数与调整依据

| 参数 | 默认值 | 调整场景 |
| --- | --- | --- |
| `FoldRad` / `RaisedRad` | −1.064508 / −2.040 rad | 改变颈部两端目标，先核对当前机构实测姿态和让位间隙 |
| `Kp` / `Ki` | 1.50 /s、0.30 /s² | 调整行程位置跟随。过冲、回拉或积分积累需结合速度与转矩波形判断 |
| `IntegralLimit` | 0.06 rad/s | 限制行程积分对速度的贡献 |
| `VelocityLimit` | 0.90 rad/s | 升起速度上限，折叠再受 `FOLD_SPEED_LIMIT_RADPS=0.48` 限制 |
| `MotorKd` | 5 | 行程 MIT 速度反馈增益，范围 (0, 5] |
| `NeckHoldKp` | 30 | 到位保持的位置刚度，范围 [0, 500]，支撑偏软或保持振荡时结合负载调整 |
| `NeckHoldKd` | 3 | 到位保持速度阻尼，范围 (0, 5]，结合回摆、响应和温升调整 |
| `PitchOffsetLimitRad` | 0.35 rad | 手动俯仰相对冻结水平基准的偏置上限。变更前测量机构间隙和实际角度 |
| `PitchRateRadps` | 1.35 rad/s | 满杆目标变化率。操作过快时降低，同时检查 MIT 跟随和线束余量 |
| `PitchInputDirection` | +1 | 输入正方向，合法值为 +1、−1，结合实际抬头/低头方向核对 |
| `RequireFoldPermit` | `gimbal-prefold` 上板配置启用 | 从升起切到折叠时，先保持颈部并等俯仰水平与下板许可 |
| `PositionTolerance` | 0.05 rad | 首次到位的角度窗口 |
| `UPPER_PITCH_HORIZONTAL_RAD` | −3.756 rad | 升起状态下俯仰水平参考 |
| `UPPER_PITCH_FOLD_HORIZONTAL_RAD` | −2.780385 rad | 折叠状态下俯仰水平参考 |
| `UPPER_PITCH_HOLD_KP/KD` | 100 / 5 | 俯仰水平随动的位置刚度和速度阻尼 |
| `HOLD_RECOVERY_MAX_RAD` | 0.45 rad | 保持偏差超限阈值 |
| `HOLD_RANGE_MARGIN_RAD` | 0.30 rad | 保持阶段两端的恢复余量 |
| `ACTUAL_SPEED_LIMIT_RADPS` | 1.50 rad/s | 实测速度阈值，行程持续 100 ms、保持持续 120 ms 后判超速 |

默认配置、行程与保持保护阈值位于 `Neck_Pitch_Control.c`。双轴地址、四个姿态标定点和俯仰 MIT 参数位于 `.h`。`trash_can/Test/Gimbal/Upper_Board/Upper_Motor_Config.h` 引用本模块的双轴常量，并维护摩擦轮地址。

### 状态与验证

快照的 `Phase/Flags/FaultReason` 对应现有 FOLD 状态、条件位和首次故障原因。`MeasuredRad/TargetRad/CommandRadps` 为颈部实测位置、固定目标和软件速度给定，`ActualRadps/ActualTorqueNm/PeakTorqueNm` 为反馈速度、转矩和峰值。`ReceivedFrames/LastCANID/LastData0/LastData1/CANError` 用于 CAN2 接收诊断。

`PitchOperating` 表示进入升起后的手动保持阶段，`PitchIntentEnabled` 表示本周期手动许可。`PitchMeasuredRad/PitchTargetRad/PitchBaseRad/PitchOffsetRad` 分别为实际俯仰角、最近提交目标、冻结基准和偏置，单位 rad。调用 `NeckPitch_ReadStatus()` 或调试器可读取这些字段，下板 CAN1 详细俯仰遥测待后续协议项接入。

`PreFoldPending` 表示颈部保持升起等待许可，`PreFoldPitchReady` 表示本阶段俯仰已回水平。状态 `Flags` 位 7 与 `PreFoldPitchReady` 同义，通过现有 CAN1 `0x113` 状态帧发送，位 6 为颈部到位。

`bash trash_can/Test/Gimbal/Fold_Angle/run_host_tests.sh` 验证执行模块、原测试适配入口、完整上板命令链路和下板遥测解码。前三种入口分别以正反输入方向运行，覆盖手动范围、变化率、松杆保持、冻结基准、升起资格、CAN 忙和控制帧过期。到位 MIT 编码、积分清零、换目标、持续超速、STOP、失联、机械让位与随动进展保护也纳入回归。

实物测试使用 `./flash --profile gimbal-angle`，遥控桥接使用 `remote`，航向组合使用 `integrated`。烧录前用同名 `./flash check --profile ...` 构建并打包。实测步骤见 [云台测试指南](../../trash_can/Test/Gimbal/云台测试入口与接口调试指南.md#颈部折叠角度环与下巴随动测试)。本轮 MIT 保持效果、机械支撑和温升待现场验证。

## Yaw 相对角执行模块

本目录的 `Yaw_Axis.c/.h` 封装下板 CAN2 上 DM-J4310-2EC 的参数读取、相对角累计、角度外环、MIT 速度控制、接管和失能。应用层通过 `Applacation/Gimbal/Gimbal_App.c` 调用，单轴测试入口位于 `trash_can/Test/Gimbal/Yaw_Axis_Test.c`。

2026 年 12 月 20 日接入同事整车版本的相对角控制和参数。主机回归、固件构建与单 DAP 打包已有记录，当前机构的方向、带载保持和边界动作待实物验证。

### 接口速查表

| 接口 | 参数与返回值 | 功能和调用时机 |
| --- | --- | --- |
| `Gimbal_YawTestInit(can)` | 已初始化的本板 CAN2 句柄。成功 `HAL_OK`，空指针、重复初始化或过滤器配置失败返回 `HAL_ERROR` | 绑定设备 ID 6、反馈 Master ID 6，配置 bank 16。由板级入口随后启动 CAN2 |
| `Gimbal_YawParseFeedback(can, header, data)` | CAN2 句柄、标准帧头、8 字节数据 | FIFO0 回调分发参数应答和运动反馈，检查帧类型、长度与设备地址 |
| `Gimbal_YawTestPoll(keyboardOverride)` | `true` 表示外部禁止本轮执行 | 主循环持续调用，读取统一遥控意图，处理参数就绪、回中接管、使能确认和闭环发送 |
| `Gimbal_YawFormat(line, size)` | UART 文本缓冲区和容量，返回 `snprintf` 长度 | 在 `Letter/Yaw_Diagnostics.c` 生成状态行，调用者检查长度并发送 |
| `Gimbal_YawRelativeForwardAngle(angleRad)` | 输出枪口相对底盘机械正前方的 rad 夹角，逆时针为正 | 连续编码位置减机械正前方后按 2π 归一化。反馈过期、模式量程未齐、状态故障或量程变化时返回 `false` |
| `gimbal_yaw_status` | 只读执行状态 | 观察反馈、目标、发送完成、阶段和阻塞原因 |

最短调用顺序如下，板级应用负责 CAN2 的初始化和 FIFO0 回调分发。

```c
if (Gimbal_YawTestInit(&hcan2) != HAL_OK) Error_Handler();
if (HAL_CAN_Start(&hcan2) != HAL_OK) Error_Handler();
if (HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
  Error_Handler();

/* 主循环内先更新输入与仲裁。 */
RemoteControlTest_Poll();
RemoteControlTest_Read(&input);
LowerMode_Poll(&input);
Gimbal_YawTestPoll(!LowerMode_Allows(LOWER_YAW));
```

### 相对角与控制流程

1. 读取实际 `CTRL_MODE`、`PMAX`、`VMAX`、`TMAX`。模式为 MIT 且量程有效后允许接管，参数应答独立于运动反馈计数。
2. 使用 `(2 × raw / 65535 − 1) × PMAX` 解码位置，以首个有效位置建立相对零点。相邻编码跨越正负 PMAX 时按 `2 × PMAX` 的跨度恢复连续增量。
3. 右杆回中后记录已接管。首次拨动时捕获当前相对角为目标，先提交零速 MIT 帧，发送成功后发使能帧，再等待 `state=1`。
4. 运行时，右杆按最大角速度积分形成软件目标。角速度给定等于杆量速度加上 `10 × 相对角误差`，随后受 `min(4.8, VMAX)` 限制。MIT 位置给定固定为零，Kp=0、Kd=5。
5. 速度给定乘 0.25 形成转矩前馈，绝对值受 3 N·m 和实际 TMAX 共同限制。该前馈上限对应前馈项，电机总输出还受驱动器 MIT 控制律影响。
6. 右杆回中后目标角保持，外环继续输出误差修正速度。遥控离线、模式禁止、运动反馈过期、状态故障、长时间轮询间隔或 CAN 错误触发失能。

每次目标积分使用至多 10 ms 的步长。只有 CAN 帧成功入队后才提交新的软件目标，邮箱忙期间保留原目标。发送完成错误撤销资格，恢复后按回中条件重新接管。反馈失联后清除已读量程，重新读取参数并建立相对基准。

PMAX 表示编码映射范围。机构可用行程需要独立标定，当前相对角累计允许跨越 PMAX 编码边界。机械正前方回正已接入 `gimbal-prefold`，采用同事零点和当前新鲜编码器求最近的 2π 等效角。`Gimbal_YawRelativeForwardAngle()` 使用本次上电累计的连续编码位置提供底盘坐标转换夹角，编码跨界时保持输出连续。跨圈断电后重新建立绝对编码基准，机械回正和平移方向重复性待本车验证。世界航向保持使用 `gimbal-world` 成对配置。

### 参数与调参办法

| 参数 | 当前值 | 何时调整 |
| --- | --- | --- |
| `GIMBAL_YAW_MOTOR_ID` / `GIMBAL_YAW_MASTER_ID` | 6 / 6，位于 `Yaw_Axis.h` | 电机地址配置改变时核对设备与反馈地址 |
| `YAW_MAX_RADPS` | 4.80 rad/s | 需要改变相对角最大运动速度时调整，同时观察实际速度与电流 |
| `YAW_REL_POSITION_KP` | 10 /s | 保持误差大、回拉慢时结合波形调整，振荡时检查反馈和增益 |
| `YAW_MIT_KD` | 5 | MIT 速度反馈增益，协议允许范围 0～5，结合负载保持与速度响应检查 |
| `YAW_VELOCITY_TORQUE_FF` | 0.25 N·m/(rad/s) | 克服摩擦的速度比例补偿，跟随与回中超调需一起观察 |
| `YAW_VELOCITY_TORQUE_MAX` | 3 N·m | 限制前馈项，同时由 TMAX 再限幅 |
| `YAW_DIRECTION` | +1 | 核对小幅右杆与机构实际方向后调整符号 |
| `YAW_SEND_MS` | 10 ms | MIT 最短发送周期，改变时重新检查总线占用、目标积分和保持响应 |
| `YAW_FEEDBACK_MS` | 100 ms | 运动反馈和轮询间隔的有效阈值 |
| `YAW_ENABLE_MS` | 200 ms | 使能反馈等待阈值，超时记录 `EnableTimeouts` |
| `YAW_PARAMETER_MS` | 100 ms | 轮换读取一个寄存器的最短间隔 |

四个寄存器地址为 `0x0A`、`0x15`、`0x16`、`0x17`。已记录实物量程为 PMAX=12.5 rad、VMAX=30 rad/s、TMAX=10 N·m，运行中以实际回读为准。

### 诊断与验证入口

| 状态 | 含义 |
| --- | --- |
| `PositionRad` / `pos_rad` | 本次有效反馈基准下的连续相对角，rad |
| `TargetRad` / `target_rad` | 最近成功提交的软件目标相对角，rad |
| `TargetRadps` / `rate_mrad_s` | 最终 MIT 相对角速度给定，字段输出单位为 mrad/s |
| `ParametersReady` / `params` | MIT 模式与三个正有限量程均已取得 |
| `Phase` / `phase` | 0 失能、1 对齐、2 准备使能、3 等待确认、4 运行 |
| `BlockMask` / `why` | 当前阻塞条件，位图见测试指南 |

在工程根目录执行 `bash trash_can/Test/Gimbal/run_yaw_host_tests.sh` 和 `./flash check --profile yaw-axis`。测试调用实际输入仲裁、Yaw 执行、MIT 编码及共享 CAN 完成跟踪，覆盖九组场景。板端使用 `./flash --profile yaw-axis`，A 上档、B 中档、摇杆回中后小幅动作。完整步骤见 [云台测试指南](../../trash_can/Test/Gimbal/云台测试入口与接口调试指南.md#yaw-相对角单轴测试)。

## 折叠前协调与机械回正

`Fold_Sequence.c/.h` 将下板协调状态封装为调用者实例。`Applacation/Gimbal/Gimbal_RC_Bridge.c` 负责读取上板遥测、调用协调模块、提交 Yaw 请求和发送 CAN1 动作/许可。上板 `NeckPitch_Control` 维护实际颈部与俯仰状态。

### 协调接口速查

| 接口 | 参数与功能 |
| --- | --- |
| `FoldSequence_StructInit(config)` | 填写等待阈值、折叠目标和遥测目标容差 |
| `FoldSequence_Init(handle, config)` | 校验配置并初始化独立状态，成功 `true`，无效配置 `false` |
| `FoldSequence_Update(handle, now, input)` | `now` 为当前毫秒，`input` 为本轮授权、请求动作、上板状态与 Yaw 状态。输出保存在 `handle` |
| `handle.Action` | 交给上板的动作，0 停止、1 折叠、2 升起 |
| `handle.YawForward` | 请求回正并保持至折叠结束 |
| `handle.PermitFold` | 本轮可发送折叠许可，要求预动作水平状态和 Yaw 到位同时有效 |
| `Gimbal_YawSetForwardRequest(enabled)` | 请求机械回正，撤销后捕获当前相对角进行保持 |
| `Gimbal_YawForwardReached()` | 新鲜反馈、已使能运行且误差在 0.0025 rad 内时返回 `true` |

调用者先用 `FoldSequence_StructInit/Init` 初始化实例，每轮填入 `FoldSequence_InputTypeDef` 后调用 `Update`。两板链路和 Yaw 执行由实际模块提供，纯状态机主机测试可分别注入边界条件。

| 阶段 | 行为 |
| --- | --- |
| `IDLE` | 升起转折叠时进入预动作，已折叠到位的遥测可用于识别完成 |
| `PITCH` | 上板颈部保持升起，俯仰回到颈部当前水平参考，等待状态位 7 |
| `YAW` | 请求下板 Yaw 回机械正前方，等待新鲜到位反馈 |
| `FOLDING` | 下板发送许可，上板释放颈部折叠，Yaw 继续闭环回正 |
| `HOLD` | 俯仰或 Yaw 预动作超时，发送升起动作，等待重新选择 D 动作 |
| `FAULT` | 折叠期间上板状态过期、上板故障、Yaw 失效或折叠超时，发送停止动作 |

折叠完成同时检查上板运行阶段、颈部到位标志和目标确实为折叠角，防止升起保持的到位位提前结束协调。D 切回升起取消预动作，急停或失去授权撤销 Yaw 请求并发送停止。上板只接受本次预动作中的许可，过期许可和旧动作前的许可均需重新接收。

### 协调参数与调试

| 参数 | 当前值 | 调整依据 |
| --- | --- | --- |
| `PitchTimeoutMs` | 5000 ms | 俯仰回水平等待窗口，结合实际回程时间和位置误差判断 |
| `YawTimeoutMs` | 5000 ms | Yaw 回正等待窗口，结合实际角误差、限速和使能状态判断 |
| `FoldTimeoutMs` | 8000 ms | 许可后到折叠完成的等待窗口，结合颈部实际行程时间判断 |
| `FoldTargetRad` | −1.064508 rad | 与上板颈部折叠目标同步，用于下板识别完成 |
| `TargetToleranceRad` | 0.05 rad | 上板遥测目标与折叠目标的匹配窗口 |
| `YAW_JOINT_FORWARD_RAD` | 8.413252 rad，raw=54822 | 同事机械正前方标定，当前机构需核对。位置在 `Yaw_Axis.c` |
| `YAW_FORWARD_TOLERANCE_RAD` | 0.0025 rad | 回正到位误差窗口，结合实际编码、静差与机构间隙验证 |
| `YAW_FORWARD_KI` | 20 | 回正静摩擦补偿积分增益 |
| `YAW_FORWARD_INTEGRAL_LIMIT` | 0.25 rad/s | 积分速度贡献上限 |
| `FOLD_PERMIT_FRESH_MS` | 100 ms | 上板许可有效期。许可帧独立于 200 ms 动作心跳 |

CAN1 许可复用 `0x112`，DLC=8，首字节 `0xB4`。动作帧继续使用 DLC=4、`0xA1`、序号、动作与反码。许可只打开本轮折叠，动作心跳超时仍由上板执行模块处理。

`gimbal-prefold` 配对专用上下板环境，构建命令 `./flash check --profile gimbal-prefold`，烧录命令 `./flash --profile gimbal-prefold`。该配置通过现有分区引导更新两板，启用下板 Yaw 回正与上板许可等待。当前采用 1 ms 双轴交替排程。包含 IMU 回传与世界航向的组合为 `gimbal-world`。完整实测步骤见 [折叠前协调测试](../../trash_can/Test/Gimbal/云台测试入口与接口调试指南.md#折叠前协调测试)。

## 上板姿态与 Yaw 世界航向保持

`Gimbal_Attitude` 持有独立 `Imu_Heading_Handle`，由调用者提供轴向、符号、片选和采样配置。上板每轮机构轮询后调用姿态采样，调用 `Imu_Heading_PollPeriodic()`，由 1 ms ControlTask 负责节拍。`gimbal-world` 默认板载 Z 轴、符号 +1，采样间隔为 1000 µs。当前周期接口已接入，采样率和抖动待板端确认。

### 姿态接口速查

| 接口 | 参数、返回值与调用方式 |
| --- | --- |
| `GimbalAttitude_Init(handle, link, config)` | 调用者实例、已附接的上板 CAN1 协议实例、`Imu_Heading_InitTypeDef`。返回传感器初始化结果，失败后发布无效姿态 |
| `GimbalAttitude_Poll(handle)` | 每轮电机轮询后调用，采样并向通信实例提交带有效位、标定位和年龄的姿态 |
| `Gimbal_YawSetExternalHeading(valid, headingRad, yawRateRadps, bodyYawRateRadps)` | 下板提交上板航向、上板实测角速度和下板实测车体角速度，角度 rad、速度 rad/s，非有限数值撤销有效位 |
| `LowerBoard_ReadHeadingTelemetry(out)` | 下板诊断读取独立新鲜度的上板姿态快照 |

```c
GimbalAttitude_HandleTypeDef attitude;
Imu_Heading_InitTypeDef config;
Imu_Heading_StructInit(&config);
config.Spi = &hspi1;
config.Estimate.Axis = 2U;
config.Estimate.Sign = 1.0f;
bool initialized = GimbalAttitude_Init(&attitude, &upperLink, &config);
/* 由持有 attitude 的控制入口持续调用。 */
GimbalAttitude_Poll(&attitude);
```

上板通过独立 `0x103` 帧每 5 ms 尝试发送姿态。下板校验版本、序号、标定与样本年龄，合计发送端年龄和接收后年龄，以 200 ms 为有效阈值。重复帧保留原接收时刻。姿态接收独立于板间控制心跳，格式见 [双板协议说明](../../TWO_Borad_Connect/双C板CAN1通信接口与超时说明.md#上板姿态帧与参数)。

### 世界航向算法与模式

正常已授权时，`gimbal-world` 在右杆回中后自动使能 Yaw，以当前相对角作为保持目标。B 上档且上板姿态、下板 IMU 实测角速度有效时，捕获上板当前航向作为世界目标。世界角速度修正按 `8 × 最短航向误差 − 0.5 × 上板角速度` 计算并限制在 ±3 rad/s。Yaw 轴相对速度等于该修正减去下板实测角速度，再受 `min(4.8, VMAX)` 限制，前馈采用既有速度比例转矩补偿。

遥控 B 上档且请求升起、双轴实际到位后，右杆横向调整世界目标，回中保持该目标。普通 B 中/下档由右杆控制底盘转向。折叠前机械回正请求优先于世界保持。

退出 B 上档后，至少延续 100 ms，并在底盘实测角速度仍超过 0.12 rad/s 时继续保持世界目标，最长 1500 ms。延续结束时捕获当前相对角。上板姿态失效、未标定、下板 IMU 无效或外部姿态输入超过 200 ms 时退出世界模式并捕获当前相对角，姿态恢复后重新捕获世界目标。急停、失联和电机故障按 Yaw 执行状态机撤销控制。

世界目标只在 CAN 指令成功入队后提交，邮箱忙时保留旧目标。航向差和目标角采用 2π 归一化，支持跨 ±π 的最短误差。上板姿态为静止标定后的相对航向，其漂移与采样符号需要实物确认。

### 参数与状态速查

| 参数或状态 | 当前值或用途 |
| --- | --- |
| `YAW_SPIN_HEADING_KP` | 8 /s，世界航向位置修正 |
| `YAW_SPIN_HEADING_KD` | 0.5，上板世界角速度阻尼 |
| `YAW_SPIN_MAX_WORLD_RATE` | 3 rad/s，世界角速度修正限幅 |
| `YAW_SPIN_TAIL_MS` | 1500 ms，退出小陀螺后的最长延续时间 |
| `YAW_SPIN_TAIL_RATE` | 0.12 rad/s，退出延续的底盘实测速度阈值 |
| `YAW_HEADING_FRESH_MS` | 200 ms，Yaw 外部姿态输入本地有效期 |
| `WorldHold` / `world` | 0 相对角或回正、1 世界保持、2 退出延续 |
| `HeadingValid` / `heading_ok` | 上板有效标定姿态与下板健康 IMU 快照共同满足 |
| `WorldHeadingRad` / `world_rad` | 上板当前航向，rad |
| `WorldTargetRad` / `world_target` | 世界航向目标，rad |
| `BodyRateRadps` / `body_rate` | 补偿采用的下板实测角速度，rad/s |

保持漂移或振荡时，先核对上板姿态方向、两块 IMU 标定和角速度符号，再结合上板角速度、下板角速度和输出调整比例/阻尼。退出后滑转检查延续状态、底盘实测速度和 0.12 rad/s 阈值。姿态频繁失效先核对 `ATT sample_age/rx_age`、采样率和板间负载。

主机回归执行 `bash trash_can/Test/Gimbal/run_yaw_host_tests.sh` 和 `bash trash_can/Test/Gimbal/Fold_Angle/run_host_tests.sh`。当前 Yaw 共 13 组，另有上板姿态适配回归，覆盖速度补偿、航向阻尼与限幅、±π、松杆、CAN 忙、失效回退、机械回正优先、退出重入及编码器夹角。`gimbal-world` 的枪口平移坐标转换见 [底盘接口说明](../Classic/底盘控制接口参数与调试指南.md#小陀螺枪口坐标平移)。实测步骤见 [世界航向保持测试](../../trash_can/Test/Gimbal/云台测试入口与接口调试指南.md#上板姿态与世界航向保持测试)。


## 颈部行程调参与提交观测

`NeckPitch_InitTypeDef.Kp/Ki/Kd` 默认 1.50、0.30、0.00，分别用于行程外环。只在 `neck-tune` 构建中接收运行时步进，范围分别为 0.05～50、0～20、0～10。步进后重置行程 PID 历史，配置只存于上板 RAM。MIT 保持增益为编译配置，使用 `NeckHoldKp/Kd`。

`NeckPitch_ReadStatus(out)` 提供当前行程增益、位置反馈和 `LastMIT`。最近给定只在 CAN2 成功提交时更新，并在停止或故障后撤销有效位。CAN1 协议和 UART1 调参方法见 [调参测试入口](../../trash_can/Test/Gimbal/云台测试入口与接口调试指南.md#颈部-pid-独立调参)。

联调时 `NeckPitch_PollWithTxSlot(allowSend)` 由上板入口调用，`allowSend=false` 使本轮只检查状态与保护。到期的 Shoot 报文占用这个时隙，其余时隙仍交替提交两轴。独立测试用 `NeckPitch_Poll()`，每轮均可尝试发送。
