# IMU 采样、角速度与底盘航向调试指南

本目录包含通用 IMU 标定/角度积分接口，以及 C 板 BMI088 的 SPI 采集实现。本文汇总通用接口、采样诊断、角度符号和底盘航向调试说明。

传感器安装轴或方向改变时检查 Axis/Sign 和采样换算；采样异常先检查 SPI、芯片 ID、时间戳和有效标志。只有采样正确后再调航向环参数。

## 本目录内容

# 通用 IMU 接口速查

每个使用模块持有自己的配置和句柄。通用层使用传感器坐标系的三轴角速度（rad/s）和单调微秒时间戳，负责静止零偏标定、去偏、单轴相对角积分。BMI088 的 SPI 读写、原始值换算与 C 板接线在采样层。底盘的航向保持、手动转向和电机 PID 由底盘模块处理。

| 接口 | 用法 |
| --- | --- |
| IMU_StructInit(&config) | 填写默认 Z 轴、正向、512 个标定样本和 20 ms 最大积分间隔 |
| IMU_Init(&handle, &config) | 校验并复制本模块配置，开始静止标定 |
| IMU_Update(&handle, gyroRadps, sampleUs) | 每个新样本调用一次。Calibrated 表示零偏就绪，RateRadps 和 AngleRad 是选定轴的角速度和相对角 |
| IMU_InvalidateSample(&handle) | 采样失败时调用，下一有效样本重新建立积分时间基准 |
| IMU_Reset(&handle) | 保留本实例配置，清除相对角与标定历史 |

## 两个模块共享传感器样本

每只物理 IMU 由一个采集模块初始化并读取。两个业务模块可以对同一份新鲜原始角速度和时间戳分别调用 IMU_Update，各自保存零偏、方向和相对角。下例展示第二个模块的配置方式，轴号与正方向应按实际安装姿态选择。

    static IMU_HandleTypeDef pitch;
    IMU_InitTypeDef config;
    IMU_StructInit(&config);
    config.Axis = 1U;
    config.Sign = -1;
    if (!IMU_Init(&pitch, &config)) return;

    /* 每次收到新样本时执行，角速度单位为 rad/s。 */
    IMU_Update(&pitch, gyroRadps, sampleUs);

上电静止完成零偏标定。重复或倒序时间戳会被拒绝，超过 MaxIntervalUs 的间隔跳过积分。AngleRad 表示绕选定传感器轴累计的相对转角，多轴运动中的绝对姿态需要另行解算。

## C 板 BMI088 采集

底盘和独立诊断程序各在自己的固件入口按以下方式调用采集层。可修改 SPI、两个片选、采样周期、新鲜度时限、加速度分频和内嵌 Estimate 配置，再调用初始化函数。

    Imu_Heading_InitTypeDef cfg;
    Imu_Heading_StructInit(&cfg);
    cfg.Spi = &hspi1;
    if (!Imu_Heading_InitConfigured(&imu, &cfg)) return;
    /* ControlTask 每 1 ms 调用 Imu_Heading_PollPeriodic(&imu)，读取 imu.Status。 */

现有两参数 Imu_Heading_Init(&imu, &hspi1) 使用相同的 C 板默认配置。共享时可从 Status 取得 SampleValid、GyroRawRadps、LastSampleUs，每个时间戳只分发一次。更换芯片时，由新驱动提供相同单位的样本，通用层仅需 IMU.c 和 IMU.h。

[通用接口](IMU.h) · [BMI088 采样接口](Imu_Heading.h) · [本车航向和诊断](IMU采样与航向接口调试指南.md)

---

## 下板 BMI088 诊断与底盘航向调试说明

下板 DAP 序列号为 507874000034。12 月 15 日交接记录中采样率约 990 Hz，俯视逆时针为正。该记录对应协作者的板上版本，本工程移植版本须另做实车复测。串口号以当次枚举为准。

## 1. 先做只读 IMU 诊断

新环境 `cboard_imu_diag` 只初始化 SPI1/BMI088 和 UART1，不启动 CAN，不发送任何电机控制帧。上板保持原有折叠固件，不需要重烧。

```bash
cd RM2027_CBorad
pio run -e cboard_imu_diag
## 仅连接下板 DAP 时烧录；用户自行安排烧录时机
./flash --profile imu
pio device monitor -p /dev/ttyACM1 -b 115200
```

把底盘静置约 1 秒完成零偏标定。每 200 ms 输出一行：

```text
IMU boot=1 valid=1 cal=1 state=3 accId=0x1E gyroId=0x0F err=0x0 samples=... rate_hz=1000 t_us=... dt_us=1000 jitter_us=... bias=[...] raw=[...] gyro=[...] yawRate=... heading=... accel=[...]
```

需要记录并确认：

- `accId=0x1E`、`gyroId=0x0F`，`boot=1`、`cal=1`、`valid=1`、`err=0x0`。
- `rate_hz` 接近 1000，`dt_us` 接近 1000，`jitter_us` 为实际采样抖动。
- 静止时 `gyro=[...]` 接近零，`yawRate` 接近零，`heading` 在 60 秒内的漂移量。
- 俯视底盘逆时针缓慢转动：`yawRate` 必须为正；顺时针为负。若符号相反，在下板环境 `platformio.ini` 的 `cboard_heading_debug.build_flags` 中增加 `-DRM2027_IMU_YAW_SIGN=-1.0f`（或改 `Imu_Heading.h` 默认值）。如果板卡竖轴不是 Z 轴，设置 `-DRM2027_IMU_YAW_AXIS=0` 或 `1`。
- 标定窗口 512 个样本，要求三轴峰峰值不超过 0.10 rad/s；上电时若被搬动，`calRestart` 会增加并自动重开窗口。

## 1b. 遥控底盘 + 只读 IMU 诊断（不进入闭环）

环境 `cboard_imu_rc_diag` 在 `cboard_heading_debug` 基础上增加 `-DRM2027_CHASSIS_HEADING_DIAG_ONLY=1`：保留原有遥控底盘开环控制，同时采样 IMU 并输出 `HEAD` 行，但强制 `branch=0`、不修改 `YawRadps`，适合在符号确认前由用户遥控转动底盘读取 `yawRate/heading`。

```bash
pio run -e cboard_imu_rc_diag
```

## 2. 独立航向闭环调试入口

确认 IMU 符号正确后再烧录 `cboard_heading_debug`。该环境在现有遥控联调下板 `cboard_gimbal_rc_lower` 基础上增加 `-DRM2027_CHASSIS_HEADING=1`，保留 D 档上板桥接和底盘操作规则。

```bash
pio run -e cboard_heading_debug
./flash --profile heading
```

状态日志额外增加 `HEAD` 行，每 500 ms 输出：

```text
HEAD branch=... imuReady=... cal=... fallback=... rateHz=... dt_us=... jitter_us=...
bias=[...] gyro=[...] accel=[...] yawRate=... targetRate=... cmdRate=... intentRate=...
heading=... targetHeading=... recapture=... fault=... scale=... sat=...
```

`branch` 含义：0 待机，1 航向保持，2 手动转向，3 小陀螺，4 IMU 回退（开环转向）。原底盘日志继续给出 `targetRPM`、`cmd`、`rpm`、`iFb`、`iLim` 和 `sat/scale`。

调试顺序：

1. 上电静止约 1 秒。标定完成前 `imuReady=0`，`branch=4`，底盘按原有开环转向工作；标定完成后驾驶时进入保持/手动分支。
2. 遥控 A 上位，左杆直行，确认直行时 `branch=1`，`heading` 保持，`yawRate` 接近 0。
3. 行驶中推右杆横向，确认 `branch=2`、`intentRate=±4.0×杆量`、`yawRate` 跟随 `targetRate`；松杆后 `branch=1`、`targetHeading` 等于松杆时 `heading`，不应跳回旧目标。
4. 原地转向、转向松杆、航向跨越 ±π、B 上位小陀螺（`branch=3`）、小陀螺退出（重新捕获目标）、A 档键鼠/遥控切换。
5. 断开或遮挡 IMU（或观察未标定状态）时 `branch=4`、`fallback=1`、`fault` 增加，底盘退回开环转向；恢复后重新捕获目标。急停、遥控失联、轮反馈失效仍走原有停机/零给定路径。

## 3. 当前参数与限幅

| 项目 | 旧值 | 新值 | 说明 |
| --- | --- | --- | --- |
| `TARGET_MPS` | 1.20 m/s | 3.80 m/s | 满杆给定，地面车速和母线电压待实测 |
| `TARGET_MANUAL_YAW_RADPS` | 与自转共用 3.00 rad/s | 4.00 rad/s | 手动转向独立配置 |
| `TARGET_SPIN_RADPS` | 3.00 rad/s | 3.00 rad/s | 小陀螺保持旧值 |
| `CLASSIC_MAX_TARGET_RPM` | 无 | 6500 rpm | 四轮目标超过时统一等比缩放并记录 `sat/scale` |
| `CurrentLimit` | 10000 | 10000 | 未确认是瓶颈，保留原值；日志记录 `iLim` 触顶周期 |

航向控制器默认参数在 `Extern/Classic/Chassis_Heading.c`：外环 `Kp=3.5, Ki=0.15, 输出限幅 2.0 rad/s`；中环 `Kp=1.0, Ki=2.0, 前馈=目标角速度, 输出限幅 6.0 rad/s`。

## 4. 限制

- 仅使用板载 BMI088 陀螺仪积分相对航向，无磁力计/视觉绝对航向修正，长时间会漂移；静置漂移需实测记录。
- 上电标定需要底盘静止；运动状态下会重开标定窗口，期间走 IMU 回退分支。
- 当前仅提供独立调试入口 `cboard_heading_debug`，未在默认 `cboard_gimbal_rc_lower` 中启用 `RM2027_CHASSIS_HEADING`，需实车确认符号和参数后再决定是否并入默认联调环境。

## RTOS 周期采样入口

| 接口或参数 | 含义 | 何时使用或调整 |
| --- | --- | --- |
| `Imu_Heading_Poll(handle)` | 内部按 `SamplePeriodUs` 限频的原高频轮询入口 | 高频单线程轮询调用 |
| `Imu_Heading_PollPeriodic(handle)` | 由外部周期保证采样时机，按真实微秒间隔积分 | 本工程 ControlTask 每 1 ms 调用，避免 999/1001 µs 唤醒抖动造成再次限频丢样 |
| 周期采样失败退避 | 失败结束后 10 ms 再试 | 驱动 SPI 超时期间避免每个 tick 反复等待 |
| `LastFailureUs` | 每个句柄记录最近采样失败时间 | 每实例保存，诊断使用状态快照 |

上下板分别持有自己的物理 IMU 实例。DWT 计数器启用时保留当前值，任务启动继续累计，避免采样时间戳被重置。SPI 读取故障和长间隔继续按原保护更新无效、丢样及标定状态。

主机执行 `bash trash_can/Test/Classic/Heading/run_host_tests.sh`，其中新增 999/1001 µs 交替唤醒仍采满 1000 次、10 ms 失败退避和恢复检查。板端通过 IMU 与 SYS 日志共同确认采样率、抖动和控制预算。
