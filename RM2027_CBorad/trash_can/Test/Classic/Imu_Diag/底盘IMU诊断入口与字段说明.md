# 下板 IMU 只读诊断

在 C 板工程根目录构建 cboard_imu_diag。ImuDiagnostic_Init 在 SPI1 初始化后识别 BMI088，ControlTask 每 1 ms 调用 ImuDiagnostic_ControlPoll，DiagnosticsTask 每 10 ms 检查 ImuDiagnostic_ReportPoll，并每 200 ms 输出 IMU 状态。此入口不启动 CAN，也不发送电机控制命令。

保留遥控行驶做观测时使用 cboard_imu_rc_diag，启用航向闭环时使用 cboard_heading_debug。标定和状态字段见[IMU 航向使用说明](../../../../IMU/IMU采样与航向接口调试指南.md)。

| 接口 | 参数 | 功能 |
| --- | --- | --- |
| `ImuDiagnostic_Init()` | 无 | 初始化 BMI088 诊断状态 |
| `ImuDiagnostic_ControlPoll()` | 无，控制任务每 1 ms 调用 | 周期读取新样本并更新 IMU 状态 |
| `ImuDiagnostic_ReportPoll()` | 无，诊断任务调用 | 读取快照并按 200 ms 周期整帧入队 UART1 |
| `ImuDiagnostic_Poll()` | 无 | 保留组合调用入口，顺序调用采样与报告 |

芯片 ID、采样周期、偏置和角速度用于判断传感器及时间基准。报告周期在本目录实现中调整，采样轴和方向在 `IMU/` 采集配置中调整。先确认静止输出和正方向，再启动闭环测试。
