# FreeRTOS 控制任务、诊断任务与运行统计

本目录封装板级任务调度、周期统计和故障记录。`Process_Manager.c/.h` 提供任务入口和只读统计。CubeIDE 的 `Core/Src/freertos.c` 在三个任务的 `USER CODE` 区域调用本模块，任务创建和内核参数由 `.ioc` 生成。

## 现有任务分工

| CubeIDE 任务 | 优先级 | 栈字节数 | 调度与职责 |
| --- | --- | --- | --- |
| `ControlTask` | AboveNormal，32 | 4096 | 绝对 1 ms 周期，处理输入、IMU、CAN 排程和电机执行 |
| `DiagnosticsTask` | BelowNormal，16 | 3072 | 绝对 10 ms 检查，短临界区复制状态，格式化日志，整帧写入 UART1 环形发送队列 |
| `defaultTask` | Normal，24 | 4096 | 保存已有任务，每次休眠 1000 ms |

三个任务由 CubeIDE 创建。每次创建结果均检查，任一空句柄记录故障并进入 `Error_Handler()`。运行时若本轮工作超过周期，从当前 tick 重新等待一个周期，避免连续补跑。DWT 保持既有累计值，IMU 时间基准可以连续使用。

## 接口速查

| 接口 | 参数 | 功能 |
| --- | --- | --- |
| `Process_Manager_ControlTask(argument)` | CubeIDE 任务参数，当前忽略 | ControlTask 的永久任务入口 |
| `Process_Manager_DiagnosticsTask(argument)` | 同上 | DiagnosticsTask 的永久任务入口，唯一 UART1 发送生产者 |
| `Process_Manager_DefaultTask(argument)` | 同上 | 默认任务的休眠入口 |
| `Process_Manager_ReadStatistics(out, resetWindow)` | `out` 为统计输出，空指针直接返回。`resetWindow=true` 表示复制后原子清空本窗口 | 读取累计周期、窗口、栈、堆及故障统计 |
| `Process_Manager_RecordFault(code, detail)` | 枚举故障码与附加数值 | 保留首次故障，供日志和调试器读取 |

```c
/* 位于 Core/Src/freertos.c 各自的 USER CODE 区域。 */
Process_Manager_ControlTask(argument);
/* 诊断任务读取，持续累计项保持累计。 */
Process_Manager_Statistics status;
Process_Manager_ReadStatistics(&status, false);
```

控制任务按编译角色和测试宏选择板级入口。正式上下板使用 `LowerBoard_Poll()` / `UpperBoard_Poll()`。IMU 诊断、折叠测试和位置回传调用各自控制接口。CAN1 上板遥测继续由控制任务发送，UART1 日志统一由诊断任务发送。板级 `Report()` 接口和独立测试入口同步适配，避免两个任务重复执行机构控制。

## SYS 字段与判读

| 字段 | 含义和单位 | 现场查看方式 |
| --- | --- | --- |
| `ctrl_loops`、`diag_loops` | 两任务累计轮询数 | 稳态每秒约增加 1000 / 100 次 |
| `ctrl_per_us`、`ctrl_max_per_us` | 最近 / 历史最大控制起点间隔，µs | 稳态最近值接近 1000 |
| `ctrl_miss` | 间隔大于 1500 µs 的累计次数 | 观察稳态增量并与错误时段关联 |
| `ctrl_max_us`、`win_exec_max` | 历史 / 窗口控制最大耗时，µs，包含中断耗时 | 对照 1000 µs 预算 |
| `win_n`、`win_per_avg/min/max` | 输出间窗口样本数与间隔统计，µs | 检查抖动和连续丢周期 |
| `win_over`、`win_tick_min/max` | 窗口超预算次数和 RTOS tick 增量 | 稳态超预算应为零，tick 增量接近 1 |
| `diag_max_us` | 诊断最大耗时，包含控制抢占时间 | 串口入队后检查高负载格式化开销 |
| `stk_ctrl/diag/default` | 各任务历史最小剩余栈，字节 | 高负载持续运行并检查是否接近耗尽 |
| `heap`、`heap_min` | 当前 / 历史最小 FreeRTOS 堆余量，字节 | 核对任务创建后以及运行期间余量 |
| `fault/detail` | 首次故障码 / 细节 | 1 栈溢出、2 堆分配失败、3 任务创建失败 |
| `stack_ovf/malloc_fail` | 相应 FreeRTOS 钩子次数 | 当前 `.ioc` 尚未启用这两个钩子，字段为零时结合配置判断 |
| `u1_rx*`、`u1_tx*` | UART1 收发、错误、溢出与排队统计 | 见 [公共通信接口](../Common/CAN发送与UART1环形缓冲接口及调参说明.md) |

`SYS` 每秒整帧入队，窗口在读取时清零。VOFA JustFloat 构建保留二进制波形流，SYS 统计可通过接口或调试器读取。堆和栈扫描放在诊断任务，约每 100 ms 更新。

## 周期与故障参数怎么调

| 参数或配置 | 当前值 | 什么情况下调整 |
| --- | --- | --- |
| `PROCESS_CONTROL_PERIOD_MS` | 1 ms | 需要改变控制频率时，同时核对 IMU 周期入口、双轴发送、超时保护和总线负载 |
| `PROCESS_DIAGNOSTICS_PERIOD_MS` | 10 ms | 诊断调用开销过高时调整，采样日志自身周期由各报告模块维护 |
| `PROCESS_SYSTEM_REPORT_MS` | 1000 ms | SYS 过密或需要更短观察窗时调整 |
| CubeIDE 任务栈 | 4096 / 3072 / 4096 字节 | 依据 `stk_*` 历史余量在 FreeRTOS Tasks 中手动修改 |
| `configTOTAL_HEAP_SIZE` | 16384 字节 | 动态任务创建失败或堆余量不足时，核对 RAM 后在 CubeIDE 修改 |
| `configCHECK_FOR_STACK_OVERFLOW` | 当前默认关闭 | 用户在 CubeIDE 设置为 2 后启用已有栈溢出钩子 |
| `configUSE_MALLOC_FAILED_HOOK` | 当前默认关闭 | 用户在 CubeIDE 设置为 Enabled 后启用已有堆失败钩子 |

当前保留 `configUSE_NEWLIB_REENTRANT=1`、1000 Hz tick 和现有任务参数。栈余量和堆余量需当前固件在板上实测。SPI 出错时控制任务可能经历单次驱动超时，周期 IMU 入口随后按 10 ms 退避重试。

## 构建与实测

在工程根目录执行。

```bash
bash trash_can/Test/FreeRTOS_Task_Manager/run_host_tests.sh
bash trash_can/Test/UART1_Buffer/run_host_tests.sh
./flash check --profile imu
./flash check --profile integrated
```

板端依次使用 `imu`、`yaw-axis`、`gimbal-prefold`、`gimbal-world` 和 `integrated` 既有测试组合，记录 SYS 与对应机构日志。确认持续串口输入时周期稳定、键鼠完整、急停和链路超时仍可触发。当前仅完成主机和构建验证，融合后实物待测。
