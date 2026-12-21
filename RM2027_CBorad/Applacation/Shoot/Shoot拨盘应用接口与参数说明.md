# Shoot 接口速查表

当前模块用于乒乓球运输拨盘。下板固件 `cboard_lower` 使用底盘 C 板 CAN2 上的 M2006 + C610，电调 ID 5。

| 函数 | 参数及返回值 | 调用时机 |
| --- | --- | --- |
| `ShootApp_Init(can)` | 传入已完成外设初始化的 CAN2 句柄，返回 HAL 状态 | 在本固件初始化 ET08 接收后调用一次 |
| `ShootApp_Poll()` | 无参数 | ControlTask 在遥控状态更新后调用，更新输入、反馈和速度给定 |

下板联调使用 cboard_heading_debug，上板使用 cboard_fold_angle_upper。下板按 FeedSequence 消费一次请求。忙时新请求丢弃，失权或反馈失效时撤销动作并发送零电流。

## 遥控联动

A 上位选择遥控，B 中位允许运输，D 上位请求升起。收到上板实际升起和摩擦轮就绪反馈后，C 在下位取得资格。C 下→中→下确认一次单球请求，C 下→上→下确认一次四球请求。上位稳定识别后，回拨经过中位仍保持四球选择。B 上位为小陀螺。

| 下板日志 | 用途 |
| --- | --- |
| LOWER | raised、friction、fready 分别指实际升起、摩擦轮请求和实际就绪。event 为事件序号。 |
| FRIC | 右、左轮转速和反馈电流。遥测有效期为 300 ms。 |
| DISC | state 为拨盘运行状态，cmd 为最近提交的电流给定，cur 为实际反馈，seq 为已消费序号。 |

本次沿用团队晚间版的 36:1 减速比和 180° 输出轴单次给定。旧记录中的 19:1 需按实物核对。2026 年 12 月 20 日带载单步已初步确认，融合后用 `DISC end` 区分到位和失权，并复测停机位置。

主机回归运行 `bash trash_can/Test/Shoot/run_host_tests.sh`。

拨盘减速比、目标转速、单次行程和速度环参数由 `Extern/Shoot/Transport_Disc.c` 管理。摩擦轮目标和限流位于对应 Shoot 执行模块。修改行程前按实物传动比计算输出轴转角，先空载确认方向与反馈，再带球验证停止位置。


## 上板运输与姿态编排

`Upper_Transport.c/.h` 由上板云台入口调用，负责消费 CAN1 控制意图、协调俯仰和摩擦轮以及回传上板姿态。摩擦轮速度环与制动在 `Extern/Shoot/Friction_Wheels.c`。

| 接口 | 参数 | 功能 |
| --- | --- | --- |
| `UpperTransport_Init(link, motorBus)` | 上板 CAN1 与 CAN2 | 初始化共享链路、摩擦轮及整车配置的独立 IMU |
| `UpperTransport_Receive(header, data)` | CAN1 接收帧头与 8 字节载荷 | 提交本轮控制报文 |
| `UpperTransport_PreparePitch()` | 无 | 从本轮有效命令提交手动俯仰意图 |
| `UpperTransport_ReserveFrictionSlot(now)` | HAL 时间戳，ms | 检查 10 ms 摩擦轮定时与发送条件 |
| `UpperTransport_Poll()` | 无 | 轮询摩擦轮和 IMU，发上板心跳与遥测 |

摩擦轮反馈、就绪窗口与发帧周期的调参位置见 [Shoot 执行说明](../../Extern/Shoot/摩擦轮与运输拨盘执行接口说明.md)。
