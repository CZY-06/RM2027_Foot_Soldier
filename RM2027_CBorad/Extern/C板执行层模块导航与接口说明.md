# C 板执行层模块导航与接口说明

本目录包含 Classic、Gimbal、Shoot 的硬件执行封装、CAN 发送管理和 FreeRTOS 任务轮询入口。应用层调用执行模块接口，CAN 接收与轮询由板级调度统一分发。

| 实现 | 调用者 | 职责 |
| --- | --- | --- |
| [Chassis_Wheels.c](Classic/Chassis_Wheels.c) | Classic 应用 | 将底盘请求转换为轮速和电流，处理反馈、输入仲裁和停车 |
| [Yaw_Axis.c](Gimbal/Yaw_Axis.c) | Gimbal 应用的底盘角色 | 处理 Yaw 轴现有的遥控测试、参数和状态反馈 |
| [Neck_Pitch_Control.c](Gimbal/Neck_Pitch_Control.c) | 上板云台应用或测试适配入口 | 颈部行程 PI、到位 MIT 位置保持、俯仰水平随动和故障状态 |
| [Fold_Sequence.c](Gimbal/Fold_Sequence.c) | 下板遥控桥接入口 | 俯仰归水平、Yaw 回正与颈部折叠许可协调 |
| [Gimbal_Attitude.c](Gimbal/Gimbal_Attitude.c) | 上板业务适配 | 独立 BMI088 实例采样和带年龄的航向快照发布 |
| [Transport_Disc.c](Shoot/Transport_Disc.c) | Shoot 独立拨盘应用 | 处理 ET08 拨盘请求、M2006 转子速度反馈和电流给定 |
| [CAN_Tx.c](Common/CAN_Tx.c) | 各执行模块 | 跟踪 CAN 发送邮箱及完成状态 |
| [FreeRTOS 业务任务调度](FreeRTOS_Task_Manager/FreeRTOS业务任务调度接口说明.md) | CubeMX FreeRTOS 任务入口 | 管理 ControlTask、DiagnosticsTask 和默认任务，提供周期、栈、堆统计 |

下板由 `Applacation/Board/LowerBoard.c` 统一启动 CAN2 并分发 FIFO0 给执行模块。联动模式仲裁见 [OperatingMode.c](../Applacation/Remote_Control/OperatingMode.c)，底盘速度控制见 [底盘接口指南](Classic/底盘控制接口参数与调试指南.md)。上板颈部与俯仰执行已提取至本目录，新的 MIT 到位保持效果待实物复测，参数见 [云台执行接口指南](Gimbal/云台Yaw与颈部俯仰执行接口及调参说明.md)。操作和现场记录见 [trash_can/Test/Gimbal](../trash_can/Test/Gimbal/云台测试入口与接口调试指南.md)，公共输入映射见 [Remote_Control_test](../RC_Control_Computation/遥控输入接口与配置说明.md)。

公共收发与参数见 [CAN 发送跟踪和 UART1 环形缓冲](Common/CAN发送与UART1环形缓冲接口及调参说明.md)。
