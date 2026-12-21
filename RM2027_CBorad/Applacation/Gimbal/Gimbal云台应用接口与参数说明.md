# Gimbal 接口速查表

两份板卡固件按 `RM2027_BOARD_ROLE` 选择本板的执行模块。

| 函数 | 参数及返回值 | 调用时机 |
| --- | --- | --- |
| `GimbalApp_Init(can, uart)` | CAN2 与 UART1 句柄，返回所选执行模块的 HAL 状态 | 在底盘板上由 LowerBoard 启动 CAN2。上板位置观察配置使用独立 CAN2 与串口适配 |
| `GimbalApp_Poll(keyboardOverride)` | 下板传入键盘接管或模式禁止标志，上板传入 `false` | 主循环每轮调用，由本板角色处理 Yaw 或折叠轴观察 |

Yaw 的状态类型与接口见 [Yaw_Axis.h](../../Extern/Gimbal/Yaw_Axis.h)，尚未实车验证的折叠轴观察接口见 [Gimbal_Observe.h](../../trash_can/Test/Gimbal/Gimbal_Observe.h)。已有现场记录与操作说明见 [Yaw 遥控测试说明](../../trash_can/Test/Gimbal/云台测试入口与接口调试指南.md)。

Yaw 地址在 `Extern/Gimbal/Yaw_Axis.h`，速度限幅、软件相对角外环、MIT Kd 和速度比例前馈在 `.c`，量程使用驱动器实际回读值。单轴入口为 `./flash --profile yaw-axis`，A 上档、B 中档、回中后小幅操作右杆。上板颈部行程、MIT 到位保持、俯仰水平随动和手动控制由 `Extern/Gimbal/Neck_Pitch_Control.c/.h` 封装，现有 `FoldAngle_*` 测试入口调用该执行模块。双轴标定与保持参数、接口和调参依据见 [云台执行接口指南](../../Extern/Gimbal/云台Yaw与颈部俯仰执行接口及调参说明.md)。

俯仰输入沿用现有下板仲裁和 CAN1 命令字段。上板 `UpperGimbal_Poll()` 接收命令后调用 `UpperTransport_PreparePitch()`，再执行 `NeckPitch_Poll()`。升起后手动偏置默认 ±0.35 rad、满杆目标变化率 1.35 rad/s，松杆保持当前目标，合法范围内保留升起资格。

`gimbal-world` 上板持有独立 `GimbalAttitude_HandleTypeDef`，在机构轮询后采样并发布 `0x103` 姿态。下板 `LowerBoard_Poll()` 读取仍新鲜的姿态和本板实测角速度，调用 `Gimbal_YawSetExternalHeading()`，随后由 `GimbalApp_Poll()` 执行相对角、世界保持或机械回正。该组合授权回中后自动使能 Yaw，B 上档进入世界保持，机构升起后右杆横向改变世界目标。退出、失效与参数说明见 [世界航向执行接口](../../Extern/Gimbal/云台Yaw与颈部俯仰执行接口及调参说明.md#上板姿态与-yaw-世界航向保持)。


## 整车云台编排

`Upper_Gimbal.c/.h` 接收下板动作、分发 CAN2 反馈和回传状态。执行、闭环和保护在 `Extern/Gimbal/`。`Gimbal_RC_Bridge.c/.h` 由下板应用调用，把已经仲裁的控制意图发给上板。专项测试复用这些入口。

| 接口 | 参数 | 功能 |
| --- | --- | --- |
| `UpperGimbal_Init(link, motorBus, config)` | CAN1、上板 CAN2、由 `NeckPitch_StructInit()` 初始化的配置 | 初始化接收、双轴控制，以及当前环境启用的运输模块，返回 HAL 状态 |
| `UpperGimbal_Poll()` | 无 | 每 1 ms 分发意图与轮询双轴、运输，按周期回传状态 |
| `GimbalRcBridge_Init(link)` | 下板 CAN1 | 初始化折叠动作转发 |
| `GimbalRcBridge_Poll(control)` | 已仲裁的下板意图快照 | 转发折叠动作，并在支持时协调回正许可 |

改关节端点、到位窗口或限幅时以 [执行层参数表](../../Extern/Gimbal/云台Yaw与颈部俯仰执行接口及调参说明.md) 为准。连续小幅测试先记录 `FOLD`、`FOLD_OBS`、`YAW` 和 `ATT`。主动在线调参使用 `neck-tune`。
