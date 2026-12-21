# Shoot 吐球机构测试入口与接口说明

本目录包含拨盘、摩擦轮观察固件及主机测试。测试分为下板 ID 5 的 M2006 运输拨盘和上板 ID 3/4 的 M3508 摩擦轮。

协作者此前测试版本与当前仓库不同，现场运行结论在当前工程重新验证前仅作历史记录。当前验证状态见[工程进度记录](../../../当前工程进度情况.md)。

当前优先进行云台限位读取。此目录保留后续 Shoot 测试入口，测试组包含下板 ID 5 的 M2006 运输拨盘和上板 ID 3（右）、ID 4（左）的两台无减速箱 M3508。两板通过 CAN1 交换意图和心跳。折叠与俯仰轴归云台测试。

| 板卡 | 当前测试能力 | 待实测内容 |
| --- | --- | --- |
| 下板 | 单独运行已接入的拨盘控制，UART1 报告 `SHOOT disc_id=5`；该测试不初始化底盘轮和 Yaw | 新分组的双板接线、输入与停车回归 |
| 上板 | 发送零电流并读取两台 C620 反馈，交替报告 `SHOOT wheel=RIGHT/LEFT` | 摩擦轮方向、目标转速、速度环参数与启停输入 |

后续从工程根目录使用 `pio run -c trash_can/Test/Shoot/platformio.ini -e cboard_lower -e cboard_upper` 编译。单 DAP 烧录使用 `./flash --profile shoot`，DAP 接下板并通过 CAN1 更新上板。当前上板的测试不让摩擦轮主动转动；本轮云台限位测试也不启用该目录。

| 接口 | 参数 | 功能 |
| --- | --- | --- |
| `ShootObserve_Init(can, uart)` | 上板 CAN2 和 UART1 句柄 | 初始化摩擦轮反馈观察 |
| `ShootObserve_Poll()` / `ShootObserve_Report()` | 无参数 | ControlTask 周期发送零给定，DiagnosticsTask 输出左右反馈 |
| `ShootApp_Init(can)` / `ShootApp_Poll()` | 下板 CAN2 句柄 / 无参数 | 初始化并轮询 ID 5 运输拨盘 |
| `ShootTest_ParseFeedback()` / `ShootTest_Report()` | 收到的 CAN 反馈 / 无参数 | 更新并输出 ID 5 状态 |

目标转速、电流限幅和速度 PI 位于执行层参数中。先完成摩擦轮方向、转速反馈和拨盘行程实测，再改对应参数。测试命令见 `run_host_tests.sh` 和本目录 `platformio.ini`。

## Shoot 联调复测

独立 `shoot` 用于静态反馈。联动使用 `integrated`，配置和步骤见 [模块测试流程](../模块测试编译烧录与串口接手说明.md#shoot-吐球机构测试流程)。上板颈部与俯仰持续工作时观察 `FRIC` 转速和 `LOWER fready`，确认新调度仍能稳定启停。下板观察 `DISC end/fb_ok`，`end=1` 表示达到位置与速度窗口，`end=2` 表示动作中失去权限。结合 `target-pos` 和现场状况记录带载结果。

主机回归在工程根目录执行 `bash trash_can/Test/Shoot/run_host_tests.sh`。CAN2 共享时序由 `bash trash_can/Test/Gimbal/Fold_Angle/run_host_tests.sh` 检查，模拟单条在途帧时覆盖摩擦轮 10 ms 发送、双轴交替和撤销输出。执行接口与参数表见 [Shoot 执行层](../../../Extern/Shoot/摩擦轮与运输拨盘执行接口说明.md)。
