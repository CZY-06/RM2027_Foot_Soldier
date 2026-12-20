# RM2027 C 板工程导航

**[烧录方式](Flashing_Methods/单DAP与双DAP烧录及模块联调操作指南.md)**　默认 `./flash`，电脑只接下板 DAP，经 CAN1 更新上板并经 SWD 更新下板。两板须先安装分区引导。裸机双 DAP 联调使用 `./flash dual`。

模块测试统一用 `./flash --profile <项目>`，整车航向与云台联调用 `./flash --profile integrated`。双 DAP 保留引导升级用 `./flash dual --profile <项目>` 并指定上下板序列号。Gimbal 位置回传用 `./flash --profile gimbal`，航向用 `./flash --profile heading`，Shoot 用 `./flash --profile shoot`。追加 `check` 可仅构建。各测试保留配套引导，工程内普通 PlatformIO 上传会提示改用该入口。完整命令见 [模块测试接手说明](Test/模块测试编译烧录与串口接手说明.md)。

默认升级构建 `auto_app_lower` 和 `auto_app_upper`，分别基于遥控桥接下板和折叠角度环上板。独立航向测试用 `cboard_heading_debug`，正式基础环境为 `cboard_lower` 和 `cboard_upper`。 [板卡与构建配置](platformio.ini) · [当前工程进度](当前工程进度情况.md)

测试人员按模块选择构建、烧录和串口入口见[模块测试编译烧录与串口接手说明](Test/模块测试编译烧录与串口接手说明.md)。

首次在 CubeIDE 修改 `.ioc` 或重新生成代码，见 [STM32CubeIDE 自动生成目录与维护说明](STM32CubeIDE自动生成目录与维护说明.md)。

**按任务直达**　[改拨杆或键位](Applacation/Remote_Control/遥控仲裁规则与接口说明.md) · [调用四轮底盘](Applacation/Classic/Classic底盘应用接口与参数说明.md) · [调用云台](Applacation/Gimbal/Gimbal云台应用接口与参数说明.md) · [调用运输拨盘](Applacation/Shoot/Shoot拨盘应用接口与参数说明.md) · [调轮速 PI](Extern/Classic/底盘控制接口参数与调试指南.md) · [查电机驱动](#电机驱动)

## 应用与执行

`Core/Src/main.c` 初始化外设并按板卡角色选择入口。下板由 `LowerBoard_Init()` 统一启动 CAN2，接收回调将 FIFO0 报文分给各机构。`LowerBoard_Poll()` 更新输入和控制权限，再调用三个应用。应用层公开初始化、轮询接口，执行层负责反馈、闭环和电机报文。

| 模块 | 封装职责 | 接口与实现入口 |
| --- | --- | --- |
| 下板调度 | 管理共享 CAN2 的启动顺序、反馈分发和主循环调用顺序。 | [应用总览](Applacation/应用层模块导航与调用说明.md) · [板卡调度接口速查表](Applacation/Board/上下板初始化与调用接口说明.md) |
| Classic 底盘 | 对外提供四轮初始化、轮询、诊断。执行层把车体速度转换成四个轮速目标，按 C620 的组帧发送电流给定。 | [Classic 接口速查表](Applacation/Classic/Classic底盘应用接口与参数说明.md) · [四轮状态与单轮测试](Test/Classic/底盘测试入口与调试指南.md) |
| Gimbal 云台 | 按角色调用相应轴。下板 Yaw 读取达妙反馈和 MIT 量程，管理接管、使能及位置目标。上板折叠、俯仰的限位读取实现在 `Test/Gimbal`。 | [Gimbal 接口速查表](Applacation/Gimbal/Gimbal云台应用接口与参数说明.md) · [Yaw 状态与诊断](Test/Gimbal/云台测试入口与接口调试指南.md) · [云台限位读取](Test/Gimbal/云台测试入口与接口调试指南.md) |
| Shoot 运输拨盘 | 封装 M2006 + C610 的输入接管、转子反馈和速度 PI，使用下板 CAN2 的 ID 5。 | [Shoot 接口速查表](Applacation/Shoot/Shoot拨盘应用接口与参数说明.md) · [运输拨盘实现](Extern/Shoot/Transport_Disc.c) |
| 公共 CAN 发送 | 各执行模块用自己的请求记录提交帧、轮询邮箱完成状态，并按需中止待发请求。 | [CAN_Tx.h](Extern/Common/CAN_Tx.h) · [CAN 过滤器说明](CAN过滤器Bank说明.md) |

串口文本状态输出统一放在工程根目录的 [Letter](Letter/串口状态输出字段与调试说明.md)。

## 输入、运动学与闭环

| 模块 | 输入与输出 | 接口速查 |
| --- | --- | --- |
| 遥控接收与解码 | USART3 的 DMA 接收交给 DT7/DR16 或 ET08/RF206S 解码，输出通道、拨杆、在线状态和计数。 | [遥控器接口速查表](RC_Control_Computation/遥控输入接口与配置说明.md) |
| 操纵输入 | `Remote_Control_test` 每轮生成一份共用快照，统一摇杆方向、死区、归一化和档位。 | [Remote_Control_test 接口速查](RC_Control_Computation/遥控输入接口与配置说明.md) |
| 远程控制仲裁 | `OperatingMode` 根据快照和 UART1 键盘选择控制源、联动或单测模式，并决定摇杆归属。修改 A/B/C/D 行为从这里进入。 | [远程控制接口速查表](Applacation/Remote_Control/遥控仲裁规则与接口说明.md) |
| 四轮运动学 | 在车体速度与四轮输出轴角速度之间做正解、逆解。当前底盘使用全向轮；麦克纳姆轮有独立接口。 | [全向轮接口速查表](Wheel_kinematics/轮系运动学接口与参数说明.md) · [麦克纳姆轮接口速查表](Wheel_kinematics/轮系运动学接口与参数说明.md) |
| 单轮速度控制 | 每个轮子持有独立句柄，根据目标和实测转子 rpm 计算电流给定，并接收最终输出反馈。 | [底盘速度环接口速查表](Extern/Classic/底盘控制接口参数与调试指南.md) |
| 通用 PID | 按实例保存参数、误差和积分等状态，提供计算、复位、前馈及抗饱和接口。 | [PID 接口速查表](PID/PID参数接口与调试指南.md) · [VOFA+ 调参指南](PID/PID参数接口与调试指南.md) |

## 电机驱动

`Motor_Drivers/` 按型号组织。配置实例时从对应的 `*_StructInit()` 和 `*_Init()` 开始，报文格式、配置字段和返回值见[电机驱动接口与多型号调试指南](Motor_Drivers/电机驱动接口与多型号调试指南.md)。

| 型号 | 封装范围 | 接口速查 |
| --- | --- | --- |
| M3508 + C620 | 绑定 CAN 句柄与电调 ID，计算反馈 ID、组帧 ID 和电流槽位。当前用于四个底盘轮。 | [M3508 驱动章节](Motor_Drivers/电机驱动接口与多型号调试指南.md#3508多电机调库指南) |
| M2006 + C610 | 绑定电调地址及组帧槽位。运输拨盘的实测转速处理与 PI 在执行层。 | [M2006 驱动章节](Motor_Drivers/电机驱动接口与多型号调试指南.md#2006多电机调库指南) |
| GM6020 | 建立本型号的 CAN 实例，计算命令和反馈地址。 | [GM6020 驱动章节](Motor_Drivers/电机驱动接口与多型号调试指南.md#gm6020多电机调库指南) |
| DM-J4310-2EC | 绑定 CAN_ID、Master ID 与模式，提供 MIT、位置速度、速度和力位混控接口。当前下板 Yaw 使用 MIT。 | [J4310 驱动章节](Motor_Drivers/电机驱动接口与多型号调试指南.md#dm_j4310_2ec多电机调库指南) |
| DM-J4340-2EC | 提供同类四模式接口。MIT 给定按该驱动器实际的 PMAX、VMAX、TMAX 编码。 | [J4340 驱动章节](Motor_Drivers/电机驱动接口与多型号调试指南.md#dm_j4340_2ec多电机调库指南) |
| ZDT X42S V2 | 按电机使用的 X 或 Emm 固件分别封装地址、使能、停止、速度、位置和同步命令。 | [X 固件章节](Motor_Drivers/电机驱动接口与多型号调试指南.md#x-固件-zdt_x42s-v2-多电机调库指南) · [Emm 固件章节](Motor_Drivers/电机驱动接口与多型号调试指南.md#emm50-固件-zdt_x42s-v2-多电机调库指南) |

[通用 IMU 库](IMU/IMU采样与航向接口调试指南.md) · [底盘航向接口](Extern/Classic/底盘控制接口参数与调试指南.md) · [BMI088 诊断与航向调试](IMU/IMU采样与航向接口调试指南.md)。

## 调试与验证记录

- 查看当前固件角色、联动与单测方式：[双 C 板角色说明](双C板角色编译切换说明.md)。
- 使用 UART1 键控网页或核对串口连接：[键控网页使用指南](Test/Classic/底盘测试入口与调试指南.md)。
- 核对哪些机构已经实车跑通、哪些仍待验证：[工程进度](当前工程进度情况.md) · [现场问题记录](工程问题记录.md)。

双板 CAN1 周期意图、心跳和超时接口见 [TWO_Borad_Connect](TWO_Borad_Connect/双C板CAN1通信接口与超时说明.md)。上板电机待测配置见 [上板电机接口速查表](Test/Gimbal/Upper_Board/上板电机地址与反馈接口说明.md)。

底盘和云台并行的联调构建与按键见[遥控云台桥接](Test/Gimbal/云台测试入口与接口调试指南.md)。颈部 PI 与下巴随动参数见 [折叠角度环测试](Test/Gimbal/云台测试入口与接口调试指南.md)。
