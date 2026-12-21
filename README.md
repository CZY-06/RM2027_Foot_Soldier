# RM2027_Foot_Soldier

RoboMaster 2027 步兵机器人嵌入式工程。当前以两块 STM32F407 C 型开发板联调为主，CAN1 用于板间通信，CAN2 用于本板电机反馈与控制。仓库另含独立的 DM-MC02（STM32H723）适配工程。

**快速入口**　[C 板模块导航](RM2027_CBorad/README.md) · [当前工程进度](RM2027_CBorad/当前工程进度情况.md) · [模块测试、烧录与串口](RM2027_CBorad/trash_can/Test/模块测试编译烧录与串口接手说明.md) · [CubeIDE 自动生成目录](RM2027_CBorad/STM32CubeIDE自动生成目录与维护说明.md) · [现场问题记录](RM2027_CBorad/工程问题记录.md)

## 当前进展

V1 源码以标签 `v1` 对应提交 `4f3a2d3`。后续优化在该基线上进行，原专项测试归档到 `RM2027_CBorad/trash_can/Test/`。[V1 结构、数据流和维护指南](RM2027_CBorad/V1整车工程结构、数据流与维护指南.md)

**当前正式整车基线为 `gimbal-world`，更新于 2026 年 12 月 21 日。** 现场已确认整理前的配对固件烧录成功，整车能够正常运行。当前处于复测与优化阶段。 [实车记录与镜像版本](RM2027_CBorad/当前工程进度情况.md#当前正式整车基线)

| 模块 | 当前接入内容 |
| --- | --- |
| Classic | 四轮底盘、航向保持、手动转向、小陀螺及枪口坐标平移 |
| Gimbal | Yaw 相对角与世界航向保持、颈部升降、俯仰随动与手动控制、折叠前协调 |
| Shoot | 摩擦轮速度闭环与就绪回传、拨盘单球请求与停止原因记录 |
| 遥控与诊断 | USART3 循环 DMA、UART1 环形收发、1 ms 控制任务与 10 ms 诊断任务 |

工程已完成 12 项源码融合。正式上下板的运行入口归入 `Applacation/`，机构执行与保护由 `Extern/` 封装，联调固件可独立于 `trash_can/Test/` 构建。整理后的镜像通过模块主机回归、42 项烧录工具测试及单、双 DAP 打包检查。CubeIDE 基础工程 Debug、Release 干净构建均为 0 错误、0 警告。新镜像的上板和下板 CRC32 与车上已验证的镜像不同，重新烧录后的板端表现待复测。 [构建与复测依据](RM2027_CBorad/当前工程进度情况.md#当前正式整车基线)

## 仓库结构

```text
RM2027_Foot_Soldier/
├── README.md
├── RM2027_CBorad/                  C 型开发板工程
│   ├── Core/                      CubeIDE 外设初始化、启动和任务入口
│   ├── Middlewares/               CubeIDE 生成的 FreeRTOS 及移植层
│   ├── Applacation/
│   │   ├── Board/                 上下板初始化、调度、CAN2 反馈分发
│   │   ├── Remote_Control/        控制源选择、键鼠解析和输入权限
│   │   ├── Classic/               底盘应用接口
│   │   ├── Gimbal/                云台应用、上板编排与折叠命令桥接
│   │   └── Shoot/                 拨盘应用与上板运输编排
│   ├── Extern/                    项目业务调度与机构执行模块
│   │   ├── FreeRTOS_Task_Manager/ 控制、诊断任务和运行统计
│   │   ├── Classic/               四轮控制与单轮速度环
│   │   ├── Gimbal/                Yaw、颈部与俯仰执行、折叠协调与姿态
│   │   ├── Shoot/                 摩擦轮与 M2006 运输拨盘执行
│   │   └── Common/                CAN 发送跟踪与 UART1 环形缓冲
│   ├── Letter/                    UART1 文本状态格式化与输出
│   ├── TWO_Borad_Connect/          双板 CAN1 协议
│   ├── RC_Control_Computation/    DT7/ET08 接收、解码和操纵快照
│   ├── Motor_Drivers/             分型号的电机实例与协议封装
│   ├── Wheel_kinematics/          全向轮、麦克纳姆轮正逆解
│   ├── IMU/                       BMI088 采样、零偏标定和相对航向估计
│   ├── PID/                       通用 PID
│   ├── trash_can/Test/                      分模块测试、主机回归与串口页面
│   ├── Drivers/                   STM32 HAL 与 CMSIS
│   ├── Flashing_Methods/          单 DAP 与双 DAP 分区烧录
│   └── platformio.ini             正式整车、基础上下板和专项构建
└── RM2027_MC02/                    DM-MC02 / STM32H723 工程
```

目录名按当前工程保留为 `Applacation` 和 `TWO_Borad_Connect`。各模块采用 `.c` 实现、`.h` 接口和中文 `.md` 说明。接口通常通过 `*_StructInit()` 填写默认配置，再由 `*_Init()` 绑定实例。[完整接口导航](RM2027_CBorad/README.md)

## 双 C 板与电机分配

两块 C 板主控均为 **STM32F407IGH6**。CAN1 是板间链路，CAN2 是各自的电机总线；下表中的相同 ID 分属不同 CAN2 总线。

| 板卡 | 机构 | 电机与驱动器 | CAN_ID / 电调 ID | Master ID |
| --- | --- | --- | --- | --- |
| 下板 | 右前轮 | M3508 + C620 | 1 | — |
| 下板 | 左前轮 | M3508 + C620 | 2 | — |
| 下板 | 左后轮 | M3508 + C620 | 3 | — |
| 下板 | 右后轮 | M3508 + C620 | 4 | — |
| 下板 | 运输拨盘 | M2006 + C610 | 5 | — |
| 下板 | Yaw | DM-J4310-2EC | 6 | 6 |
| 上板 | 折叠轴 | DM-J4310-2EC | 1 | 1 |
| 上板 | 俯仰轴 | DM-J4310-2EC | 2 | 2 |
| 上板 | 右摩擦轮 | 无减速箱 M3508 + C620 | 3 | — |
| 上板 | 左摩擦轮 | 无减速箱 M3508 + C620 | 4 | — |

底盘轮径 **152 mm**，轮心到车体中心距离 **250 mm**，传动比 **268/17**。摩擦轮按无减速箱配置，直接使用转子转速。当前拨盘软件按 36:1 减速比和输出轴 180° 计算单次行程，实物减速比仍待核对。[上板电机配置](RM2027_CBorad/trash_can/Test/Gimbal/Upper_Board/上板电机地址与反馈接口说明.md)

## 封装与数据流

下板 ControlTask 通过共用输入快照生成本轮控制意图，板级调度调用各应用。CAN2 的启动与接收由板卡调度统一管理，避免不同模块重复配置总线。

```mermaid
flowchart TD
    Task[ControlTask 每 1 ms] --> Board
    RC[ET08 / DT7 接收与解码] --> Input[操纵输入快照]
    Keyboard[UART1 键盘鼠标] --> Control[Remote_Control 输入仲裁]
    Input --> Control
    Control --> Board[下板应用调度]
    Board --> Classic[Classic 底盘]
    Board --> Gimbal[Gimbal Yaw]
    Board --> Shoot[Shoot 运输拨盘]
    Classic --> Execute[Extern 执行模块]
    Gimbal --> Execute
    Shoot --> Execute
    Execute --> CAN2[下板 CAN2 电机]
    CAN2 --> Board
    Board --> Link[TWO_Borad_Connect / CAN1]
    Link --> Upper[Upper_Gimbal 上板应用]
    Upper --> UpperExec[颈部 / 俯仰 / 摩擦轮 / 姿态]
    Upper --> Feedback[状态与姿态回传]
    Feedback --> Board
    Board --> Snapshot[诊断快照]
    Diagnostics[DiagnosticsTask 每 10 ms] --> Letter[Letter 串口状态输出]
    Snapshot --> Letter
    Letter --> UART[UART1 环形发送与 IRQ]
```

| 修改内容 | 入口 |
| --- | --- |
| 上下板调度、初始化顺序 | [Board 接口速查表](RM2027_CBorad/Applacation/Board/上下板初始化与调用接口说明.md) |
| 遥控与键鼠、A/B/C/D 功能 | [OperatingMode.c](RM2027_CBorad/Applacation/Remote_Control/OperatingMode.c) |
| Classic、Gimbal、Shoot 的应用调用 | [Classic](RM2027_CBorad/Applacation/Classic/Classic底盘应用接口与参数说明.md) · [Gimbal](RM2027_CBorad/Applacation/Gimbal/Gimbal云台应用接口与参数说明.md) · [Shoot](RM2027_CBorad/Applacation/Shoot/Shoot拨盘应用接口与参数说明.md) |
| 车体系速度与轮速 | [四轮运动学接口](RM2027_CBorad/Wheel_kinematics/轮系运动学接口与参数说明.md) |
| 速度 PI、滤波与抗饱和 | [单轮速度环](RM2027_CBorad/Extern/Classic/底盘控制接口参数与调试指南.md) · [通用 PID](RM2027_CBorad/PID/PID参数接口与调试指南.md) |
| 电机协议 | [分型号接口导航](RM2027_CBorad/README.md#电机驱动) |
| 双板意图、状态和超时 | [TWO_Borad_Connect 接口速查表](RM2027_CBorad/TWO_Borad_Connect/双C板CAN1通信接口与超时说明.md) |
| 串口文本状态 | [Letter 说明](RM2027_CBorad/Letter/串口状态输出字段与调试说明.md) |

## 当前远程控制

ET08 的 A 上位选择遥控，A 下位选择键鼠。B 上位请求小陀螺，B 上位或中位在满足遥控接管和上板升起条件后请求摩擦轮。取得运输资格且摩擦轮就绪后，C 稳定切入中档或下档各生成一次单球事件。D 下位请求折叠，D 上位请求升起。遥控掉线或串口 `!` 会撤销运动请求，串口 `x` 解除急停并释放键位。 [当前源码的完整输入规则](RM2027_CBorad/当前工程进度情况.md#当前源码的输入规则)

正式 `gimbal-world` 接入相对角/世界航向 Yaw 保持、上板姿态回传、升起后的手动俯仰和小陀螺枪口坐标平移。`integrated` 沿用停用 Yaw 的联调配置。

## 构建与烧录

### 正式整车基线

在 `RM2027_CBorad` 目录执行。

```bash
pio run -e cboard_world_lower -e cboard_world_upper
./flash check --profile gimbal-world
./flash --profile gimbal-world
```

单 DAP 时 SWD 和 UART1 接下板，经 CAN1 先更新上板，再经 SWD 更新下板。双 DAP 用 `./flash dual --profile gimbal-world` 并指定两只探针序列号。两种方式都要求板上已有配套分区引导。 [烧录与首次安装](RM2027_CBorad/Flashing_Methods/单DAP与双DAP烧录及模块联调操作指南.md)

`cboard_lower` 和 `cboard_upper` 是基础构建环境，`pio run` 默认编译基础下板。普通 PIO 上传由脚本拦截。CubeIDE 的 Debug/Release 仍用于基础工程构建和外设维护。 [角色与环境](RM2027_CBorad/双C板角色编译切换说明.md) · [CubeIDE 生成与维护](RM2027_CBorad/STM32CubeIDE自动生成目录与维护说明.md)

### 专项测试

以下命令在 `RM2027_CBorad/` 运行。`check` 只构建和打包，执行对应的 `./flash --profile <方案>` 才会更新板上应用。测试后用 `gimbal-world` 恢复正式整车配置。

| 方案 | 用途 | 构建与打包 |
| --- | --- | --- |
| `integrated` | 底盘航向、颈部、俯仰和 Shoot 联调，Yaw 停用 | `./flash check --profile integrated` |
| `gimbal` | 折叠轴和俯仰轴的失能位置回读 | `./flash check --profile gimbal` |
| `yaw-readonly` / `yaw-axis` | Yaw 反馈与量程回读 / 相对角单轴控制 | `./flash check --profile yaw-readonly` / `./flash check --profile yaw-axis` |
| `neck-tune` | 独立颈部 P/I/D 步进调参与 JustFloat 波形 | `./flash check --profile neck-tune` |
| `shoot` | 拨盘和两台摩擦轮的静态反馈 | `./flash check --profile shoot` |

遥控、底盘和其他专项方案见 [测试固件选择](RM2027_CBorad/trash_can/Test/模块测试编译烧录与串口接手说明.md#测试固件选择)。下板 UART1 使用 115200、8-N-1。[浏览器串口助手](RM2027_CBorad/trash_can/Test/Serial_Console/浏览器串口控制台使用说明.md)

## DM-MC02 工程

[RM2027_MC02](RM2027_MC02/) 使用 STM32H723VGT6，当前配置经典 CAN 模式的 FDCAN1，并保留四台 M3508 的全向底盘闭环框架。C 板上的新应用分层和双板协议尚未迁入此工程。

使用 STM32CubeIDE 单独导入。接车前需要在 [main.c](RM2027_MC02/Core/Src/main.c) 填写轮半径、轮心距离、减速比、转速上限、PI、方向和限流。当前轮半径等参数为零，启动代码会跳过底盘初始化。[底盘接口](RM2027_MC02/Core/Inc/omni_chassis.h)

## 实车复测与优化

| 项目 | 接下来要记录的结果 | 详细流程 |
| --- | --- | --- |
| 整车基础链路 | 上电、双 IMU 标定、`ET08 dmaCircular=1`、`SYS` 周期和堆栈余量 | [RTOS 与 UART1 联合测试](RM2027_CBorad/trash_can/Test/模块测试编译烧录与串口接手说明.md#rtos-与-uart1-联合测试流程) · [USART3 循环 DMA 测试](RM2027_CBorad/trash_can/Test/模块测试编译烧录与串口接手说明.md#usart3-循环-dma-测试) |
| Classic | 架空核对轮向，记录低速转向、回中停车和航向保持表现 | [底盘测试流程](RM2027_CBorad/trash_can/Test/模块测试编译烧录与串口接手说明.md#classic-底盘测试流程) |
| Gimbal | 记录升降、俯仰保持、Yaw 世界航向及折叠前协调 | [云台测试流程](RM2027_CBorad/trash_can/Test/模块测试编译烧录与串口接手说明.md#gimbal-云台测试流程) · [世界航向测试](RM2027_CBorad/trash_can/Test/Gimbal/云台测试入口与接口调试指南.md#上板姿态与世界航向保持测试) |
| Shoot | 核对摩擦轮就绪和退出，记录拨盘带载行程、停止位置及 `DISC end` | [吐球机构测试流程](RM2027_CBorad/trash_can/Test/模块测试编译烧录与串口接手说明.md#shoot-吐球机构测试流程) |
| 遥控与双板 | 记录接管、急停、遥控掉线和链路恢复 | [遥控与联动测试流程](RM2027_CBorad/trash_can/Test/模块测试编译烧录与串口接手说明.md#remote_control-与双板联动测试流程) |

现场已反馈有待优化的小问题，具体复现步骤和日志待补。每轮记录固件方案、上下板应用 CRC32、操作顺序和实测表现。 [测试记录表](RM2027_CBorad/trash_can/Test/模块测试编译烧录与串口接手说明.md#每项测试记录) · [工程问题记录](RM2027_CBorad/工程问题记录.md)

## 许可

项目采用 [Apache License 2.0](LICENSE)。STM32 HAL、CMSIS 等第三方组件保留其各自的许可声明。
