# 双 C 板角色编译切换说明

本工程为两块物理 C 板分别生成固件。PlatformIO 通过构建环境指定角色，STM32CubeIDE 通过配置头文件选择角色。修改源码或电脑上的角色设置后，需要重新编译并烧录到对应板卡才会生效。

## 两块板的角色

| 角色 | 宏及值 | 连接的电机 | 当前正式固件行为 |
| --- | --- | --- | --- |
| 下 C 板 | `RM2027_ROLE_LOWER = 1U` | CAN2 上的四轮 M3508（ID 1～4）、运输拨盘 M2006（ID 5）、Yaw J4310（ID/Master ID 6） | 接收遥控及键盘鼠标，执行底盘与 Yaw，生成上板控制意图。定量拨盘动作尚待标定，正式应用保持拨盘零电流 |
| 上 C 板 | `RM2027_ROLE_UPPER = 2U` | CAN2 上的折叠 J4310（1/1）、俯仰 J4310（2/2）、右摩擦轮 M3508（ID 3）、左摩擦轮 M3508（ID 4） | 接收 CAN1 意图、发送心跳并输出 UART1 状态。电机运动执行待测试与标定 |

CAN1 用于两板互连。双板通信已实现周期控制意图、心跳和 100 ms 超时归零，实物链路仍待验证。[通信接口速查表](TWO_Borad_Connect/双C板CAN1通信接口与超时说明.md)

## PlatformIO 选择方式

在 `RM2027_CBorad` 工程目录执行命令。根目录 [platformio.ini](platformio.ini) 定义了两个正式构建环境：

| 操作 | 下 C 板 | 上 C 板 |
| --- | --- | --- |
| 编译 | `pio run -e cboard_lower` | `pio run -e cboard_upper` |
| 配套应用烧录 | `./flash --profile classic` 更新两板 | `./flash --profile classic` 更新两板 |
| 固件输出 | `.pio/build/cboard_lower/firmware.elf` | `.pio/build/cboard_upper/firmware.elf` |

两个环境分别在编译参数中定义 `RM2027_BOARD_ROLE`。因此使用 PlatformIO 时，直接选择环境即可，无需为了上下板切换修改头文件。

同时检查两块板的编译：

```bash
pio run -e cboard_lower -e cboard_upper
```

当前 `default_envs = cboard_lower`，所以 `pio run` 默认编译下板。普通上传由构建脚本拦截，保留分区引导的测试入口为 `./flash --profile …`。已安装分区引导的两板走默认的 [`./flash` 单 DAP 双板升级](Flashing_Methods/Single_DAP/单DAP升级与自动启动接口指南.md)。需要对两块裸机联调板分别烧录时，使用 [`./flash dual`](Flashing_Methods/Dual_DAP/双DAP按序列号烧录说明.md)。

## STM32CubeIDE 选择方式

[Board_Config.h](Core/Inc/Board_Config.h) 中的当前定义为：

```c
#define RM2027_ROLE_LOWER 1U
#define RM2027_ROLE_UPPER 2U

#ifndef RM2027_BOARD_ROLE
#define RM2027_BOARD_ROLE RM2027_ROLE_LOWER
#endif
```

如果构建参数没有定义 `RM2027_BOARD_ROLE`，头文件会采用默认的下板角色。在 CubeIDE 中可修改 `#ifndef` 内的默认值，然后重新构建所选 Debug 或 Release 配置：

```c
/* 下板 */
#define RM2027_BOARD_ROLE RM2027_ROLE_LOWER

/* 上板 */
#define RM2027_BOARD_ROLE RM2027_ROLE_UPPER
```

以上两个定义二选一。若 CubeIDE 的预处理器设置已经定义了 `RM2027_BOARD_ROLE`，则该构建参数优先，头文件的默认值不会生效。工程对角色范围有编译检查，仅接受 1 或 2。

## 当前云台限位读取

上板正式固件和云台观察测试使用不同的配置入口。当前优先测试折叠与俯仰位置，测试文件保存在 `Test/Gimbal/`。

从 C 板工程根目录执行：

```bash
pio run -c Test/Gimbal/platformio.ini -e cboard_upper
./flash --profile gimbal
```

这个配置额外定义 `RM2027_FOLD_OBSERVE_TEST`，编入 `Gimbal_Observe.c`。测试保持两台达妙电机失能，查询 PMAX 并报告手动移动的范围。上板仅查询云台 CAN2 并发送失能，通过 CAN1 回传位置；下板使用同一测试配置的 `cboard_lower` 接收并从 UART1 输出，其他电机运动控制不启动。

同样显示 `cboard_upper` 时，必须同时核对有没有 `-c Test/Gimbal/platformio.ini`，它决定此次构建是否包含限位观察。恢复基础上下板固件时，使用 `./flash --profile classic`。[限位读取操作与字段说明](Test/Gimbal/云台测试入口与接口调试指南.md)

## 下板运行时选择

下板固件内部可通过 UART1 大写字符选择模块权限，属于同一份下板固件内的运行模式切换：

| 字符 | 模式 |
| --- | --- |
| `A` | 联动 |
| `C` | 底盘单测 |
| `G` | Yaw 单测 |
| `D` | Shoot 单测 |

这些字符不能替代物理 A 拨杆选择控制来源，也不会改变板卡角色或补全待实现的动作。当前规则是物理 A 上位选择遥控、下位选择键盘鼠标，`!` 急停、`x` 释放。新俯仰、摩擦轮和定量吐球仍受实际升起状态、转速就绪及标定进度约束。[远程控制完整说明](Applacation/Remote_Control/遥控仲裁规则与接口说明.md)

## 入口和代码位置

| 文件 | 作用 |
| --- | --- |
| [main.c](Core/Src/main.c) | 根据角色和测试宏选择初始化及主循环入口 |
| [LowerBoard.c](Applacation/Board/LowerBoard.c) | 下板应用调度、CAN2 启动与电机反馈分发 |
| [UpperBoard.c](Applacation/Board/UpperBoard.c) | 上板 CAN1 接收、心跳和状态观察 |
| [Board_Config.h](Core/Inc/Board_Config.h) | 角色常量、默认角色和有效值检查 |
| [platformio.ini](platformio.ini) | 正式上下板的编译参数与源码选择 |

更多模块入口见 [C 板工程导航](README.md)，实车测试进度见 [当前工程进度](当前工程进度情况.md)。
