# 双 DAP 按序列号烧录说明

本目录封装两只 DAP 的识别、构建、写入、校验与复位流程。脚本参数用于指定上下板探针序列号和操作阶段；仅在探针分配或烧录流程变化时调整。

在 `RM2027_CBorad` 工程根目录执行。双 DAP 裸机烧录使用 `./flash dual`，默认的 `./flash` 走单 DAP 双板升级。

## 保留引导的双 DAP 升级

两块板已安装配套引导时，分别接好两只 DAP 的 SWD，并明确指定各自 USB 序列号。应用镜像与单 DAP 的同名 profile 相同。

```bash
./flash dual check --profile integrated
./flash dual --profile integrated --lower-serial 507874000034 --upper-serial 305410062834
```

`integrated` 配对航向下板与折叠角度环上板，包含现有底盘、云台和 Shoot 联调入口。独立云台位置回传将 profile 改成 `gimbal`，其他可选值见 `./flash dual --help`。双 DAP 直接通过两条 SWD 写入应用分区 `0x08010000`，引导和暂存区按原布局保留。两板角色和引导版本先统一预检，随后先上板、后下板逐板校验和启动。

上板存在待安装镜像时，先复位完成上次安装再重试。写入中断或校验失败后，修复连接再执行相同命令。跳过写入前会同时检查应用头与实际内容，完整字节相同时跳过擦写。

日常单 DAP 和双 DAP 分区方式可以交替使用。只接下板运行 `./flash --profile integrated`。两只 DAP 同时插在电脑上、仍采用下板 CAN1 转发时，用 `./flash --serial <下板序列号> --profile integrated`。

## 两只 DAP 同时连接时烧录联调固件

快捷入口按 USB 序列号选择探针。下板 `507874000034` 对应 `cboard_heading_debug`，上板 `305410062834` 对应 `cboard_fold_angle_upper`。

| 命令 | 用途 |
| --- | --- |
| `./flash dual` | 预检两只探针和两块板的 Flash，构建两份固件，先下板、后上板，分别校验并复位 |
| `./flash dual check` | 仅编译裸机联调固件，无需 USB 探针 |
| `./flash dual --lower-serial 507874000034 --upper-serial 305410062834` | 显式指定探针，换探针时按物理 SWD 接线替换相应值 |

快捷入口在两块裸机板上分别写入联调 ELF，起始地址为 `0x08000000`。检测到可识别的单 DAP 引导时会在写入前停止。保留引导使用 `./flash`。

两只序列号须不同。找不到探针、检测到不匹配的引导角色、校验失败时停止。裸机板没有可靠的角色标记，首次使用请核对 SWD 接线。若上板步骤失败，下板可能已经更新，修复后重新执行。OpenOCD 优先取自 PATH，其次使用 PlatformIO 安装的 tool-openocd。
