# 单 DAP 双 C 板升级、自动启动与接口说明

本目录包含通过单个 DAP 更新上下 C 板的脚本、CAN 升级协议和自动启动配置。本文说明部署、日常升级、恢复流程、接口宏及验证范围。

只在更换板卡地址、CAN 升级协议、固件布局或启动判定方式时修改本目录参数；先断开执行机构动力，并按流程检查两板版本一致。

## 本目录内容

# 单 DAP 自动升级双 C 板

两块 STM32F407IGH6 C 板完成首次安装后，只需把一只 Horco DAP 留在下板。电脑通过串口和下板 CAN1 更新上板，通过 SWD 更新下板。**日常运行 `./flash`，无需手动复位。** 原命令 `./flash single` 仍可使用。

> 升级前断开执行机构动力，保持两块控制板和通信接口稳定供电。关闭键控网页的串口连接和串口监视器。写入期间不要断电。两块板依次更新，中途失败时可能运行不同版本，请保持动力断开。

从仓库根目录进入工程。下文所有命令均在这个目录执行。

```sh
cd RM2027_CBorad
```

| 当前情况 | 操作 |
| --- | --- |
| 已装下板 BLO2、上板 BUP4 和支持自动升级的应用 | [日常升级](#日常升级) |
| 电脑同时接着两只 DAP | [选择下板探针](#两只-dap-同时连接) |
| 下板已有 BLO2，上板已有 BUP3 或需重装 BUP4 应用 | [迁移上板](#迁移上板) |
| 空板、普通裸机固件或引导程序被覆盖 | [首次安装](#首次安装) |
| 只想编译，不接硬件 | `./flash check` |

## 日常升级

### 切换模块测试并保留引导

两板首次安装完成后，DAP 的 SWD 和 UART1 固定接下板。测试应用同样链接到 `0x08010200`，通过已有引导切换。每次先断开串口助手，再按模块执行命令。

| 测试内容 | 编译与打包 | 烧录 |
| --- | --- | --- |
| 整车航向与折叠联调 | `./flash check --profile integrated` | `./flash --profile integrated` |
| Classic 基础 | `./flash check --profile classic` | `./flash --profile classic` |
| IMU 只读 | `./flash check --profile imu` | `./flash --profile imu` |
| 遥控与 IMU | `./flash check --profile imu-rc` | `./flash --profile imu-rc` |
| 航向闭环 | `./flash check --profile heading` | `./flash --profile heading` |
| T/H/R 调参 | `./flash check --profile tune` | `./flash --profile tune` |
| 角速度阶跃 | `./flash check --profile rate-step` | `./flash --profile rate-step` |
| Gimbal 双轴位置回传 | `./flash check --profile gimbal` | `./flash --profile gimbal` |
| Gimbal 角度环 | `./flash check --profile gimbal-angle` | `./flash --profile gimbal-angle` |
| Gimbal 颈部 PID 调参 | `./flash check --profile neck-tune` | `./flash --profile neck-tune` |
| Shoot 观察 | `./flash check --profile shoot` | `./flash --profile shoot` |
| 遥控与云台桥接 | `./flash check --profile remote` | `./flash --profile remote` |

恢复日常联调执行 `./flash`。包含底盘航向的整车联调执行 `./flash --profile integrated`。双 DAP 直接更新相同分区镜像使用 `./flash dual --profile <项目> --lower-serial <下板序列号> --upper-serial <上板序列号>`。`profiles.py` 从各模块原配置生成配套上下板目标，生成文件放在 `.pio/single-dap/<profile>/`。业务参数继续在原模块维护，CubeMX 配置按原路径维护。上板测试应用包含自动升级入口，切换到下一份测试时仍能由下板唤起。

Gimbal 位置回传在下板 UART1 输出 `FOLD link=…`、`PITCH link=…`。Shoot 上板观察的日志仍从上板 UART1 输出。接收端和命令含义按对应测试说明核对。

工程内普通 `pio … -t upload` 已拦截，提示使用上述入口。CubeIDE 和外部烧录工具需要选择匹配分区地址的镜像。首次安装和引导恢复仍通过目标板 SWD 完成。切换测试同时更新两板，镜像已相同时跳过对应擦写。并发构建或升级由单 DAP 入口的文件锁阻止。

```sh
./flash
```

默认构建[键鼠联调版](platformio.ini)，下板为 `cboard_gimbal_rc_lower`，上板为 `cboard_fold_angle_upper`。输出在 `.pio/auto-images/`。脚本先核对下板引导标记和 Flash 容量，通过 SWD 复位下板，再经 CAN1 唤起上板。上板安装并重启后，运行中的应用需确认目标 CRC32，脚本才会校验或写入下板应用并检查向量表地址。

**成功时应同时看到以下两条消息**，具体 CRC32 以本次构建为准。

```text
上板应用已响应，CRC32 …
下板应用校验完成，已跳转，CRC32 …
```

`上板版本相同，已跳过擦写` 和 `LOWER_ALREADY_CURRENT` 表示跳过对应板的写入。脚本仍会复位和校验两块板。只看到编译结果或一次 OpenOCD 退出，还不能确认整个流程成功。

### 两只 DAP 同时连接

用 `ls -l /dev/serial/by-id/` 查看设备，沿 SWD 线确认哪只接下板。下板的 SWD 和 UART1 必须接在同一只 DAP 上。使用 DAP 的 **USB 序列号**，不要按插入顺序、`ttyACM` 编号或 MCU 的 UID 选板。

临时指定下板时，把下方引号内的文字替换成实际序列号。

```sh
./flash --serial '下板DAP序列号'
```

经常双探针联调时，可在本目录保存一次下板序列号，以后直接运行 `./flash`。

```sh
./flash select-lower --serial '下板DAP序列号'
./flash
```

`--serial` 优先。未指定时，只有一只 Horco DAP 就选这一只，多只时才使用 `.flash-lower`。该文件由 Git 忽略，换电脑后需重新设置。找不到指定探针时脚本停止。`setup` 忽略下板偏好，多只探针时必须指定上板。

## 环境与接线

Linux 下需能运行 `pio` 和 `python3`，烧录或选择探针时需要 pyserial。脚本优先使用 PATH 中的 OpenOCD，其次使用 PlatformIO 随附版本。首次安装示例直接调用 openocd，需要该命令可用。自动选择探针支持带虚拟串口的 Horco CMSIS-DAP，USB VID/PID 为 `faed:4870`。日常 SWD 接下板，首次安装时一只 DAP 可断电后轮流接两块板。

| 连接 | 工程配置 |
| --- | --- |
| DAP 的 3.3 V TTL TX → 下板 RX | PB7，USART1 |
| DAP 的 3.3 V TTL RX ← 下板 TX | PA9，USART1 |
| DAP GND ↔ 下板 GND | 共地。确认 DAP 确实提供虚拟串口，单接 SWD 不能传串口数据 |
| 两块板的 CAN1 接口 | CANH 接 CANH，CANL 接 CANL，确认总线端接、参考地与供电。经典 CAN 1 Mbit/s |
| 下板 UART1 | 115200，8N1。升级只在引导阶段使用，应用阶段仍由原工程使用 |

## 迁移上板

已有 BLO2 下板时，先备份上板原固件，断电后将 SWD 接上板。恢复控制板供电，只有一只 DAP 时执行 `./flash setup`。两只 DAP 同时接入时使用以下命令。

```sh
./flash setup --serial '上板DAP序列号'
```

此步骤通过 SWD 写入 BUP4 和支持自动升级的上板应用，无需把 UART1 换到上板。脚本只接受已有 BUP3 或 BUP4 标记的上板，保留暂存区和尾部数据。若提示 `Pending install`，先复位上板，等待上一次安装完成。

校验成功后断电，将 SWD 和串口接回下板。两板重新供电后运行 `./flash`。日常无需重复 `setup`。

## 首次安装

**先分别备份两块板的完整 Flash，核对备份和板卡角色。** 以下命令直接写入引导程序和应用，无法自动识别空板的物理角色。只连接一只 DAP，每次核对 SWD 接线，只对需要安装或恢复的板执行相应命令。不要整片擦除。

1. 先生成自动升级版的两份完整镜像。

   ```sh
   ./flash check
   ```

2. 将 SWD 接到上板，供电后写入上板镜像。上板完整镜像覆盖扇区 0–8，包含使旧暂存内容失效的标记。

   ```sh
   openocd -f interface/cmsis-dap.cfg -c "transport select swd" -f target/stm32f4x.cfg \
     -c "program .pio/auto-images/upper-factory.bin verify reset exit 0x08000000"
   ```

3. 确认校验成功后断电，将 SWD 和 UART1 接到下板，接好两板 CAN1。重新供电后写入下板镜像。

   ```sh
   openocd -f interface/cmsis-dap.cfg -c "transport select swd" -f target/stm32f4x.cfg \
     -c "program .pio/auto-images/lower-factory.bin verify reset exit 0x08000000"
   ```

4. 确认两次均出现 `Verified OK`，等两板应用启动后运行 `./flash` 检查自动唤起和校验流程。

> 常规工程和测试工程的 `pio run … -t upload` 会覆盖引导程序。升级专用的四个构建目标已禁用直接上传。请勿将普通 `firmware.bin` 当成 `upper.iap` 使用。

## 失败时怎么处理

| 终端信息 | 处理方法 |
| --- | --- |
| 未检测到 Horco DAP 串口 | 检查 USB 数据线和虚拟串口枚举。仅接 SWD 不能转发串口数据。 |
| 检测到多只 DAP、找不到 DAP | 核对当前序列号和 `.flash-lower`，用 `--serial` 显式指定。 |
| `Wrong board or bootloader, stopped` | 先核对 SWD 接线。日常应选下板 BLO2，`setup` 应选上板 BUP3 或 BUP4。不要移除角色校验。 |
| 下板未发出就绪信号 | 确认串口未被占用、TX/RX 交叉、共地，并检查下板引导程序。 |
| 未收到自动升级握手、`CAN timeout` | 检查两板供电、CAN1 接线与端接，确认上板已安装 BUP4 和自动升级应用。 |
| 上板应用尚未确认运行 | 本轮尚未擦写下板。等待上板启动再重试，持续无响应时用上板 SWD 恢复。 |
| `Lower application did not start` 或下板校验失败 | 保持动力断开，核对下板镜像和 SWD，必要时用下板完整镜像恢复。 |
| 手动工具提示 `no boot beacon` | 检查串口号，在工具进入等待后同时复位两板。已安装自动版时直接用 `./flash`。 |

自动流程失败后，先排除原因，再运行 `./flash`。若上板正在恢复安装，等待复制完成。引导程序被覆盖时，按[首次安装](#首次安装)用 SWD 恢复对应板。

## 手动升级普通版

[手动工具](can_update.py) 默认构建 `cboard_lower` 和 `cboard_upper` 对应的普通应用，输出在 `.pio/CanUpdate/`。需要安装普通版时，先运行下方构建命令，再将首次安装命令中的 `.pio/auto-images/` 替换为 `.pio/CanUpdate/`。保持两套镜像分开。

```sh
./flash manual build
./flash manual check
```

将示例串口换成下板实际设备。先用 `probe` 检查握手，看到等待提示后同时复位两板。工具等待下板连续三次发出 `CBOARD-IAP2`，再查询上板。握手后两板留在引导模式，复位可退出。

```sh
./flash manual probe --port /dev/ttyACM0
```

以下命令只更新上板。看到等待提示后再次同时复位两板，安装校验成功或提示 `already current` 后复位两板启动应用。可用 `--image` 指定兼容的 `upper.iap`。不支持自动唤起的旧应用会使后续自动升级失效。

```sh
./flash manual send --port /dev/ttyACM0
```

## 验证范围

构建两套镜像后，可以用下列命令运行主机测试。需要 C 编译器和 POSIX 伪串口。测试覆盖镜像校验、探针选择、同版本跳过、串口与 CAN 重试、暂存边界和模拟断电恢复。

```sh
./flash check
python3 -B trash_can/Test/Flashing_Methods/test_update.py --auto -v
./flash manual build
python3 -B trash_can/Test/Flashing_Methods/test_update.py -v
```

- 实板手动模式已完成不同版本上板固件的 CAN1 传输与校验。
- 实板自动模式已验证同版本时的唤起、跳过擦写、上板应用响应和下板校验跳转。
- 自动模式下不同版本的完整写入、真实断电恢复及键鼠控制效果仍待实板验证。

## Flash 布局与恢复

| 区域 | 地址 | 扇区 |
| --- | --- | --- |
| 引导程序 | 0x08000000 至 0x0800FFFF | 0–3 |
| 上板应用头与应用 | 0x08010000 至 0x0802FFFF | 4–5，擦除范围到 0x0803FFFF |
| 下板应用头与应用 | 0x08010000 至 0x0807FFFF | 4–7 |
| 上板暂存区 | 0x08080000 至 0x0809FFFF | 8 |
| 保留数据 | 0x080A0000 至 0x080FFFFF | 9–11，升级工具不擦写 |

两板应用头均占 512 字节，向量表位于 `0x08010200`。上板应用最大 `0x1FE00` 字节，下板最大 `0x6FE00` 字节。正常启动时下板等待约 2.2 秒，上板约 3 秒。应用无效时引导程序持续等待。

上板先收全并校验暂存镜像，再擦写应用区。传输中断时原应用保留，重试从头传输。安装中断后，复位时会尝试从有效的待安装镜像重新复制。下板使用 SWD 直接写入应用区，没有暂存机制。两板均不支持新应用启动失败后自动回滚。

**不要使用旧版 BUP2**，它会擦除扇区 9–11。BUP3 仅支持手动升级。BUP4 配合带 `AUT4` 标记的应用支持自动升级。CRC32 用于检出损坏，协议没有身份认证、签名校验或防降级机制，仅在可信本地总线上使用可信固件。

## 协议摘要

UART 请求保留 E7 B1 同步字节。其余每个字节拆为两字节，高四位加 0x80，低四位加 0x90，避免有效请求被识别为 ASCII 键盘输入。回复不编码。解码后的每包由 E7 B1、命令、数据字数、32 位参数、32 位值、最多 256 字节数据及 CRC32 组成。多字节字段用小端序，CRC32 覆盖编码前除 CRC 自身以外的全部字段，与 Python zlib.crc32 一致。回复将命令最高位置 1，字数为零，值字段为状态码。

CAN1 使用 8 字节扩展数据帧，两个小端 32 位字段。请求 ID 为 0x18CE1000 加命令号，回复为 0x18CE1100 加命令号。命令依次为 HELLO、BEGIN、DATA、FINISH，编号 1–4。自动版通过 HELLO 的参数区分进入引导程序、启动已校验应用和查询应用版本，兼容下板已有的 BLO2。DATA 按字节偏移逐字确认，可重发相同内容。BEGIN 和 FINISH 携带应用长度和 CRC32。BEGIN 返回状态码 8 表示已是相同固件，状态码 7 表示会话状态异常或待恢复。下板每帧最多尝试三次。上位机收到明确的可重试错误才重发，串口无应答则停止。

模块接口和编译宏见[接口速查表](单DAP升级与自动启动接口指南.md)。

---

## 单 DAP 升级接口速查

| 入口 | 调用方与行为 |
| --- | --- |
| `AutoBoot_Init()` / `AutoBoot_Poll()` | 上板应用初始化 CAN1 FIFO0 过滤器，随后在主循环处理 HELLO 的进入引导、查询 CRC 请求 |
| `valid_slot(base, role)` | 引导程序校验镜像头、角色、长度、向量表和 CRC32 |
| `recover()` | 上板引导启动时恢复已校验的待安装镜像，返回应用是否可启动 |
| `receive_command(op, arg, value)` | 上板处理 HELLO、BEGIN、DATA、FINISH，返回协议状态码 |
| `exchange(op, arg, value)` | 下板通过 CAN1 发送请求并等待应答 |
| `decode_pairs(p, count)` / `forward(packet, size)` / `make_response(...)` | 下板依次解码 UART 请求、校验并转发、生成 16 字节应答 |
| `checksum(data, length)` | 计算与 Python zlib.crc32 一致的 CRC32 |
| `flash_at(address)` / `erase_slot(base)` / `write_word(address, value)` | 引导程序的 Flash 访问接口，主机测试用相同接口模拟断电恢复 |

`BRIDGE` 编译下板串口桥接引导，`CAN_AUTOBOOT` 将自动唤起钩子编入上板应用，`HOST_TEST` 供主机测试覆盖 UART 转发。应用向量表宏 `USER_VECT_TAB_ADDRESS` 和 `VECT_TAB_OFFSET=0x10200U` 与链接分区配套。角色标记、Flash 边界、数据块和 CAN ID 的定义见 [update.h](update.h)。构建配置集中在 [platformio.ini](platformio.ini)。
