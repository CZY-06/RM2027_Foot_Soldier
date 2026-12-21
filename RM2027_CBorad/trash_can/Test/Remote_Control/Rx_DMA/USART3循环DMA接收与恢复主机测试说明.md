# USART3 循环 DMA 接收、回绕与恢复主机回归

本目录用 HAL 替身驱动真实 `RC_Control.c`、DT7/ET08 解码和 `Remote_Control_test.c` 输入映射。`test_rc_dma.c` 模拟 DMA 环进度、IDLE、HT、TC、传输覆盖和异步错误恢复，`stm32f4xx_hal.h` 提供最小接口。

| 用例 | 覆盖情形 |
| --- | --- |
| `et08` | 环尾处 IDLE 先于 TC、重复位置不重复解码、HT 连续流与分段、残帧、坏尾部、FrameLost、failsafe、超时和时间戳回绕 |
| `dt7` | 启动时舍弃首个可能残缺批次，HT/TC 后等到 IDLE 再解码，经 DMA 回绕、畸形批次和多帧批次 |
| `recover` | 事件队列满、覆盖、错误使输入立即失效、异步终止、重挂接失败退避、重启后接收，以及统计保留 |
| `overwrite` | 复制前后 DMA 追上已读区域，旧数据丢弃，下一完整帧恢复 |
| `normal` | 原 Normal 模式批次拆帧、畸形批次计数与续接 |

在工程根目录执行 `bash trash_can/Test/Remote_Control/run_host_tests.sh`。脚本以 GCC 严格警告和地址、未定义行为检查构建 DMA 回归。模拟参数在 `test_rc_dma.c`，实际接收的容量、超时和 CubeIDE 配置见 [遥控输入接口](../../../../RC_Control_Computation/遥控输入接口与配置说明.md)。
