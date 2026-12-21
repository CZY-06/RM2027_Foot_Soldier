# UART1 环形收发主机回归

本目录测试实际 `Extern/Common/Uart1_Buffer.c`。`test_uart1_buffer.c` 使用模拟 USART1 寄存器送入字节和错误，并检查发送顺序。`run_host_tests.sh` 以严格警告和地址、未定义行为检查构建执行。

在工程根目录执行 `bash trash_can/Test/UART1_Buffer/run_host_tests.sh`。可执行文件位于 `.pio/host-uart1-buffer/`，通过标准为退出码零并显示 PASS。

| 检查范围 | 通过要求 |
| --- | --- |
| 初始化参数 | 空指针、其他外设、DMA 占用和重复初始化返回错误 |
| RX 容量与回绕 | 多轮 200 字节队列保持顺序，255 事件上限和第 256 事件溢出可恢复 |
| RX 硬件错误 | PE、FE、NE、ORE 和无 RXNE 的 ORE 都报告错误 |
| TX 完整报文 | 4095 字节上限，空间不足整帧拒绝，跨环边界复制后字节完全一致 |
| 统计 | 各累计计数和当前队列深度与实际操作一致 |
| 键鼠接入 | 另运行 `bash trash_can/Test/Remote_Control/run_host_tests.sh`，验证连续鼠标帧、错误后释放、64 字节预算及急停 |

接口参数、容量调整和 CubeIDE 的 NVIC 设置见 [公共通信指南](../../../Extern/Common/CAN发送与UART1环形缓冲接口及调参说明.md)。板端测试应在持续鼠标输入与日志输出期间记录 `SYS u1_*` 和控制周期，再按模块测试流程回归急停和失联。
