# CAN 发送跟踪与 UART1 环形收发接口

本目录为各机构提供公共通信能力。`CAN_Tx.c/.h` 跟踪 CAN 发送邮箱提交与完成。`Uart1_Buffer.c/.h` 封装 USART1 接收事件环和完整报文发送环，供 1 ms 控制任务与 10 ms 诊断任务调用。

## CAN 接口速查

| 接口 | 参数与功能 |
| --- | --- |
| `TestCAN_Send(can, header, data, request)` | `can` 为已初始化句柄，`header` 为 HAL 帧头，`data` 为 8 字节数据，`request` 为调用者持有的发送记录。提交并跟踪邮箱 |
| `TestCAN_TxPoll()` | 轮询全部请求的完成结果 |
| `TestCAN_Abort(request)` | 中止该发送请求，保留其他请求的调度 |

邮箱满时先检查调用频率、总线占用和待发记录。总线速率与过滤器由 CubeIDE 配置。

## UART1 调用顺序

1. CubeIDE 初始化 USART1 为 PA9 TX、PB7 RX，115200、8-N-1，启用 NVIC，优先级 5 / 0。
2. `main.c` 的 `USER CODE 2` 调用 `Uart1_Buffer_Init(&huart1)`。
3. `stm32f4xx_it.c` 的文件末尾 `USER CODE 1` 提供 `USART1_IRQHandler()`，转交 `Uart1_Buffer_IRQHandler()`。
4. ControlTask 消费接收事件并解释键鼠，DiagnosticsTask 是发送环的唯一生产者。

CubeIDE 的 NVIC → Code generation 中，USART1 行勾选 `Generate Enable in Init`，取消 `Generate IRQ handler`。该选项适配当前存放于 USER CODE 中的中断入口，重新生成后核对只有一个 `USART1_IRQHandler()` 定义。2026 年 12 月 20 日用户手动生成结果已核对，NVIC 和入口均匹配。

## UART1 接口速查

| 接口 | 参数与返回值 | 功能 |
| --- | --- | --- |
| `Uart1_Buffer_Init(uart)` | 已初始化 USART1 句柄。重复初始化、其他串口或已绑定 DMA 返回 HAL_ERROR | 清空队列，开启外设 RXNE、PE 和错误事件。NVIC 由生成代码配置 |
| `Uart1_Buffer_ReadByte(byte, error)` | 两个非空输出指针，有事件返回 true | 读取一个字节或错误事件，`error=true` 时由业务取消残缺命令 |
| `Uart1_Buffer_ReadBytes(bytes, capacity, errors)` | 目标缓冲、最多消费事件数、可选错误计数。返回有效字节数 | 跳过错误事件的有界批量读取 |
| `Uart1_Buffer_Write(data, length)` | 字节指针与长度。整帧可放入返回 true | 立即复制入队，容量不足拒绝整帧并计数。线程调用，由 DiagnosticsTask 统一发送 |
| `Uart1_Buffer_WriteString(text)` | C 字符串，过长拒绝 | 有界检测长度并调用整帧入队 |
| `Uart1_Buffer_GetStats(out)` | 非空统计输出 | 短临界区读取累计计数和队列长度 |
| `Uart1_Buffer_IRQHandler()` | 由 USART1 IRQ 调用 | 读取 SR/DR 清错，收一个事件并发送一个字节 |

```c
/* 初始化阶段，main.c USER CODE 区域。 */
if (Uart1_Buffer_Init(&huart1) != HAL_OK) Error_Handler();

/* 唯一诊断生产者中，字符串已格式化且长度有效。 */
(void)Uart1_Buffer_WriteString("STATUS ready=1\r\n");

/* 控制任务中有界读取，业务自行处理错误。 */
uint8_t byte;
bool error;
if (Uart1_Buffer_ReadByte(&byte, &error))
{
  /* error 为真时撤销当前残缺命令。 */
}
```

发送环的空间检查和 head 发布使用短临界区。长文本复制在中断开启期间完成，IRQ 只读取已发布区间。调用方统一由诊断任务发送，以保证报文的生产顺序。UART1 外设直接访问集中在此模块，各诊断模块只格式化并入队。

接收环满时累计 `RxOverflow` 和错误事件，下一次读取丢弃残缺队列并返回一次错误。键鼠模块随后清空鼠标半帧并释放按键。之后的新报文可重新接收。硬件 PE、FE、NE、ORE 也转换为错误事件，即使 RXNE 为空仍报告。已有急停、释放和超时由业务仲裁维护。

## 参数与日志调试

| 参数或日志 | 当前值或含义 | 什么情况下调整或检查 |
| --- | --- | --- |
| `UART1_RX_CAPACITY` | 256 个事件，实际可用 255 | `u1_rxovf` 增长时，先查控制阻塞和消费预算，再评估扩容 |
| `UART1_TX_CAPACITY` | 4096 字节，实际可用 4095 | `u1_txdrop/txovf` 增长时先降低报告频率或长度，再评估扩容 |
| 键鼠单周期预算 | 64 个事件 / 1 ms | 每秒最多处理 64000 个事件，115200 8-N-1 满速约 11520 字节/s。需要缩短最坏执行时间时调整并测试连发 |
| USART1 波特率 | 115200 | 改速率时同时修改 CubeIDE、串口面板和监视器配置 |
| `u1_rx/rxerr/rxovf/hwerr` | 已读字节、错误、软件溢出、硬件错误累计 | 对照串口接线、参数、输入突发和控制超期 |
| `u1_tx/txdrop/txovf` | 交给 DR 的字节、拒绝报文、容量不足累计 | TX 环为零仍无文本时检查 NVIC、IRQ 入口、发送源和串口线 |
| `u1_rxp/txp` | 当前待处理接收事件 / 待发字节 | 持续增长时核对处理频率和链路吞吐 |

发送队列满时当前报文计数后丢弃，下个报告周期采新状态。JustFloat 与文本由既有构建配置选择，SYS 文本在 JustFloat 构建中关闭。

主机验证执行 `bash trash_can/Test/UART1_Buffer/run_host_tests.sh` 和 `bash trash_can/Test/Remote_Control/run_host_tests.sh`，覆盖环回绕、容量边界、完整报文顺序、硬件错误、溢出恢复、连续鼠标帧、64 字节消费预算和急停。板端连续键鼠与高负载周期仍待实测。
