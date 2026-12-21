/**
  * @file    Uart1_Buffer.h
  * @brief   UART1 环形收发、错误事件与统计接口。
  */
#ifndef UART1_BUFFER_H
#define UART1_BUFFER_H                  /*!< 防止重复包含。 */

#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

#define UART1_RX_CAPACITY 256U          /*!< 接收环容量，保留一格，最多缓存 255 个字节或错误事件。 */
#define UART1_TX_CAPACITY 4096U         /*!< 发送环容量，保留一格，最多缓存 4095 字节。 */

typedef struct
{
  uint32_t RxBytes;                     /*!< 从硬件 DR 读取的字节累计数，包含有硬件错误的字节。 */
  uint32_t RxErrors;                    /*!< 向控制层报告的硬件或软件丢字节事件数。 */
  uint32_t RxOverflow;                  /*!< 接收环满而丢弃的字节或错误事件数。 */
  uint32_t HardwareErrors;              /*!< USART1 奇偶、噪声、帧错误或 ORE 事件数。 */
  uint32_t TxBytes;                     /*!< 已写入硬件 DR 的字节累计数。 */
  uint32_t TxDroppedFrames;             /*!< 发送环无空间或参数无效而拒绝的完整报文数。 */
  uint32_t TxOverflow;                  /*!< 发送报文超长或空间不足的次数。 */
  uint16_t RxPending;                   /*!< 当前待取的字节或错误事件数。 */
  uint16_t TxPending;                   /*!< 当前待发送字节数。 */
} Uart1_BufferStats;

HAL_StatusTypeDef Uart1_Buffer_Init(UART_HandleTypeDef *uart);
bool Uart1_Buffer_ReadByte(uint8_t *byte, bool *error);
uint16_t Uart1_Buffer_ReadBytes(uint8_t *bytes, uint16_t capacity, uint16_t *errors);
bool Uart1_Buffer_Write(const uint8_t *data, uint16_t length);
bool Uart1_Buffer_WriteString(const char *text);
void Uart1_Buffer_GetStats(Uart1_BufferStats *out);
void Uart1_Buffer_IRQHandler(void);

#endif
