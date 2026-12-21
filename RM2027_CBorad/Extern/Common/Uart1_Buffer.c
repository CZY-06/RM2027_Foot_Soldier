/**
  * @file    Uart1_Buffer.c
  * @brief   UART1 中断环形收发，完整报文入队，控制任务消费接收事件。
  */
#include "Uart1_Buffer.h"
#include <string.h>

typedef struct
{
  uint8_t Byte;                         /*!< 接收到的字节，无 RXNE 的错误事件使用零。 */
  bool Error;                           /*!< 本事件表示硬件错误或接收环溢出。 */
} Uart1_RxEntry;

static UART_HandleTypeDef *port;
static volatile Uart1_RxEntry rxBuffer[UART1_RX_CAPACITY];
static volatile uint16_t rxHead, rxTail;
static uint8_t txBuffer[UART1_TX_CAPACITY];
static volatile uint16_t txHead, txTail;
static volatile bool rxOverflow;
static volatile Uart1_BufferStats counters;

/** @brief 初始化已配置为 115200、8-N-1 的 USART1，NVIC 优先级和使能由 CubeIDE 配置。 */
HAL_StatusTypeDef Uart1_Buffer_Init(UART_HandleTypeDef *uart)
{
  if (port != NULL || uart == NULL || uart->Instance != USART1 ||
      uart->hdmarx != NULL || uart->hdmatx != NULL) return HAL_ERROR;
  uint32_t irq = __get_PRIMASK();
  __disable_irq();
  USART_TypeDef *instance = uart->Instance;
  instance->CR1 &= ~(USART_CR1_TXEIE | USART_CR1_RXNEIE | USART_CR1_PEIE);
  instance->CR3 &= ~USART_CR3_EIE;
  volatile uint32_t discard = instance->SR;
  discard = instance->DR;
  (void)discard;
  rxHead = rxTail = txHead = txTail = 0U;
  rxOverflow = false;
  counters = (Uart1_BufferStats){0};
  port = uart;
  instance->CR1 |= USART_CR1_RXNEIE | USART_CR1_PEIE;
  instance->CR3 |= USART_CR3_EIE;
  __set_PRIMASK(irq);
  return HAL_OK;
}

/** @brief 取一个接收事件，溢出时先丢弃残缺队列并报告一次错误。 */
bool Uart1_Buffer_ReadByte(uint8_t *byte, bool *error)
{
  if (byte == NULL || error == NULL || port == NULL) return false;
  uint32_t irq = __get_PRIMASK();
  __disable_irq();
  bool available = rxOverflow || rxHead != rxTail;
  if (rxOverflow)
  {
    rxTail = rxHead;
    rxOverflow = false;
    *byte = 0U;
    *error = true;
  }
  else if (available)
  {
    Uart1_RxEntry entry = rxBuffer[rxTail];
    rxTail = (uint16_t)((rxTail + 1U) % UART1_RX_CAPACITY);
    *byte = entry.Byte;
    *error = entry.Error;
  }
  __set_PRIMASK(irq);
  return available;
}

/** @brief 有界批量读取，错误事件计数后跳过，单次最多消费 capacity 个事件。 */
uint16_t Uart1_Buffer_ReadBytes(uint8_t *bytes, uint16_t capacity, uint16_t *errors)
{
  uint16_t count = 0U, errorCount = 0U;
  if (errors != NULL) *errors = 0U;
  if (bytes == NULL) return 0U;
  for (uint16_t consumed = 0U; consumed < capacity; consumed++)
  {
    uint8_t byte;
    bool error;
    if (!Uart1_Buffer_ReadByte(&byte, &error)) break;
    if (error) errorCount++;
    else bytes[count++] = byte;
  }
  if (errors != NULL) *errors = errorCount;
  return count;
}

/**
  * @brief 完整报文入队，缓冲不足时拒绝整帧并计数。
  * @note 线程调用，单个诊断任务负责所有发送。复制期间保留中断响应，仅发布 head 时关中断。
  */
bool Uart1_Buffer_Write(const uint8_t *data, uint16_t length)
{
  if (port == NULL) return false;
  if (length == 0U) return true;
  uint32_t irq = __get_PRIMASK();
  __disable_irq();
  uint16_t head = txHead, tail = txTail;
  uint16_t used = (uint16_t)((head + UART1_TX_CAPACITY - tail) % UART1_TX_CAPACITY);
  if (data == NULL || length > UART1_TX_CAPACITY - 1U ||
      length > UART1_TX_CAPACITY - 1U - used)
  {
    counters.TxDroppedFrames++;
    if (data != NULL) counters.TxOverflow++;
    __set_PRIMASK(irq);
    return false;
  }
  __set_PRIMASK(irq);
  /* 本工程 UART1 只有诊断任务生产报文，IRQ 仅消费已发布区间。 */
  uint16_t first = UART1_TX_CAPACITY - head;
  if (first > length) first = length;
  memcpy(txBuffer + head, data, first);
  memcpy(txBuffer, data + first, length - first);
  irq = __get_PRIMASK();
  __disable_irq();
  __DMB();
  txHead = (uint16_t)((head + length) % UART1_TX_CAPACITY);
  port->Instance->CR1 |= USART_CR1_TXEIE;
  __set_PRIMASK(irq);
  return true;
}

/** @brief 有界读取 C 字符串并提交完整报文，超过发送环容量返回 false。 */
bool Uart1_Buffer_WriteString(const char *text)
{
  if (text == NULL) return Uart1_Buffer_Write(NULL, 1U);
  uint16_t length = 0U;
  while (length < UART1_TX_CAPACITY && text[length] != '\0') length++;
  return Uart1_Buffer_Write((const uint8_t *)text, length);
}

/** @brief 短临界区读取累计统计和队列深度。 */
void Uart1_Buffer_GetStats(Uart1_BufferStats *out)
{
  if (out == NULL) return;
  uint32_t irq = __get_PRIMASK();
  __disable_irq();
  *out = counters;
  out->RxPending = (uint16_t)((rxHead + UART1_RX_CAPACITY - rxTail) % UART1_RX_CAPACITY);
  out->TxPending = (uint16_t)((txHead + UART1_TX_CAPACITY - txTail) % UART1_TX_CAPACITY);
  __set_PRIMASK(irq);
}

/** @brief USART1 IRQ 入口调用，读取 SR/DR 清错并处理一个 RX 事件与一个 TX 字节。 */
void Uart1_Buffer_IRQHandler(void)
{
  if (port == NULL) return;
  USART_TypeDef *instance = port->Instance;
  uint32_t status = instance->SR;
  uint32_t control = instance->CR1;
  const uint32_t errorMask = USART_SR_PE | USART_SR_FE | USART_SR_NE | USART_SR_ORE;
  if ((status & (USART_SR_RXNE | errorMask)) != 0U)
  {
    uint8_t byte = (uint8_t)instance->DR;
    bool error = (status & errorMask) != 0U;
    if ((status & USART_SR_RXNE) != 0U) counters.RxBytes++;
    if (error)
    {
      counters.HardwareErrors++;
      counters.RxErrors++;
    }
    uint16_t next = (uint16_t)((rxHead + 1U) % UART1_RX_CAPACITY);
    if (next == rxTail)
    {
      counters.RxOverflow++;
      counters.RxErrors++;
      rxOverflow = true;
    }
    else
    {
      rxBuffer[rxHead] = (Uart1_RxEntry){.Byte = byte, .Error = error};
      rxHead = next;
    }
  }
  if ((status & USART_SR_TXE) != 0U && (control & USART_CR1_TXEIE) != 0U)
  {
    if (txHead != txTail)
    {
      instance->DR = txBuffer[txTail];
      txTail = (uint16_t)((txTail + 1U) % UART1_TX_CAPACITY);
      counters.TxBytes++;
    }
    if (txHead == txTail) instance->CR1 &= ~USART_CR1_TXEIE;
  }
}
