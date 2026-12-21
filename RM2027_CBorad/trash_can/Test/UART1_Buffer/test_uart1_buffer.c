/**
  * @file    test_uart1_buffer.c
  * @brief   验证真实 UART1 环形缓冲的容量、报文原子性、错误与回绕。
  */
#include "Common/Uart1_Buffer.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

Test_USART_TypeDef test_usart1;
static UART_HandleTypeDef uart = {.Instance = USART1};
static uint8_t expected[UART1_TX_CAPACITY];
uint32_t HAL_GetTick(void) { return 0U; }

static void Receive(uint8_t byte, uint32_t error)
{
  USART1->DR = byte;
  USART1->SR = USART_SR_RXNE | error;
  Uart1_Buffer_IRQHandler();
  USART1->SR = 0U;
}

static void Transmit(const uint8_t *bytes, unsigned count)
{
  for (unsigned i = 0U; i < count; i++)
  {
    assert(USART1->CR1 & USART_CR1_TXEIE);
    USART1->SR = USART_SR_TXE;
    Uart1_Buffer_IRQHandler();
    assert(USART1->DR == bytes[i]);
  }
  USART1->SR = 0U;
}

int main(void)
{
  uint8_t byte;
  bool error;
  Uart1_BufferStats stats;
  assert(!Uart1_Buffer_ReadByte(&byte, &error));
  assert(!Uart1_Buffer_WriteString("before init"));
  assert(Uart1_Buffer_Init(NULL) == HAL_ERROR);
  USART_TypeDef other = {0};
  UART_HandleTypeDef wrong = {.Instance = &other};
  assert(Uart1_Buffer_Init(&wrong) == HAL_ERROR);
  wrong.Instance = USART1;
  wrong.hdmarx = &wrong;
  assert(Uart1_Buffer_Init(&wrong) == HAL_ERROR);
  assert(Uart1_Buffer_Init(&uart) == HAL_OK);
  assert(Uart1_Buffer_Init(&uart) == HAL_ERROR);
  assert((USART1->CR1 & (USART_CR1_RXNEIE | USART_CR1_PEIE)) ==
      (USART_CR1_RXNEIE | USART_CR1_PEIE));
  assert(USART1->CR3 & USART_CR3_EIE);

  /* 多轮 head/tail 回绕，每次消费后保持顺序。 */
  for (unsigned round = 0U; round < 5U; round++)
  {
    for (unsigned i = 0U; i < 200U; i++) Receive((uint8_t)i, 0U);
    for (unsigned i = 0U; i < 200U; i++)
    {
      assert(Uart1_Buffer_ReadByte(&byte, &error) && !error && byte == (uint8_t)i);
    }
    assert(!Uart1_Buffer_ReadByte(&byte, &error));
  }
  const uint32_t errors[] = {USART_SR_ORE, USART_SR_FE, USART_SR_NE, USART_SR_PE};
  for (unsigned i = 0U; i < 4U; i++)
  {
    Receive('X', errors[i]);
    assert(Uart1_Buffer_ReadByte(&byte, &error) && error && byte == 'X');
  }
  USART1->SR = USART_SR_ORE;
  Uart1_Buffer_IRQHandler();
  USART1->SR = 0U;
  assert(Uart1_Buffer_ReadByte(&byte, &error) && error);

  /* 溢出丢弃残缺队列，报告一次失同步事件，再接受完整新报文。 */
  for (unsigned i = 0U; i < UART1_RX_CAPACITY; i++) Receive((uint8_t)i, 0U);
  Uart1_Buffer_GetStats(&stats);
  assert(stats.RxPending == UART1_RX_CAPACITY - 1U && stats.RxOverflow == 1U);
  assert(Uart1_Buffer_ReadByte(&byte, &error) && error);
  assert(!Uart1_Buffer_ReadByte(&byte, &error));
  Receive('A', 0U); Receive('B', USART_SR_FE); Receive('C', 0U);
  uint8_t data[3];
  uint16_t errorCount;
  assert(Uart1_Buffer_ReadBytes(data, sizeof(data), &errorCount) == 2U);
  assert(errorCount == 1U && data[0] == 'A' && data[1] == 'C');
  assert(Uart1_Buffer_ReadBytes(NULL, 2U, &errorCount) == 0U && errorCount == 0U);
  assert(!Uart1_Buffer_ReadByte(NULL, &error));
  assert(!Uart1_Buffer_ReadByte(&byte, NULL));

  assert(Uart1_Buffer_Write(NULL, 0U));
  for (unsigned i = 0U; i < sizeof(expected); i++) expected[i] = (uint8_t)i;
  assert(Uart1_Buffer_Write(expected, 3000U));
  assert(Uart1_Buffer_Write(expected + 3000U, 1095U));
  assert(!Uart1_Buffer_Write(expected, 1U));
  Uart1_Buffer_GetStats(&stats);
  assert(stats.TxPending == 4095U && stats.TxDroppedFrames == 1U && stats.TxOverflow == 1U);
  Transmit(expected, 3000U);
  /* 队列尾还保留 1095 字节，新报文跨发送环边界复制。 */
  assert(Uart1_Buffer_Write(expected, 3000U));
  Transmit(expected + 3000U, 1095U);
  Transmit(expected, 3000U);
  assert((USART1->CR1 & USART_CR1_TXEIE) == 0U);
  assert(Uart1_Buffer_WriteString("SYS\r\n"));
  assert(Uart1_Buffer_WriteString("IMU\r\n"));
  Transmit((const uint8_t *)"SYS\r\nIMU\r\n", 10U);
  assert(!Uart1_Buffer_Write(expected, UART1_TX_CAPACITY));
  assert(!Uart1_Buffer_Write(NULL, 1U));
  Uart1_Buffer_GetStats(&stats);
  assert(stats.TxPending == 0U && stats.TxBytes == 7105U);
  assert(stats.TxDroppedFrames == 3U && stats.TxOverflow == 2U);
  assert(stats.HardwareErrors == 6U && stats.RxErrors == 7U);
  Uart1_Buffer_GetStats(NULL);
  puts("UART1 buffer: init, RX/TX wrap, byte order, complete-frame enqueue, full queues and hardware/software errors PASS");
  return 0;
}
