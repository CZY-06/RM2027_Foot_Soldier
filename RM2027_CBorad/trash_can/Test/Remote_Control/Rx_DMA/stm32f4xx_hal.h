#ifndef RC_DMA_TEST_HAL_H
#define RC_DMA_TEST_HAL_H

#include <stdbool.h>
#include <stdint.h>

typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY } HAL_StatusTypeDef;
typedef enum { HAL_UART_STATE_READY, HAL_UART_STATE_BUSY_RX } HAL_UART_StateTypeDef;
typedef enum { HAL_DMA_STATE_READY, HAL_DMA_STATE_BUSY, HAL_DMA_STATE_ABORT } HAL_DMA_StateTypeDef;
typedef enum { HAL_UART_RXEVENT_TC, HAL_UART_RXEVENT_HT, HAL_UART_RXEVENT_IDLE } HAL_UART_RxEventTypeTypeDef;

#define RESET 0U
#define DMA_NORMAL 0U
#define DMA_CIRCULAR 1U
#define DMA_IT_HT 4U
#define UART_WORDLENGTH_9B 9U
#define UART_STOPBITS_1 1U
#define UART_STOPBITS_2 2U
#define UART_PARITY_EVEN 2U
#define UART_MODE_RX 1U

typedef struct
{
  struct { uint32_t Mode; } Init;
  HAL_DMA_StateTypeDef State;
  uint16_t Remaining;
  bool TcPending, HalfEnabled;
} DMA_HandleTypeDef;

typedef struct
{
  DMA_HandleTypeDef *hdmarx;
  struct { uint32_t BaudRate, WordLength, StopBits, Parity, Mode; } Init;
  HAL_UART_StateTypeDef RxState;
  HAL_UART_RxEventTypeTypeDef Event;
} UART_HandleTypeDef;

#define __HAL_DMA_GET_TC_FLAG_INDEX(dma) 1U
#define __HAL_DMA_GET_FLAG(dma, flag) ((dma)->TcPending ? (flag) : 0U)
#define __HAL_DMA_GET_COUNTER(dma) TestReadDmaCounter(dma)
#define __HAL_DMA_DISABLE_IT(dma, it) ((dma)->HalfEnabled = false)

static inline uint32_t __get_PRIMASK(void) { return 0U; }
static inline void __disable_irq(void) {}
static inline void __set_PRIMASK(uint32_t irq) { (void)irq; }
static inline void __DMB(void) {}

uint32_t HAL_GetTick(void);
uint16_t TestReadDmaCounter(DMA_HandleTypeDef *dma);
HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef *uart);
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *uart, uint8_t *buffer, uint16_t size);
HAL_StatusTypeDef HAL_UART_AbortReceive_IT(UART_HandleTypeDef *uart);
HAL_UART_RxEventTypeTypeDef HAL_UARTEx_GetRxEventType(UART_HandleTypeDef *uart);
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *uart, uint16_t size);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart);

#endif
