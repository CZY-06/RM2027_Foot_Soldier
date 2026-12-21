/**
  * @file    RC_Control.c
  * @brief   USART RX DMA 事件、DT7/ET08 切帧与在线状态管理。
  */
#include "RC_Control.h"
#include <string.h>

#define RC_DMA_BYTES 256U                 /*!< 循环 DMA 缓冲，必须为 2 的幂。 */
#define RC_NORMAL_BYTES (2U * ET08_FRAME_BYTES + 1U) /*!< 原 Normal 模式的单次接收长度。 */
#define RC_EVENT_CAPACITY 16U             /*!< 循环 DMA 事件队列槽数，实际可用 15 个。 */
#define RC_RETRY_MS 10U                   /*!< UART/DMA 异常恢复的最短尝试间隔，ms。 */
#define RC_DMA_MASK (RC_DMA_BYTES - 1U)    /*!< 将累计字节位置转换为 DMA 缓冲下标。 */

typedef struct
{
  uint32_t End;                             /*!< 事件包含的最后一字节之后的累计位置。 */
  uint32_t Tick;                            /*!< IRQ 记录的接收时刻，ms。 */
  bool Idle;                                /*!< IDLE 提供一个物理批次边界。 */
} RC_RxEvent;

typedef struct
{
  uint32_t Idle, Half, Full, Errors;         /*!< 中断累计计数，恢复时保留。 */
} RC_DMA_Events;

static RC_InitTypeDef settings;
static RC_StateTypeDef latest;
static bool circular;
static volatile bool restart, queueOverrun;
static volatile RC_DMA_Events events;
static uint8_t buffer[RC_DMA_BYTES];
static RC_RxEvent queue[RC_EVENT_CAPACITY];
static volatile uint8_t head, tail;
static uint32_t completedBytes, queuedEnd, readEnd;
static uint8_t pending[RC_DMA_BYTES];
static uint16_t pendingLength;
static bool dt7Aligned;
static uint32_t lastRecoveryTick;
static bool recoveryAttempted;

static void Offline(void)
{
  latest.Online = false;
  memset(&latest.Input, 0, sizeof(latest.Input));
}

/* DMA 与 USART IRQ 同一抢占级别。清空序号只在 DMA 停止时执行。 */
static void ResetCircular(void)
{
  head = tail = 0U;
  queueOverrun = false;
  completedBytes = queuedEnd = readEnd = 0U;
  pendingLength = 0U;
  dt7Aligned = false;
}

static HAL_StatusTypeDef Arm(void)
{
  HAL_StatusTypeDef status = HAL_UARTEx_ReceiveToIdle_DMA(settings.UART, buffer,
      circular ? RC_DMA_BYTES : RC_NORMAL_BYTES);
  if (status == HAL_OK && !circular) __HAL_DMA_DISABLE_IT(settings.UART->hdmarx, DMA_IT_HT);
  return status;
}

/** @brief 默认 DT7、120 ms 超时。调用者补填 UART 句柄。 */
void RC_StructInit(RC_InitTypeDef *config)
{
  if (config != NULL) *config = (RC_InitTypeDef){.Protocol = RC_DT7, .TimeoutMs = 120U};
}

/** @brief 在 MX_DMA_Init 和 MX_USART3_UART_Init 后调用一次。 */
HAL_StatusTypeDef RC_Init(const RC_InitTypeDef *config)
{
  if (settings.UART != NULL || config == NULL || config->UART == NULL ||
      config->UART->hdmarx == NULL || config->TimeoutMs == 0U ||
      (config->UART->hdmarx->Init.Mode != DMA_NORMAL &&
       config->UART->hdmarx->Init.Mode != DMA_CIRCULAR) ||
      (config->Protocol != RC_DT7 && config->Protocol != RC_ET08)) return HAL_ERROR;

  UART_HandleTypeDef *uart = config->UART;
  uart->Init.BaudRate = 100000U;
  uart->Init.WordLength = UART_WORDLENGTH_9B;
  uart->Init.StopBits = config->Protocol == RC_DT7 ? UART_STOPBITS_1 : UART_STOPBITS_2;
  uart->Init.Parity = UART_PARITY_EVEN;
  uart->Init.Mode = UART_MODE_RX;
  if (HAL_UART_Init(uart) != HAL_OK) return HAL_ERROR;
  settings = *config;
  circular = uart->hdmarx->Init.Mode == DMA_CIRCULAR;
  latest = (RC_StateTypeDef){.Protocol = config->Protocol, .DmaCircular = circular};
  uint32_t irq = __get_PRIMASK();
  __disable_irq();
  restart = false;
  recoveryAttempted = false;
  events = (RC_DMA_Events){0};
  ResetCircular();
  HAL_StatusTypeDef status = Arm();
  __set_PRIMASK(irq);
  if (status != HAL_OK) settings.UART = NULL;
  return status;
}

static bool Publish(const uint8_t *frame, unsigned length, uint32_t tick)
{
  if (HAL_GetTick() - tick >= settings.TimeoutMs) return true;
  if (settings.Protocol == RC_DT7)
  {
    if (!DT7_Decode(frame, length, &latest.Input.DT7))
    {
      latest.BadFrames++;
      return false;
    }
  }
  else
  {
    ET08_StateTypeDef decoded;
    if (!ET08_Decode(frame, length, &decoded))
    {
      latest.BadFrames++;
      return false;
    }
    if (decoded.Failsafe)
    {
      latest.Failsafe = true;
      Offline();
      return true;
    }
    if (decoded.FrameLost)
    {
      latest.LostFrames++;
      return true;
    }
    latest.Input.ET08 = decoded;
  }
  latest.Failsafe = false;
  latest.Online = true;
  latest.LastGoodTick = tick;
  latest.GoodFrames++;
  return true;
}

static bool CircularStopped(void)
{
  return circular && (settings.UART->RxState != HAL_UART_STATE_BUSY_RX ||
      settings.UART->hdmarx->State != HAL_DMA_STATE_BUSY);
}

/* 调用者处于串口/DMA 中断或短临界区。DMA 仍在运行，TC 可能在读取 NDTR 期间置位。 */
static bool WritePosition(uint32_t *position)
{
  DMA_HandleTypeDef *dma = settings.UART->hdmarx;
  uint32_t tc = __HAL_DMA_GET_TC_FLAG_INDEX(dma);
  for (unsigned attempt = 0U; attempt < 3U; attempt++)
  {
    bool full = __HAL_DMA_GET_FLAG(dma, tc) != RESET;
    uint32_t remaining = __HAL_DMA_GET_COUNTER(dma);
    if (remaining == 0U || remaining > RC_DMA_BYTES ||
        full != (__HAL_DMA_GET_FLAG(dma, tc) != RESET)) continue;
    /* TC 已置位但 HAL 尚未分发回调时，NDTR 已进入下一圈。 */
    *position = completedBytes + (full ? RC_DMA_BYTES : 0U) + RC_DMA_BYTES - remaining;
    return true;
  }
  return false;
}

static void QueueEvent(uint32_t end, uint32_t tick, bool idle)
{
  uint32_t length = end - queuedEnd;
  /* IDLE 可能先报告同一个位置，迟到的 HT/TC 只记事件计数。 */
  if (length == 0U && !idle) return;
  if (length > RC_DMA_BYTES && queuedEnd - end <= RC_DMA_BYTES && !idle) return;
  uint8_t next = (uint8_t)((head + 1U) % RC_EVENT_CAPACITY);
  if (length > RC_DMA_BYTES || next == tail)
  {
    queueOverrun = true;
    return;
  }
  queue[head] = (RC_RxEvent){.End = end, .Tick = tick, .Idle = idle};
  queuedEnd = end;
  __DMB();
  head = next;
}

/** @brief Circular 仅登记边界和时间，正常收帧期间保持 DMA 运行。 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *uart, uint16_t size)
{
  if (uart != settings.UART) return;
  HAL_UART_RxEventTypeTypeDef type = HAL_UARTEx_GetRxEventType(uart);
  uint32_t tick = HAL_GetTick();
  if (type == HAL_UART_RXEVENT_HT) events.Half++;
  else if (type == HAL_UART_RXEVENT_TC) events.Full++;
  else events.Idle++;

  if (circular)
  {
    if (type == HAL_UART_RXEVENT_TC) completedBytes += RC_DMA_BYTES;
    if (restart || queueOverrun) return;
    if (type == HAL_UART_RXEVENT_HT) QueueEvent(completedBytes + RC_DMA_BYTES / 2U, tick, false);
    else if (type == HAL_UART_RXEVENT_TC) QueueEvent(completedBytes, tick, false);
    else
    {
      uint32_t writer;
      if (size != 0U && size <= RC_DMA_BYTES && WritePosition(&writer))
        QueueEvent(writer - ((writer - size) & RC_DMA_MASK), tick, true);
      else
        queueOverrun = true;
    }
    return;
  }

  /* 保留旧 Normal 配置的 IDLE 分批与立即续接行为。 */
  if (restart || type == HAL_UART_RXEVENT_HT) return;
  unsigned length = settings.Protocol == RC_DT7 ? DT7_FRAME_BYTES : ET08_FRAME_BYTES;
  if (size == 0U || size > RC_NORMAL_BYTES || size % length != 0U)
    latest.BadFrames++;
  else
    for (unsigned pos = 0U; pos < size; pos += length) Publish(buffer + pos, length, tick);
  if (Arm() != HAL_OK) restart = true;
}

/** @brief 错误由 IRQ 标记，控制任务失效快照并执行恢复。 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
  if (uart != settings.UART) return;
  events.Errors++;
  restart = true;
}

static void DecodeCircular(const uint8_t *bytes, unsigned length, const RC_RxEvent *event)
{
  if (HAL_GetTick() - event->Tick >= settings.TimeoutMs)
  {
    pendingLength = 0U;
    dt7Aligned = event->Idle;
    return;
  }

  if (settings.Protocol == RC_DT7)
  {
    /* DBUS 没有固定帧头。启动或失步后先等到下一个 IDLE，再收完整批次。 */
    if (!dt7Aligned)
    {
      dt7Aligned = event->Idle;
      return;
    }
    if (pendingLength + length > sizeof(pending))
    {
      latest.BadFrames++;
      pendingLength = 0U;
      dt7Aligned = event->Idle;
      return;
    }
    memcpy(pending + pendingLength, bytes, length);
    pendingLength += length;
    if (!event->Idle) return;
    if (pendingLength % DT7_FRAME_BYTES != 0U) latest.BadFrames++;
    else
      for (unsigned pos = 0U; pos < pendingLength; pos += DT7_FRAME_BYTES)
        Publish(pending + pos, DT7_FRAME_BYTES, event->Tick);
    pendingLength = 0U;
    return;
  }

  for (unsigned pos = 0U; pos < length; pos++)
  {
    if (pendingLength == 0U && bytes[pos] != 0x0FU) continue;
    pending[pendingLength++] = bytes[pos];
    if (pendingLength == ET08_FRAME_BYTES)
    {
      /* 只尝试一遍解码，失败时保留候选帧头处的最短后缀。 */
      if (!Publish(pending, ET08_FRAME_BYTES, event->Tick))
      {
        unsigned next = 1U;
        while (next < ET08_FRAME_BYTES && pending[next] != 0x0FU) next++;
        pendingLength = ET08_FRAME_BYTES - next;
        memmove(pending, pending + next, pendingLength);
      }
      else pendingLength = 0U;
    }
  }
  if (event->Idle && pendingLength != 0U)
  {
    latest.BadFrames++;
    pendingLength = 0U;
  }
}

/* 放弃被覆盖的区间，记录失步并等待下一份完整数据，DMA 继续运行。 */
static void DropCircular(uint32_t writer)
{
  readEnd = queuedEnd = writer;
  tail = head;
  pendingLength = 0U;
  dt7Aligned = false;
  latest.RxOverruns++;
  Offline();
  queueOverrun = false;
}

static void PollCircular(void)
{
  uint8_t bytes[RC_DMA_BYTES];
  /* 一轮至多消费队列容量，单轮复制的有效字节数由 DMA 环限制。 */
  for (unsigned count = 0U; count < RC_EVENT_CAPACITY; count++)
  {
    uint32_t irq = __get_PRIMASK(), writer;
    __disable_irq();
    if (restart || CircularStopped() || !WritePosition(&writer))
    {
      __set_PRIMASK(irq);
      return;
    }
    if (queueOverrun || writer - readEnd > RC_DMA_BYTES)
    {
      DropCircular(writer);
      __set_PRIMASK(irq);
      return;
    }
    if (tail == head)
    {
      __set_PRIMASK(irq);
      return;
    }
    RC_RxEvent event = queue[tail];
    unsigned length = event.End - readEnd;
    if (length > writer - readEnd)
    {
      DropCircular(writer);
      __set_PRIMASK(irq);
      return;
    }
    __set_PRIMASK(irq);
    unsigned start = readEnd & RC_DMA_MASK;
    unsigned first = RC_DMA_BYTES - start;
    if (first > length) first = length;
    memcpy(bytes, buffer + start, first);
    memcpy(bytes + first, buffer, length - first);
    __DMB();

    /* IRQ 可以抢占复制，DMA 也在写入。复制后再确认源字节未被覆盖。 */
    __disable_irq();
    if (restart || CircularStopped() || !WritePosition(&writer))
    {
      __set_PRIMASK(irq);
      return;
    }
    if (queueOverrun || writer - readEnd > RC_DMA_BYTES)
    {
      DropCircular(writer);
      __set_PRIMASK(irq);
      return;
    }
    tail = (uint8_t)((tail + 1U) % RC_EVENT_CAPACITY);
    readEnd = event.End;
    __set_PRIMASK(irq);
    DecodeCircular(bytes, length, &event);
  }
}

static void Recover(uint32_t now)
{
  UART_HandleTypeDef *uart = settings.UART;
  Offline();
  if (recoveryAttempted && now - lastRecoveryTick < RC_RETRY_MS) return;
  uint32_t irq = __get_PRIMASK();
  __disable_irq();
  if (uart->hdmarx->State == HAL_DMA_STATE_ABORT)
  {
    __set_PRIMASK(irq);
    return;
  }
  lastRecoveryTick = now;
  recoveryAttempted = true;

  /* AbortReceive_IT 只提交停止请求。恢复 IRQ 后允许 HAL 完成停止。 */
  (void)HAL_UART_AbortReceive_IT(uart);
  if (uart->RxState == HAL_UART_STATE_READY && uart->hdmarx->State == HAL_DMA_STATE_READY)
  {
    ResetCircular();
    restart = Arm() != HAL_OK;
    if (restart) latest.DmaRestartFailures++;
    else latest.DmaRestarts++;
  }
  __set_PRIMASK(irq);
}

/** @brief 控制任务消费 DMA 事件、撤销过期输入及恢复异常接收。 */
void RC_Poll(void)
{
  if (settings.UART == NULL) return;
  uint32_t now = HAL_GetTick();
  if (restart || CircularStopped())
  {
    restart = true;
    Recover(now);
    return;
  }
  if (circular) PollCircular();

  uint32_t irq = __get_PRIMASK();
  __disable_irq();
  if (latest.Online && HAL_GetTick() - latest.LastGoodTick >= settings.TimeoutMs) Offline();
  __set_PRIMASK(irq);
}

/** @brief 复制一致快照，保留 DMA 统计。离线或等待恢复时清空输入。 */
bool RC_Read(RC_StateTypeDef *state)
{
  if (state == NULL || settings.UART == NULL) return false;
  uint32_t irq = __get_PRIMASK();
  __disable_irq();
  *state = latest;
  state->UartErrors = events.Errors;
  state->DmaIdleEvents = events.Idle;
  state->DmaHalfEvents = events.Half;
  state->DmaFullEvents = events.Full;
  bool invalid = restart || queueOverrun || CircularStopped() ||
      HAL_GetTick() - state->LastGoodTick >= settings.TimeoutMs;
  __set_PRIMASK(irq);
  if (invalid)
  {
    state->Online = false;
    memset(&state->Input, 0, sizeof(state->Input));
  }
  return state->Online;
}
