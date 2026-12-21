/**
  * @file    test_rc_dma.c
  * @brief   以模拟 USART3/DMA 事件驱动实际接收、解码和输入映射。
  */
#include "Remote_Control_test.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static DMA_HandleTypeDef dma;
static UART_HandleTypeDef uart = {.hdmarx = &dma};
static uint8_t *rx;
static uint16_t capacity, pos;
static uint32_t tick;
static unsigned armCalls, abortCalls, counterCalls;
static bool failArm, holdTc, advanceDuringCopy;
static unsigned pendingFull;

uint32_t HAL_GetTick(void) { return tick; }

HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef *handle)
{
  assert(handle == &uart && uart.Init.BaudRate == 100000U);
  assert(uart.Init.Parity == UART_PARITY_EVEN && uart.Init.WordLength == UART_WORDLENGTH_9B);
  assert(uart.Init.Mode == UART_MODE_RX);
  uart.RxState = HAL_UART_STATE_READY;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *handle, uint8_t *data, uint16_t size)
{
  assert(handle == &uart && uart.RxState == HAL_UART_STATE_READY && dma.State == HAL_DMA_STATE_READY);
  armCalls++;
  if (failArm) return HAL_ERROR;
  rx = data;
  capacity = size;
  pos = 0U;
  pendingFull = 0U;
  dma.Remaining = size;
  dma.HalfEnabled = true;
  dma.TcPending = false;
  uart.RxState = HAL_UART_STATE_BUSY_RX;
  dma.State = HAL_DMA_STATE_BUSY;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_AbortReceive_IT(UART_HandleTypeDef *handle)
{
  assert(handle == &uart && dma.State != HAL_DMA_STATE_ABORT);
  abortCalls++;
  if (dma.State == HAL_DMA_STATE_BUSY) dma.State = HAL_DMA_STATE_ABORT;
  else uart.RxState = HAL_UART_STATE_READY;
  return HAL_OK;
}

HAL_UART_RxEventTypeTypeDef HAL_UARTEx_GetRxEventType(UART_HandleTypeDef *handle)
{
  return handle->Event;
}

static void Event(HAL_UART_RxEventTypeTypeDef type, uint16_t size)
{
  uart.Event = type;
  if (dma.Init.Mode == DMA_NORMAL && type != HAL_UART_RXEVENT_HT)
  {
    uart.RxState = HAL_UART_STATE_READY;
    dma.State = HAL_DMA_STATE_READY;
  }
  HAL_UARTEx_RxEventCallback(&uart, size);
}

static void ServiceTc(void)
{
  assert(dma.TcPending && pendingFull == 1U);
  dma.TcPending = false;
  pendingFull = 0U;
  Event(HAL_UART_RXEVENT_TC, capacity);
}

static void Feed(const uint8_t *data, unsigned length)
{
  assert(dma.State == HAL_DMA_STATE_BUSY);
  for (unsigned i = 0; i < length; i++)
  {
    rx[pos++] = data[i];
    dma.Remaining = capacity - pos;
    if (pos == capacity / 2U && dma.HalfEnabled) Event(HAL_UART_RXEVENT_HT, pos);
    if (pos == capacity)
    {
      if (dma.Init.Mode == DMA_NORMAL)
      {
        assert(i + 1U == length);
        Event(HAL_UART_RXEVENT_TC, capacity);
        return;
      }
      pos = 0U;
      dma.Remaining = capacity;
      dma.TcPending = true;
      pendingFull++;
      if (!holdTc) ServiceTc();
    }
  }
}

uint16_t TestReadDmaCounter(DMA_HandleTypeDef *handle)
{
  assert(handle == &dma);
  counterCalls++;
  if (advanceDuringCopy && counterCalls == 2U)
  {
    /* 复制后首次读取 NDTR 时，模拟 DMA 已追上被复制的区间。 */
    advanceDuringCopy = false;
    holdTc = true; /* 模拟短临界区内 TC 待处理。 */
    for (unsigned i = 0; i < 232U; i++)
    {
      rx[pos++] = 0xAAU;
      if (pos == capacity)
      {
        pos = 0U;
        dma.TcPending = true;
        pendingFull++;
      }
    }
    dma.Remaining = capacity - pos;
  }
  return dma.Remaining;
}

static void Idle(void)
{
  Event(HAL_UART_RXEVENT_IDLE, pos == 0U ? capacity : pos);
}

static void Et08Frame(uint8_t *data, unsigned leftY, uint8_t flags)
{
  memset(data, 0, ET08_FRAME_BYTES);
  data[0] = 0x0FU;
  uint16_t channels[16];
  for (unsigned i = 0U; i < 16U; i++) channels[i] = 1024U;
  channels[2] = (uint16_t)leftY;
  channels[4] = 1896U;
  channels[5] = 1493U;
  for (unsigned channel = 0U; channel < 16U; channel++)
    for (unsigned bit = 0U; bit < 11U; bit++)
      if (channels[channel] & (1U << bit))
      {
        unsigned offset = channel * 11U + bit;
        data[1U + offset / 8U] |= (uint8_t)(1U << (offset % 8U));
      }
  data[23] = flags;
}

static void Dt7Frame(uint8_t *data, unsigned leftY)
{
  memset(data, 0, DT7_FRAME_BYTES);
  uint64_t channels = 1024ULL | (1024ULL << 11U) | (1024ULL << 22U) |
      ((uint64_t)leftY << 33U) | (5ULL << 44U);
  for (unsigned i = 0U; i < 6U; i++) data[i] = (uint8_t)(channels >> (i * 8U));
  data[17] = 4U;
}

static RC_StateTypeDef Read(bool online)
{
  RC_StateTypeDef state;
  assert(RC_Read(&state) == online);
  assert(state.Online == online);
  return state;
}

static void Init(uint32_t mode, RC_Protocol protocol)
{
  dma.Init.Mode = mode;
  tick = 1U;
  assert(RemoteControlTest_Init(&uart, protocol) == HAL_OK);
  assert(uart.Init.StopBits == (protocol == RC_ET08 ? UART_STOPBITS_2 : UART_STOPBITS_1));
  assert(capacity == (mode == DMA_CIRCULAR ? 256U : 51U));
  assert(dma.HalfEnabled == (mode == DMA_CIRCULAR));
  assert(Read(false).DmaCircular == (mode == DMA_CIRCULAR));
}

static void TestCircularEt08(void)
{
  Init(DMA_CIRCULAR, RC_ET08);
  uint8_t frame[ET08_FRAME_BYTES], noise[6] = {1U, 2U, 3U, 4U, 5U, 6U};
  Et08Frame(frame, 1500U, 0U);
  Feed(noise, sizeof(noise));
  /* 第十帧恰好结束于 DMA 环尾。模拟 UART 的 IDLE 先于 DMA TC 分发。 */
  for (unsigned i = 0U; i < 10U; i++)
  {
    tick += 14U;
    holdTc = i == 9U;
    Feed(frame, sizeof(frame));
    Idle();
    assert(Read(i != 0U).GoodFrames == i); /* IRQ 只登记，任务才发布。 */
    RemoteControlTest_Poll();
    assert(Read(true).GoodFrames == i + 1U);
  }
  ServiceTc();
  holdTc = false;
  RC_Poll();
  RC_StateTypeDef state = Read(true);
  assert(state.DmaHalfEvents == 1U && state.DmaFullEvents == 1U && state.DmaIdleEvents == 10U);
  assert(state.GoodFrames == 10U && state.BadFrames == 0U && state.DmaRestarts == 0U);
  assert(state.Input.ET08.LeftY == 476 && armCalls == 1U && abortCalls == 0U);
  RemoteControlTest_InputTypeDef input;
  assert(RemoteControlTest_Read(&input) && input.Forward > 0.69f && input.Forward < 0.70f);

  /* 连续流没有 IDLE 时由 HT 推进。最后一个部分帧等 IDLE 补齐。 */
  for (unsigned i = 0U; i < 6U; i++) Feed(frame, sizeof(frame));
  RC_Poll();
  assert(Read(true).GoodFrames == 15U);
  Idle();
  RC_Poll();
  assert(Read(true).GoodFrames == 16U);

  /* 错误尾部与中断的帧都要丢弃，下一完整帧能恢复。 */
  frame[24] = 1U;
  Feed(frame, sizeof(frame));
  Idle();
  RC_Poll();
  assert(Read(true).BadFrames >= 1U && Read(true).GoodFrames == 16U);
  Et08Frame(frame, 1600U, 0U);
  Feed(frame, 10U);
  Idle();
  RC_Poll();
  Feed(frame, sizeof(frame));
  Idle();
  RC_Poll();
  assert(Read(true).GoodFrames == 17U && Read(true).Input.ET08.LeftY == 576);

  /* 丢帧不覆盖控制快照、不刷新时效。failsafe 优先于丢帧。 */
  uint32_t lastGood = Read(true).LastGoodTick;
  tick++;
  Et08Frame(frame, 1700U, 4U);
  Feed(frame, sizeof(frame));
  Idle();
  RC_Poll();
  state = Read(true);
  assert(state.LastGoodTick == lastGood && state.LostFrames == 1U && state.Input.ET08.LeftY == 576);
  Et08Frame(frame, 1700U, 12U);
  Feed(frame, sizeof(frame));
  Idle();
  RC_Poll();
  state = Read(false);
  assert(state.Failsafe && state.LostFrames == 1U && state.Input.ET08.LeftY == 0);
  Et08Frame(frame, 1500U, 0U);
  Feed(frame, sizeof(frame));
  Idle();
  RC_Poll();
  assert(!Read(true).Failsafe);
  tick += 200U;
  assert(Read(false).Input.ET08.LeftY == 0);

  /* 一帧在 IRQ 处记录既有时间，任务晚于超时才处理时不可复活。 */
  tick = UINT32_MAX - 99U;
  Feed(frame, sizeof(frame));
  Idle();
  tick += 200U;
  RC_Poll();
  assert(Read(false).GoodFrames == 18U);
}

static void TestCircularDt7(void)
{
  Init(DMA_CIRCULAR, RC_DT7);
  uint8_t frame[DT7_FRAME_BYTES];
  Dt7Frame(frame, 1100U);
  /* 首段可能从帧中开始，必须先以 IDLE 建立对齐。 */
  Feed(frame + 6U, 12U);
  Idle();
  RC_Poll();
  assert(Read(false).GoodFrames == 0U);
  for (unsigned i = 0U; i < 16U; i++)
  {
    tick += 7U;
    Feed(frame, sizeof(frame));
    RC_Poll();
    assert(Read(i != 0U).GoodFrames == i); /* HT/TC不能抢先判定 DBUS 边界。 */
    Idle();
    RC_Poll();
    assert(Read(true).GoodFrames == i + 1U);
  }
  assert(Read(true).DmaFullEvents == 1U && Read(true).Input.DT7.LeftY == 76);
  Feed(frame, 5U);
  Idle();
  RC_Poll();
  assert(Read(true).BadFrames == 1U);
  Feed(frame, sizeof(frame));
  Feed(frame, sizeof(frame));
  Idle();
  RC_Poll();
  assert(Read(true).GoodFrames == 18U);
  assert(armCalls == 1U);
}

static void TestRecovery(void)
{
  Init(DMA_CIRCULAR, RC_ET08);
  uint8_t frame[ET08_FRAME_BYTES];
  Et08Frame(frame, 1500U, 0U);
  Feed(frame, sizeof(frame));
  Idle();
  RC_Poll();
  assert(Read(true).GoodFrames == 1U);

  /* 队列溢出必须先失效输入，丢弃旧数据，不停 DMA。 */
  for (unsigned i = 0U; i < 16U; i++)
  {
    Feed(frame, 1U);
    Idle();
  }
  assert(Read(false).Input.ET08.LeftY == 0);
  RC_Poll();
  assert(Read(false).RxOverruns == 1U && armCalls == 1U);
  Feed(frame, sizeof(frame));
  Idle();
  RC_Poll();
  assert(Read(true).GoodFrames == 2U);

  /* 覆盖触发时没有把新环内容当成原始帧。 */
  for (unsigned i = 0U; i < 11U; i++) Feed(frame, sizeof(frame));
  RC_Poll();
  assert(Read(false).RxOverruns == 2U && Read(false).GoodFrames == 2U);

  Feed(frame, sizeof(frame));
  Idle();
  UART_HandleTypeDef other = {0};
  HAL_UART_ErrorCallback(&other);
  assert(Read(false).UartErrors == 0U);
  HAL_UART_ErrorCallback(&uart);
  assert(Read(false).UartErrors == 1U);
  RC_Poll();
  assert(abortCalls == 1U && dma.State == HAL_DMA_STATE_ABORT && armCalls == 1U);
  tick += 20U;
  RC_Poll();
  assert(abortCalls == 1U && armCalls == 1U);
  dma.State = HAL_DMA_STATE_READY;
  uart.RxState = HAL_UART_STATE_READY;
  failArm = true;
  RC_Poll();
  assert(Read(false).DmaRestartFailures == 1U && armCalls == 2U);
  RC_Poll();
  assert(armCalls == 2U);
  tick += 10U;
  failArm = false;
  RC_Poll();
  assert(Read(false).DmaRestarts == 1U && armCalls == 3U);
  assert(Read(false).GoodFrames == 2U && Read(false).RxOverruns == 2U);
  Feed(frame, sizeof(frame));
  Idle();
  RC_Poll();
  assert(Read(true).GoodFrames == 3U && Read(true).DmaRestarts == 1U);

  /* HAL 开始异步错误终止后，ErrorCallback 可能尚未执行。 */
  dma.State = HAL_DMA_STATE_ABORT;
  uart.RxState = HAL_UART_STATE_READY;
  assert(Read(false).Input.ET08.LeftY == 0);
  tick += 10U;
  RC_Poll();
  assert(armCalls == 3U);
  HAL_UART_ErrorCallback(&uart);
  dma.State = HAL_DMA_STATE_READY;
  RC_Poll();
  assert(Read(false).DmaRestarts == 2U && Read(false).UartErrors == 2U);
}

static void TestOverwriteDuringCopy(void)
{
  Init(DMA_CIRCULAR, RC_ET08);
  uint8_t frame[ET08_FRAME_BYTES];
  Et08Frame(frame, 1500U, 0U);
  Feed(frame, sizeof(frame));
  Idle();
  counterCalls = 0U;
  advanceDuringCopy = true;
  RC_Poll();
  assert(Read(false).GoodFrames == 0U && Read(false).RxOverruns == 1U);
  ServiceTc();
  holdTc = false;
  Feed(frame, sizeof(frame));
  Idle();
  RC_Poll();
  assert(Read(true).GoodFrames == 1U);
}

static void TestNormal(void)
{
  Init(DMA_NORMAL, RC_ET08);
  uint8_t frame[ET08_FRAME_BYTES];
  Et08Frame(frame, 1500U, 0U);
  Feed(frame, sizeof(frame));
  Feed(frame, sizeof(frame));
  Idle();
  assert(Read(true).GoodFrames == 2U && armCalls == 2U);
  Feed(frame, 5U);
  Idle();
  assert(Read(true).BadFrames == 1U && armCalls == 3U);
  for (unsigned i = 0U; i < 51U; i++) Feed(frame, 1U);
  assert(Read(true).DmaFullEvents == 1U && Read(true).BadFrames == 2U && armCalls == 4U);
}

int main(int argc, char **argv)
{
  assert(argc == 2);
  if (strcmp(argv[1], "et08") == 0) TestCircularEt08();
  else if (strcmp(argv[1], "dt7") == 0) TestCircularDt7();
  else if (strcmp(argv[1], "recover") == 0) TestRecovery();
  else if (strcmp(argv[1], "overwrite") == 0) TestOverwriteDuringCopy();
  else if (strcmp(argv[1], "normal") == 0) TestNormal();
  else assert(false);
  printf("USART3 RX DMA %s PASS\n", argv[1]);
  return 0;
}
