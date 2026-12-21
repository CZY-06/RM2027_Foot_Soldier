/** @file test_remote_bridge.c
  * @brief 验证 D/C 过渡、底盘与云台意图、CAN1 动作帧、失联及急停。
  */
#include "Gimbal/Gimbal_RC_Bridge.h"
#include "Common/Uart1_Buffer.h"
#include <assert.h>
#include <stdio.h>

CAN_TypeDef test_can1;
Test_USART_TypeDef test_usart1;
static CAN_HandleTypeDef bus = {.Instance = CAN1};
static uint32_t now;
static uint8_t lastAction, nextSequence;

uint32_t HAL_GetTick(void) { return now; }
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *can)
{
  assert(can == &bus);
  return 3U;
}
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *can, const CAN_TxHeaderTypeDef *header,
                                       const uint8_t *data, uint32_t *mailbox)
{
  assert(can == &bus && header->StdId == 0x112 && header->DLC == 4U);
  assert(data[0] == 0xA1U && data[1] == nextSequence && (data[1] ^ data[3]) == 0xFFU);
  lastAction = data[2];
  nextSequence++;
  *mailbox = 1U;
  return HAL_OK;
}
static const Lower_ControlTypeDef *Poll(RemoteControlTest_InputTypeDef *input, uint32_t elapsed)
{
  now += elapsed;
  if (test_usart1.SR & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE))
  {
    Uart1_Buffer_IRQHandler();
    test_usart1.SR = 0U;
  }
  LowerMode_Poll(input);
  const Lower_ControlTypeDef *control = LowerControl_Read();
  GimbalRcBridge_Poll(control);
  return control;
}
static void QueueText(const char *text)
{
  while (*text != '\0')
  {
    test_usart1.SR = USART_SR_RXNE;
    test_usart1.DR = (uint8_t)*text++;
    Uart1_Buffer_IRQHandler();
  }
  test_usart1.SR = 0U;
}

int main(void)
{
  RemoteControlTest_InputTypeDef input = {.Receiver = {.Online = true, .Protocol = RC_ET08},
      .SA = 0U, .SB = 2U, .SC = 2U, .SD = 2U};
  UART_HandleTypeDef uart = {.Instance = USART1};
  assert(Uart1_Buffer_Init(&uart) == HAL_OK);
  GimbalRcBridge_Init(&bus);
  input.Turn = -0.25f;
  assert(!Poll(&input, 10U)->Ready);
  assert(!Poll(&input, 60U)->Ready);
  assert(LowerControl_Read()->Turn == 0.0f);
  input.Turn = 0.0f;
  input.Forward = 0.25f;
  assert(!Poll(&input, 10U)->Ready);
  input.Forward = 0.0f;
  input.Left = 0.25f;
  assert(!Poll(&input, 10U)->Ready);
  input.Left = 0.0f;
  Poll(&input, 10U);
  assert(Poll(&input, 60U)->Ready && lastAction == 1U);

  /* B 中/下档都接受正负满杆和小幅转向，回中后立即撤销转向。 */
  const float turnInputs[] = {-1.0f, -0.25f, 0.0f, 0.25f, 1.0f, 0.0f};
  for (uint8_t position = 1U; position <= 2U; ++position)
  {
    input.SB = position;
    for (unsigned i = 0U; i < sizeof(turnInputs) / sizeof(turnInputs[0]); ++i)
    {
      input.Turn = turnInputs[i];
      const Lower_ControlTypeDef *steering = Poll(&input, 10U);
      assert(steering->Ready && !steering->Spin && steering->Turn == input.Turn);
      assert(steering->Forward == 0.0f && steering->Left == 0.0f && steering->Yaw == 0.0f);
    }
  }
  input.Forward = 0.5f;
  input.Turn = -0.25f;
  input.SD = 0U;
  input.Pitch = -0.4f;
  assert(Poll(&input, 10U)->RaiseRequested && lastAction == 2U);
  assert(LowerControl_Read()->Pitch == 0.0f);
  input.SD = input.SC = ET08_SWITCH_UNKNOWN;
  const Lower_ControlTypeDef *control = Poll(&input, 250U);
  assert(control->Ready && lastAction == 2U && control->Forward == 0.5f && control->Turn == input.Turn && control->Yaw == 0.0f);
  assert(control->FeedCount == 0U);
  test_usart1.SR = USART_SR_RXNE;
  test_usart1.DR = 'G';
  Poll(&input, 5U);
  test_usart1.SR = 0U;
  assert(LowerMode_Get() == LOWER_ALL && control->Ready);
  input.SB = 0U;
  Poll(&input, 10U);
  assert(control->Spin && control->Turn == 0.0f);
#if defined(RM2027_DISABLE_YAW)
  assert(control->Yaw == 0.0f);
#else
  assert(control->Yaw == input.Turn);
#endif
  LowerControl_SetUpperState(true, true, true);
  input.SD = 0U;
  input.SB = 1U;
  input.SC = 2U;
  control = Poll(&input, 60U);
  control = Poll(&input, 60U);
  assert(control->FrictionRequested && control->FeedCount == 0U);
  assert(control->Pitch == input.Pitch);
  assert(!control->Spin && control->Turn == input.Turn && control->Yaw == 0.0f);
  uint8_t feedSequence = control->FeedSequence;
  input.SC = 1U;
  control = Poll(&input, 10U);
  assert(control->FeedCount == 0U);
  control = Poll(&input, 60U);
  assert(control->FeedCount == 1U && control->FeedSequence == (uint8_t)(feedSequence + 1U));
  control = Poll(&input, 500U);
  assert(control->FeedCount == 1U && control->FeedSequence == (uint8_t)(feedSequence + 1U));
  input.SC = 0U;
  control = Poll(&input, 10U);
  assert(control->FeedCount == 1U);
  control = Poll(&input, 60U);
  assert(control->FeedCount == 0U && control->FeedSequence == (uint8_t)(feedSequence + 1U));
  input.SB = 0U;
  control = Poll(&input, 10U);
  assert(control->Spin && control->FrictionRequested);
  assert(control->FeedSequence == (uint8_t)(feedSequence + 1U));
  input.SB = 2U;
  control = Poll(&input, 10U);
  assert(!control->FrictionRequested && !control->Spin);
  input.SB = 2U;
  input.SD = 2U;
  assert(!Poll(&input, 10U)->RaiseRequested && lastAction == 1U);
  assert(control->Pitch == 0.0f);
  Lower_ControlTypeDef pending = *control;
  pending.Ready = false;
  now += 99U;
  GimbalRcBridge_Poll(&pending);
  assert(lastAction == 1U);
  now++;
  GimbalRcBridge_Poll(&pending);
  assert(lastAction == 0U);
  Poll(&input, 10U);
  assert(lastAction == 1U);
  input.Receiver.Online = false;
  assert(!Poll(&input, 1U)->Ready && lastAction == 0U);
  assert(control->Forward == 0.0f && control->Left == 0.0f && control->Turn == 0.0f && !control->Spin);
  input.Forward = 0.0f;
  input.Receiver.Online = true;
  Poll(&input, 10U);
  assert(!Poll(&input, 60U)->Ready && control->Turn == 0.0f);
  input.Turn = 0.0f;
  assert(Poll(&input, 60U)->Ready && lastAction == 1U);
  input.Turn = 0.25f;
  assert(Poll(&input, 10U)->Turn == input.Turn);
  input.SB = ET08_SWITCH_UNKNOWN;
  assert(!Poll(&input, 1U)->Ready && control->Turn == 0.0f && lastAction == 0U);
  input.SB = 1U;
  assert(!Poll(&input, 60U)->Ready);
  assert(!Poll(&input, 60U)->Ready && control->Turn == 0.0f);
  input.Turn = 0.0f;
  assert(Poll(&input, 10U)->Ready);
  input.Turn = -0.5f;
  assert(Poll(&input, 10U)->Turn == input.Turn);
  test_usart1.SR = USART_SR_RXNE;
  test_usart1.DR = '!';
  assert(Poll(&input, 1U)->Stop && lastAction == 0U);
  test_usart1.SR = 0U;
  assert(Poll(&input, 100U)->Stop && control->Turn == 0.0f && !control->Ready);
  test_usart1.SR = USART_SR_RXNE;
  test_usart1.DR = 'x';
  assert(!Poll(&input, 1U)->Stop && !control->Ready && control->Turn == 0.0f);
  test_usart1.SR = 0U;
  assert(!Poll(&input, 60U)->Ready && control->Turn == 0.0f);
  input.Turn = 0.0f;
  assert(Poll(&input, 10U)->Ready);

  /* 来源切换后由键鼠授权，Q/E 产生正负转向，超时后撤销。 */
  input.SA = 2U;
  assert(!Poll(&input, 10U)->Ready);
  test_usart1.SR = USART_SR_RXNE;
  test_usart1.DR = 'x';
  assert(Poll(&input, 60U)->Ready);
  test_usart1.SR = USART_SR_RXNE;
  test_usart1.DR = 'q';
  assert(Poll(&input, 10U)->Turn == 1.0f);
  test_usart1.SR = USART_SR_RXNE;
  test_usart1.DR = 'e';
  assert(Poll(&input, 10U)->Turn == -1.0f);
  test_usart1.SR = 0U;
  assert(Poll(&input, 150U)->Turn == 0.0f);
  input.SA = 0U;
  input.Turn = -0.25f;
  assert(!Poll(&input, 10U)->Ready);
  assert(!Poll(&input, 60U)->Ready && control->Turn == 0.0f);
  input.Turn = 0.0f;
  assert(Poll(&input, 10U)->Ready);
  input.Turn = 0.25f;
  assert(Poll(&input, 10U)->Turn == input.Turn);
  /* UART1 连续鼠标帧在一个 1 ms 控制调用内完成解析。 */
  input.SA = 2U;
  input.Turn = 0.0f;
  Poll(&input, 10U);
  QueueText("x");
  assert(Poll(&input, 60U)->Ready);
  LowerControl_SetUpperState(true, true, true);
  input.SD = 0U;
  QueueText("@250,-400\n@-500,600\n");
  control = Poll(&input, 1U);
  assert(control->Pitch > 0.599f && control->Pitch < 0.601f);
#if !defined(RM2027_DISABLE_YAW)
  assert(control->Yaw == -0.5f);
#endif
  assert(Poll(&input, 100U)->Pitch == 0.0f);
  QueueText("@250,");
  Poll(&input, 1U);
  test_usart1.SR = USART_SR_ORE;
  Uart1_Buffer_IRQHandler();
  test_usart1.SR = 0U;
  QueueText("-400\n");
  control = Poll(&input, 1U);
  assert(control->WaitKey && control->Pitch == 0.0f && control->KeyErrors > 0U);
  /* 超过每周期 64 字节预算时，余下数据保留到下一周期。 */
  for (unsigned i = 0U; i < 100U; i++) QueueText("z");
  Poll(&input, 1U);
  Uart1_BufferStats uartStats;
  Uart1_Buffer_GetStats(&uartStats);
  assert(uartStats.RxPending == 36U);
  Poll(&input, 1U);
  Uart1_Buffer_GetStats(&uartStats);
  assert(uartStats.RxPending == 0U);
  QueueText("!");
  assert(Poll(&input, 1U)->Stop);
  puts("Remote bridge: B steering/spin, centred takeover, source switching, D/C, loss, burst mouse frames, bounded RX, UART error and stop passed.");
  return 0;
}
