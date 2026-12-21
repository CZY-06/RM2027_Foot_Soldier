/**
  * @file    test_yaw_axis.c
  * @brief   使用实际遥控仲裁、Yaw 执行与 CAN 发送跟踪验证单轴相对角控制。
  */
#include "Common/Uart1_Buffer.h"
#include "Gimbal/Yaw_Axis.h"
#include "Remote_Control/OperatingMode.h"
#include "DM_ControlMode.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

CAN_TypeDef test_can1, test_can2;
Test_USART_TypeDef test_usart1;
static CAN_HandleTypeDef bus = {.Instance = CAN2};
static RemoteControlTest_InputTypeDef input;
static uint32_t now, sent, aborted, parameterQueries;
static uint16_t positionRaw = 32768U;
static uint8_t motorState;
static bool feedbackEnabled = true, holdTransmit, pending;
static uint32_t freeMailboxes = 3U;
static HAL_StatusTypeDef sendResult = HAL_OK;
static bool publishHeading;
static bool headingHealthy = true;
static float upperHeading = 1.0f, upperRate, bodyRate = 3.0f;
static CAN_TxHeaderTypeDef lastHeader;
static uint8_t lastData[8];
static const CAN_RxHeaderTypeDef feedbackHeader = {
  .StdId = GIMBAL_YAW_MASTER_ID, .IDE = CAN_ID_STD, .RTR = CAN_RTR_DATA, .DLC = 8U
};

uint32_t HAL_GetTick(void) { return now; }
bool RemoteControlTest_Read(RemoteControlTest_InputTypeDef *out)
{
  *out = input;
  return input.Receiver.Online;
}
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *can, CAN_FilterTypeDef *filter)
{
  assert(can == &bus && filter->FilterBank == 16U);
  assert(filter->FilterIdHigh == (GIMBAL_YAW_MASTER_ID << 5));
  return HAL_OK;
}
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *can)
{
  assert(can == &bus);
  return freeMailboxes;
}
bool HAL_CAN_IsTxMessagePending(CAN_HandleTypeDef *can, uint32_t mailbox)
{
  assert(can == &bus && mailbox == 1U);
  return pending;
}
HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef *can, uint32_t mailbox)
{
  assert(can == &bus && mailbox == 1U);
  pending = false;
  test_can2.TSR = 0U;
  aborted++;
  return HAL_OK;
}
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *can, const CAN_TxHeaderTypeDef *header,
                                       const uint8_t *data, uint32_t *mailbox)
{
  assert(can == &bus && header->IDE == CAN_ID_STD && header->RTR == CAN_RTR_DATA);
  if (sendResult != HAL_OK) return sendResult;
  lastHeader = *header;
  memcpy(lastData, data, sizeof(lastData));
  *mailbox = 1U;
  pending = holdTransmit;
  test_can2.TSR = CAN_TSR_TXOK0;
  sent++;
  if (header->StdId == 0x7FFU && data[2] == 0x33U) parameterQueries++;
  return HAL_OK;
}

static void Feedback(void)
{
  const uint8_t data[8] = {
    (uint8_t)((motorState << 4) | GIMBAL_YAW_MOTOR_ID),
    (uint8_t)(positionRaw >> 8), (uint8_t)positionRaw, 0x80U, 0U, 0U, 0U, 0U
  };
  Gimbal_YawParseFeedback(&bus, &feedbackHeader, data);
}

static void Parameter(uint8_t address, float maximum)
{
  uint8_t data[8] = {GIMBAL_YAW_MOTOR_ID, 0U, 0x33U, address};
  if (address == 0x0AU)
  {
    data[4] = (uint8_t)maximum;
  }
  else
  {
    memcpy(data + 4, &maximum, sizeof(maximum));
  }
  Gimbal_YawParseFeedback(&bus, &feedbackHeader, data);
}

static void Tick(unsigned count)
{
  for (unsigned i = 0U; i < count; ++i)
  {
    now++;
    if (feedbackEnabled) Feedback();
    if (test_usart1.SR & USART_SR_RXNE) Uart1_Buffer_IRQHandler();
    test_usart1.SR = 0U;
    LowerMode_Poll(&input);
    if (publishHeading) Gimbal_YawSetExternalHeading(headingHealthy, upperHeading, upperRate, bodyRate);
    Gimbal_YawTestPoll(false);
    test_usart1.SR = 0U;
  }
}

static void Setup(void)
{
  input = (RemoteControlTest_InputTypeDef){
    .Receiver = {.Online = true, .Protocol = RC_ET08},
    .SA = 0U, .SB = 1U, .SC = 2U, .SD = 2U
  };
  assert(Gimbal_YawTestInit(NULL) == HAL_ERROR);
  assert(Gimbal_YawTestInit(&bus) == HAL_OK);
  assert(Gimbal_YawTestInit(&bus) == HAL_ERROR);
  Tick(60U);
}

static void Parameters(void)
{
  Parameter(0x0AU, 1.0f);
  Parameter(0x15U, 12.5f);
  Parameter(0x16U, 30.0f);
  Parameter(0x17U, 10.0f);
  Tick(1U);
  assert(gimbal_yaw_status.ParametersReady && gimbal_yaw_status.Armed);
}

static void Start(void)
{
  Parameters();
  const uint32_t requests = gimbal_yaw_status.EnableRequests;
  input.Turn = 0.25f;
  Tick(30U);
  assert(gimbal_yaw_status.Phase == YAW_TEST_WAIT_ENABLE);
  assert(gimbal_yaw_status.EnableRequests == requests + 1U);
  motorState = 1U;
  Tick(1U);
  assert(gimbal_yaw_status.Phase == YAW_TEST_RUNNING);
}

static void CheckMIT(void)
{
  assert(lastHeader.StdId == GIMBAL_YAW_MOTOR_ID && lastHeader.DLC == 8U);
  const DM_MITRangeTypeDef range = {
    .PositionMaxRad = gimbal_yaw_status.PositionMax,
    .VelocityMaxRadps = gimbal_yaw_status.VelocityMax,
    .TorqueMaxNm = gimbal_yaw_status.TorqueMax
  };
  float torqueLimit = fminf(3.0f, range.TorqueMaxNm);
  DM_MITCommandTypeDef command = {
    .VelocityRadps = gimbal_yaw_status.TargetRadps, .Kp = 0.0f, .Kd = 5.0f,
    .TorqueNm = fminf(torqueLimit, fmaxf(-torqueLimit, gimbal_yaw_status.TargetRadps * 0.25f))
  };
  uint8_t expected[8];
  assert(DM_EncodeMIT(&range, &command, expected));
  assert(memcmp(expected, lastData, sizeof(expected)) == 0);
}

static void TestControl(void)
{
  Start();
  input.Turn = 1.0f;
  Tick(20U);
  assert(fabsf(gimbal_yaw_status.TargetRadps - 4.8f) < 0.001f);
  CheckMIT();
  input.Turn = 0.0f;
  Tick(10U);
  const float target = gimbal_yaw_status.TargetRad;
  assert(gimbal_yaw_status.TargetRadps > 0.0f);
  Tick(10U);
  assert(gimbal_yaw_status.TargetRad == target);
  assert(fabsf(gimbal_yaw_status.TargetRadps - 10.0f *
      (target - gimbal_yaw_status.PositionRad)) < 0.001f);
  CheckMIT();
  input.Turn = -1.0f;
  Tick(100U);
  assert(fabsf(gimbal_yaw_status.TargetRadps + 4.8f) < 0.001f);
  CheckMIT();
  Parameter(0x16U, 2.0f);
  Parameter(0x17U, 0.1f);
  Tick(10U);
  assert(fabsf(gimbal_yaw_status.TargetRadps + 2.0f) < 0.001f);
  CheckMIT();
}

static void TestParametersAndFrames(void)
{
  Tick(400U);
  assert(parameterQueries >= 4U);
  assert(!gimbal_yaw_status.EnableRequests && !gimbal_yaw_status.ParametersReady);
  uint32_t frames = gimbal_yaw_status.Frames;
  uint8_t data[8] = {0x16U};
  Gimbal_YawParseFeedback(NULL, &feedbackHeader, data);
  Gimbal_YawParseFeedback(&bus, NULL, data);
  Gimbal_YawParseFeedback(&bus, &feedbackHeader, NULL);
  CAN_RxHeaderTypeDef bad = feedbackHeader;
  bad.DLC = 7U;
  Gimbal_YawParseFeedback(&bus, &bad, data);
  bad = feedbackHeader;
  bad.IDE = CAN_ID_EXT;
  Gimbal_YawParseFeedback(&bus, &bad, data);
  bad = feedbackHeader;
  bad.RTR = CAN_RTR_REMOTE;
  Gimbal_YawParseFeedback(&bus, &bad, data);
  bad = feedbackHeader;
  bad.StdId++;
  Gimbal_YawParseFeedback(&bus, &bad, data);
  data[0] = 0x17U;
  Gimbal_YawParseFeedback(&bus, &feedbackHeader, data);
  Parameter(0x0AU, 2.0f);
  Parameter(0x15U, NAN);
  Parameter(0x16U, INFINITY);
  Parameter(0x17U, -1.0f);
  assert(gimbal_yaw_status.Frames == frames);
  Tick(1U);
  assert(!gimbal_yaw_status.ParametersReady && !gimbal_yaw_status.Armed);
  assert((gimbal_yaw_status.BlockMask & 0xC30U) == 0xC30U);
  Parameters();
}

static void TestWrap(void)
{
  positionRaw = 65530U;
  Start();
  input.Turn = 0.0f;
  float before = gimbal_yaw_status.PositionRad;
  positionRaw = 5U;
  Tick(10U);
  assert(fabsf(gimbal_yaw_status.PositionRad - before - 10.0f * 25.0f / 65535.0f) < 0.00001f);
  positionRaw = 65530U;
  Tick(10U);
  assert(fabsf(gimbal_yaw_status.PositionRad - before) < 0.00001f);
  CheckMIT();
}

static void TestBusyAndFailure(void)
{
  Start();
  Tick(10U);
  float target = gimbal_yaw_status.TargetRad;
  uint32_t count = sent;
  freeMailboxes = 0U;
  Tick(30U);
  assert(sent == count && gimbal_yaw_status.TargetRad == target);
  freeMailboxes = 3U;
  Tick(1U);
  assert(sent == count + 1U);
  assert(fabsf(gimbal_yaw_status.TargetRad - target - 0.012f) < 0.0001f);
  holdTransmit = true;
  Tick(10U);
  assert(pending);
  input.Receiver.Online = false;
  Tick(1U);
  assert(aborted != 0U && !gimbal_yaw_status.Armed);
  holdTransmit = false;
  Tick(10U);
  assert(lastData[7] == 0xFDU);
  motorState = 0U;
  input.Receiver.Online = true;
  input.Turn = 0.0f;
  Tick(60U);
  Start();
  sendResult = HAL_ERROR;
  Tick(10U);
  assert(gimbal_yaw_status.Phase == YAW_TEST_DISABLED && gimbal_yaw_status.TxFailed != 0U);
}

static void TestLossAndRearm(void)
{
  Start();
  feedbackEnabled = false;
  Tick(101U);
  assert(!gimbal_yaw_status.Online && !gimbal_yaw_status.Armed);
  assert(!gimbal_yaw_status.ModeReceived && !gimbal_yaw_status.PositionMaxReceived);
  feedbackEnabled = true;
  motorState = 0U;
  Parameter(0x0AU, 1.0f);
  Parameter(0x15U, 12.5f);
  Parameter(0x16U, 30.0f);
  Parameter(0x17U, 10.0f);
  Tick(10U);
  assert(!gimbal_yaw_status.Armed);
  input.Turn = 0.0f;
  Tick(10U);
  assert(gimbal_yaw_status.Armed && fabsf(gimbal_yaw_status.PositionRad) < 0.001f);
}

static void TestStopAndSelection(void)
{
  Start();
  input.SB = 2U;
  Tick(10U);
  assert(!gimbal_yaw_status.Selected && !gimbal_yaw_status.Armed && lastData[7] == 0xFDU);
  motorState = 0U;
  input.SB = 1U;
  Tick(10U);
  assert(!gimbal_yaw_status.Armed);
  input.Turn = 0.0f;
  Tick(10U);
  assert(gimbal_yaw_status.Armed);
  test_usart1.SR = USART_SR_RXNE;
  test_usart1.DR = '!';
  Tick(10U);
  assert(LowerControl_Read()->Stop && !gimbal_yaw_status.Armed && lastData[7] == 0xFDU);
  test_usart1.SR = USART_SR_RXNE;
  test_usart1.DR = 'x';
  input.Turn = 0.25f;
  Tick(60U);
  assert(!gimbal_yaw_status.Armed);
  input.Turn = 0.0f;
  Tick(10U);
  assert(gimbal_yaw_status.Armed);
  input.Receiver.Online = false;
  Tick(10U);
  assert(!gimbal_yaw_status.Armed && lastData[7] == 0xFDU);
  input.Receiver.Online = true;
  Tick(60U);
  assert(gimbal_yaw_status.Armed);
  input.SA = 2U;
  Tick(10U);
  assert(!gimbal_yaw_status.Selected && !gimbal_yaw_status.Armed);
  test_usart1.SR = USART_SR_RXNE;
  test_usart1.DR = 'x';
  Tick(60U);
  assert(LowerControl_Read()->Ready && !gimbal_yaw_status.Selected);
}

static void TestEnableTimeoutAndFault(void)
{
  Parameters();
  input.Turn = 0.25f;
  Tick(240U);
  assert(gimbal_yaw_status.EnableTimeouts != 0U && !gimbal_yaw_status.Armed);
  assert(lastData[7] == 0xFDU);
  input.Turn = 0.0f;
  Tick(10U);
  assert(gimbal_yaw_status.Armed);
  motorState = 8U;
  Tick(10U);
  assert((gimbal_yaw_status.BlockMask & 0x40U) != 0U && !gimbal_yaw_status.Armed);
}

static void TestEnableOrderAndPollGap(void)
{
  Parameters();
  holdTransmit = true;
  input.Turn = 0.25f;
  Tick(10U);
  assert(gimbal_yaw_status.Phase == YAW_TEST_ALIGN_POSITION && pending);
  assert(gimbal_yaw_status.EnableRequests == 0U);
  Tick(20U);
  assert(gimbal_yaw_status.Phase == YAW_TEST_ALIGN_POSITION);
  holdTransmit = pending = false;
  test_can2.TSR = CAN_TSR_TXOK0;
  Tick(1U);
  assert(gimbal_yaw_status.Phase == YAW_TEST_WAIT_ENABLE && lastData[7] == 0xFCU);
  Tick(10U);
  assert(gimbal_yaw_status.Phase == YAW_TEST_WAIT_ENABLE);
  assert(gimbal_yaw_status.TargetRadps == 0.0f);
  CheckMIT();
  motorState = 1U;
  Tick(10U);
  assert(gimbal_yaw_status.Phase == YAW_TEST_RUNNING);
  now += 101U;
  Feedback();
  Gimbal_YawTestPoll(false);
  assert(gimbal_yaw_status.BlockMask & 0x100U);
  assert(gimbal_yaw_status.Phase == YAW_TEST_DISABLED);
  motorState = 0U;
  input.Turn = 0.0f;
  Tick(10U);
  assert(gimbal_yaw_status.Armed);
  Gimbal_YawTestPoll(true);
  assert((gimbal_yaw_status.BlockMask & 0x80U) && !gimbal_yaw_status.Armed);
  Tick(10U);
  assert(gimbal_yaw_status.Armed);
  input.Turn = 0.25f;
  holdTransmit = true;
  Tick(10U);
  assert(pending && gimbal_yaw_status.Phase == YAW_TEST_ALIGN_POSITION);
  holdTransmit = pending = false;
  test_can2.TSR = 0U;
  Tick(1U);
  assert(gimbal_yaw_status.TxFailed != 0U && gimbal_yaw_status.Phase == YAW_TEST_DISABLED);
}

static void TestForward(void)
{
  float relative = 123.0f;
  assert(!Gimbal_YawRelativeForwardAngle(&relative) && relative == 123.0f);
  Parameters();
  positionRaw = 54000U;
  Tick(10U);
  Gimbal_YawSetForwardRequest(true);
  Tick(30U);
  assert(gimbal_yaw_status.Phase == YAW_TEST_WAIT_ENABLE);
  motorState = 1U;
  Tick(20U);
  assert(gimbal_yaw_status.Phase == YAW_TEST_RUNNING && gimbal_yaw_status.TargetRadps > 0.0f);
  assert(!Gimbal_YawForwardReached());
  CheckMIT();
  positionRaw = 54822U;
  Tick(20U);
  assert(Gimbal_YawForwardReached());
  assert(Gimbal_YawRelativeForwardAngle(&relative) && fabsf(relative) < 0.0025f);
  Gimbal_YawSetForwardRequest(false);
  Tick(10U);
  assert(!Gimbal_YawForwardReached() && fabsf(gimbal_yaw_status.TargetRadps) < 0.001f);
  positionRaw = 55500U;
  Tick(10U);
  Gimbal_YawSetForwardRequest(true);
  Tick(10U);
  assert(gimbal_yaw_status.TargetRadps < 0.0f);
  positionRaw = 54822U;
  Tick(10U);
  assert(Gimbal_YawForwardReached());
  feedbackEnabled = false;
  Tick(101U);
  assert(!Gimbal_YawForwardReached() && !gimbal_yaw_status.Armed);
  assert(!Gimbal_YawRelativeForwardAngle(&relative));
}

static void TestEncoderReference(void)
{
  positionRaw = 65530U;
  Parameters();
  Tick(10U);
  float before, after;
  assert(Gimbal_YawRelativeForwardAngle(&before));
  positionRaw = 5U;
  Tick(10U);
  assert(Gimbal_YawRelativeForwardAngle(&after));
  assert(fabsf(remainderf(after - before, 6.28318530718f) - 10.0f * 25.0f / 65535.0f) < 0.00001f);
  positionRaw = 65530U;
  Tick(10U);
  assert(Gimbal_YawRelativeForwardAngle(&after) && fabsf(after - before) < 0.00001f);
  assert(!Gimbal_YawRelativeForwardAngle(NULL));
  motorState = 8U;
  Tick(10U);
  assert(!Gimbal_YawRelativeForwardAngle(&after));
  motorState = 0U;
  Tick(10U);
  Parameter(0x15U, 10.0f);
  assert(!Gimbal_YawRelativeForwardAngle(&after));
  Tick(10U);
  assert(Gimbal_YawRelativeForwardAngle(&after));
  feedbackEnabled = false;
  Tick(101U);
  assert(!Gimbal_YawRelativeForwardAngle(&after));
}

static void StartWorld(void)
{
  publishHeading = true;
  Parameters();
  Tick(30U);
  assert(gimbal_yaw_status.Phase == YAW_TEST_WAIT_ENABLE);
  motorState = 1U;
  Tick(20U);
  assert(gimbal_yaw_status.Phase == YAW_TEST_RUNNING);
  input.SB = 0U;
  Tick(10U);
  assert(gimbal_yaw_status.WorldHold == 1U && gimbal_yaw_status.HeadingValid);
}

static void TestWorldControl(void)
{
  StartWorld();
  assert(fabsf(gimbal_yaw_status.TargetRadps + 3.0f) < 0.001f);
  CheckMIT();
  upperHeading = 0.9f;
  Tick(10U);
  assert(fabsf(gimbal_yaw_status.TargetRadps + 2.2f) < 0.001f);
  upperRate = 0.4f;
  Tick(10U);
  assert(fabsf(gimbal_yaw_status.TargetRadps + 2.4f) < 0.001f);
  upperHeading = -2.0f;
  Tick(10U);
  assert(fabsf(gimbal_yaw_status.TargetRadps) < 0.001f);
  upperHeading = 1.0f;
  upperRate = 0.0f;
  bodyRate = 10.0f;
  Tick(10U);
  assert(fabsf(gimbal_yaw_status.TargetRadps + 4.8f) < 0.001f);
  Gimbal_YawSetForwardRequest(true);
  Tick(10U);
  assert(gimbal_yaw_status.WorldHold == 0U);
  test_usart1.SR = USART_SR_RXNE;
  test_usart1.DR = '!';
  Tick(10U);
  assert(gimbal_yaw_status.WorldHold == 0U && !gimbal_yaw_status.Armed);
}

static void TestWorldExitAndStale(void)
{
  StartWorld();
  input.SB = 2U;
  Tick(10U);
  assert(gimbal_yaw_status.WorldHold == 2U);
  bodyRate = 0.05f;
  Tick(80U);
  assert(gimbal_yaw_status.WorldHold == 2U);
  Tick(30U);
  assert(gimbal_yaw_status.WorldHold == 0U && fabsf(gimbal_yaw_status.TargetRadps) < 0.001f);
  bodyRate = 2.0f;
  input.SB = 0U;
  Tick(10U);
  input.SB = 2U;
  Tick(1520U);
  assert(gimbal_yaw_status.WorldHold == 0U);
  input.SB = 0U;
  upperHeading = 2.0f;
  Tick(10U);
  assert(fabsf(gimbal_yaw_status.WorldTargetRad - 2.0f) < 0.001f);
  publishHeading = false;
  Tick(201U);
  assert(!gimbal_yaw_status.HeadingValid && gimbal_yaw_status.WorldHold == 0U);
  upperHeading = -3.13f;
  publishHeading = true;
  Tick(10U);
  assert(fabsf(gimbal_yaw_status.WorldTargetRad + 3.13f) < 0.001f);
  upperHeading = 3.13f;
  Tick(10U);
  assert(gimbal_yaw_status.TargetRadps < -1.0f && gimbal_yaw_status.TargetRadps > -3.0f);
  upperHeading = NAN;
  Tick(10U);
  assert(!gimbal_yaw_status.HeadingValid && !gimbal_yaw_status.WorldHold);
  upperHeading = 1.0f;
  publishHeading = true;
  Tick(10U);
  assert(gimbal_yaw_status.WorldHold == 1U);
  input.SB = 2U;
  Tick(10U);
  assert(gimbal_yaw_status.WorldHold == 2U);
  input.SB = 0U;
  Tick(10U);
  assert(gimbal_yaw_status.WorldHold == 1U);
}

static void TestWorldManualAndBusy(void)
{
  StartWorld();
  input.SD = 0U;
  LowerControl_SetUpperState(true, true, false);
  input.Turn = 0.5f;
  float target = gimbal_yaw_status.WorldTargetRad;
  Tick(20U);
  assert(fabsf(gimbal_yaw_status.WorldTargetRad - target - 0.048f) < 0.001f);
  input.Turn = 0.0f;
  Tick(10U);
  target = gimbal_yaw_status.WorldTargetRad;
  Tick(100U);
  assert(gimbal_yaw_status.WorldTargetRad == target);
  input.Turn = 0.5f;
  freeMailboxes = 0U;
  Tick(30U);
  assert(gimbal_yaw_status.WorldTargetRad == target);
  freeMailboxes = 3U;
  Tick(1U);
  assert(fabsf(gimbal_yaw_status.WorldTargetRad - target - 0.024f) < 0.001f);
  CheckMIT();
  headingHealthy = false;
  Tick(10U);
  assert(gimbal_yaw_status.WorldHold == 0U && !gimbal_yaw_status.HeadingValid);
}

int main(int argc, char **argv)
{
  assert(argc == 2);
  UART_HandleTypeDef uart = {.Instance = USART1};
  assert(Uart1_Buffer_Init(&uart) == HAL_OK);
  Setup();
  switch (atoi(argv[1]))
  {
    case 0: TestControl(); break;
    case 1: TestParametersAndFrames(); break;
    case 2: TestWrap(); break;
    case 3: TestBusyAndFailure(); break;
    case 4: TestLossAndRearm(); break;
    case 5: TestStopAndSelection(); break;
    case 6: TestEnableTimeoutAndFault(); break;
    case 7: TestEnableOrderAndPollGap(); break;
    case 8: TestForward(); break;
    case 9: TestWorldControl(); break;
    case 10: TestWorldExitAndStale(); break;
    case 11: TestWorldManualAndBusy(); break;
    case 12: TestEncoderReference(); break;
    default: assert(false);
  }
  printf("Yaw relative axis case %s PASS\n", argv[1]);
  return 0;
}
