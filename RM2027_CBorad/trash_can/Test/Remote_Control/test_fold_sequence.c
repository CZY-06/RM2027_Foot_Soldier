/**
  * @file    test_fold_sequence.c
  * @brief   主机验证折叠协调状态、CAN1 许可编码、取消和故障处理。
  */
#include "Gimbal/Fold_Sequence.h"
#include "Gimbal/Yaw_Axis.h"
#include "Gimbal/Gimbal_RC_Bridge.h"
#include "Board/LowerBoard.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

CAN_TypeDef test_can1;
volatile Gimbal_YawStatusTypeDef gimbal_yaw_status;
static CAN_HandleTypeDef bus = {.Instance = CAN1};
static TwoBoard_FoldTelemetryTypeDef telemetry;
static uint32_t now, permits, freeMailboxes = 3U;
static uint8_t lastAction;
static bool yawRequest, yawReached;

uint32_t HAL_GetTick(void) { return now; }
void Gimbal_YawSetForwardRequest(bool enabled) { yawRequest = enabled; }
bool Gimbal_YawForwardReached(void) { return yawRequest && yawReached; }
void LowerBoard_ReadFoldTelemetry(TwoBoard_FoldTelemetryTypeDef *out) { *out = telemetry; }
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *can)
{
  assert(can == &bus);
  return freeMailboxes;
}
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *can, const CAN_TxHeaderTypeDef *header,
                                       const uint8_t *data, uint32_t *mailbox)
{
  assert(can == &bus && header->StdId == 0x112U);
  if (header->DLC == 8U)
  {
    assert(data[0] == 0xB4U && yawRequest && yawReached);
    for (unsigned i = 1U; i < 8U; ++i) assert(data[i] == 0U);
    permits++;
  }
  else
  {
    assert(header->DLC == 4U && data[0] == 0xA1U && (data[1] ^ data[3]) == 0xFFU);
    lastAction = data[2];
  }
  *mailbox = 1U;
  return HAL_OK;
}

static void TestStateMachine(void)
{
  FoldSequence_InitTypeDef config;
  FoldSequence_StructInit(&config);
  FoldSequence_HandleTypeDef handle;
  assert(!FoldSequence_Init(NULL, &config));
  config.PitchTimeoutMs = 0U;
  assert(!FoldSequence_Init(&handle, &config));
  FoldSequence_StructInit(&config);
  assert(FoldSequence_Init(&handle, &config));
  FoldSequence_InputTypeDef input = {.Authorized = true, .RequestedAction = 2U, .Raised = true};
  FoldSequence_Update(&handle, 0U, &input);
  input.RequestedAction = 1U;
  FoldSequence_Update(&handle, 1U, &input);
  assert(handle.Phase == FOLD_SEQUENCE_PITCH && !handle.PermitFold && !handle.YawForward);
  FoldSequence_Update(&handle, 5001U, &input);
  assert(handle.Phase == FOLD_SEQUENCE_HOLD && handle.Action == 2U);
  input.RequestedAction = 2U;
  FoldSequence_Update(&handle, 5002U, &input);
  input.RequestedAction = 1U;
  FoldSequence_Update(&handle, 5003U, &input);
  input.StatusValid = true;
  input.UpperPhase = 4U;
  input.UpperFlags = 0xC0U;
  input.UpperTargetRad = -2.04f;
  FoldSequence_Update(&handle, 5010U, &input);
  assert(handle.Phase == FOLD_SEQUENCE_YAW && handle.YawForward && !handle.PermitFold);
  input.YawReached = true;
  input.YawAvailable = true;
  FoldSequence_Update(&handle, 5020U, &input);
  assert(handle.PermitFold && handle.Phase == FOLD_SEQUENCE_FOLDING);
  /* 升起目标的到位标志不能被误判成折叠完成。 */
  FoldSequence_Update(&handle, 5030U, &input);
  assert(handle.Phase == FOLD_SEQUENCE_FOLDING);
  input.UpperTargetRad = config.FoldTargetRad;
  input.UpperFlags = 0x40U;
  FoldSequence_Update(&handle, 5040U, &input);
  assert(handle.Phase == FOLD_SEQUENCE_IDLE && !handle.YawForward && !handle.PermitFold);
  FoldSequence_Update(&handle, 5050U, &input);
  assert(handle.Phase == FOLD_SEQUENCE_IDLE);
  input.RequestedAction = 2U;
  FoldSequence_Update(&handle, 5060U, &input);
  input.RequestedAction = 1U;
  input.UpperTargetRad = -2.04f;
  input.UpperFlags = 0xC0U;
  FoldSequence_Update(&handle, 5070U, &input);
  FoldSequence_Update(&handle, 5080U, &input);
  input.YawReached = false;
  FoldSequence_Update(&handle, 10080U, &input);
  assert(handle.Phase == FOLD_SEQUENCE_HOLD && !handle.YawForward);
  input.Authorized = false;
  FoldSequence_Update(&handle, 10081U, &input);
  assert(handle.Action == 0U && handle.Phase == FOLD_SEQUENCE_IDLE);
  /* tick 回绕仍按差值判超时。 */
  input.Authorized = true;
  input.RequestedAction = 2U;
  FoldSequence_Update(&handle, UINT32_MAX - 100U, &input);
  input.RequestedAction = 1U;
  input.StatusValid = false;
  FoldSequence_Update(&handle, UINT32_MAX - 99U, &input);
  FoldSequence_Update(&handle, 5000U, &input);
  assert(handle.Phase == FOLD_SEQUENCE_HOLD);
  /* 折叠许可后的超时、Yaw 失效与上板故障均进入停止分支。 */
  for (unsigned failure = 0U; failure < 3U; ++failure)
  {
    assert(FoldSequence_Init(&handle, &config));
    input = (FoldSequence_InputTypeDef){
      .Authorized = true, .RequestedAction = 2U, .Raised = true,
      .StatusValid = true, .UpperPhase = 4U, .UpperFlags = 0xC0U,
      .UpperTargetRad = -2.04f, .YawReached = true, .YawAvailable = true
    };
    FoldSequence_Update(&handle, 0U, &input);
    input.RequestedAction = 1U;
    FoldSequence_Update(&handle, 1U, &input);
    FoldSequence_Update(&handle, 2U, &input);
    FoldSequence_Update(&handle, 3U, &input);
    assert(handle.Phase == FOLD_SEQUENCE_FOLDING);
    if (failure == 1U) input.YawAvailable = false;
    if (failure == 2U) input.UpperPhase = 5U;
    FoldSequence_Update(&handle, failure == 0U ? 8003U : 4U, &input);
    assert(handle.Phase == FOLD_SEQUENCE_FAULT && handle.Action == 0U && !handle.YawForward);
  }
}

static void BridgeTick(Lower_ControlTypeDef *control, uint32_t dt)
{
  now += dt;
  gimbal_yaw_status.LastTick = now;
  GimbalRcBridge_Poll(control);
}

static void TestBridge(void)
{
  Lower_ControlTypeDef control = {.Ready = true, .Source = CONTROL_RADIO, .RaiseRequested = true, .Raised = true};
  GimbalRcBridge_Init(&bus);
  BridgeTick(&control, 10U);
  assert(lastAction == 2U);
  control.RaiseRequested = false;
  BridgeTick(&control, 10U);
  assert(lastAction == 1U && permits == 0U && !yawRequest);
  telemetry = (TwoBoard_FoldTelemetryTypeDef){
    .StatusValid = true, .Phase = 4U, .Flags = 0xC0U, .TargetRad = -2.04f
  };
  BridgeTick(&control, 10U);
  assert(yawRequest && permits == 0U);
  yawReached = true;
  gimbal_yaw_status.Online = 1U;
  gimbal_yaw_status.State = 1U;
  gimbal_yaw_status.Phase = YAW_TEST_RUNNING;
  freeMailboxes = 0U;
  BridgeTick(&control, 10U);
  assert(permits == 0U);
  freeMailboxes = 3U;
  BridgeTick(&control, 10U);
  assert(permits == 1U && lastAction == 1U && yawRequest);
  telemetry.Flags = 0U;
  telemetry.TargetRad = -1.064508f;
  BridgeTick(&control, 10U);
  assert(yawRequest && permits == 1U);
  telemetry.Flags = 0x40U;
  BridgeTick(&control, 10U);
  assert(!yawRequest && lastAction == 1U);
  control.RaiseRequested = true;
  BridgeTick(&control, 10U);
  control.RaiseRequested = false;
  telemetry.Flags = 0xC0U;
  telemetry.TargetRad = -2.04f;
  BridgeTick(&control, 10U);
  BridgeTick(&control, 10U);
  BridgeTick(&control, 10U);
  telemetry.StatusValid = false;
  BridgeTick(&control, 10U);
  assert(lastAction == 0U && !yawRequest);
  control.Stop = true;
  BridgeTick(&control, 1U);
  assert(lastAction == 0U && !yawRequest);
}

int main(void)
{
  TestStateMachine();
  TestBridge();
  puts("Fold sequence: pitch/yaw/permit order, completion, timeouts, cancellation, stale feedback and CAN encoding PASS");
  return 0;
}
