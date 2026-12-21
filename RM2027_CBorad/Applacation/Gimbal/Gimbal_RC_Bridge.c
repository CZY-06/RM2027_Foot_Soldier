/**
  * @file    Gimbal_RC_Bridge.c
  * @brief   遥控器下板把升起/折叠意图转发给上板 颈部与俯仰应用。
  */
#include "Gimbal_RC_Bridge.h"
#if defined(RM2027_GIMBAL_PREFOLD)
#include "Board/LowerBoard.h"
#include "Gimbal/Fold_Sequence.h"
#include "Gimbal/Yaw_Axis.h"
#endif

#define GIMBAL_RC_COMMAND_ID 0x112U       /*!< CAN1 下板至上板的折叠动作命令 ID。 */
#define GIMBAL_RC_PERIOD_MS 10U           /*!< 周期命令的最短间隔（ms）。 */
#define GIMBAL_RC_GRACE_MS 100U           /*!< 输入短时未就绪时延续上一动作的时限（ms）。 */

static CAN_HandleTypeDef *linkBus;
static uint8_t sequence;
static uint32_t lastTxTick;
static uint8_t heldAction;
static uint32_t lastReadyTick;
static uint8_t lastSentAction;
#if defined(RM2027_GIMBAL_PREFOLD)
static FoldSequence_HandleTypeDef foldSequence;
static uint32_t permitTick;
#endif

/** @brief 绑定下板 CAN1，初始化为停止。 */
void GimbalRcBridge_Init(CAN_HandleTypeDef *link)
{
  linkBus = link;
  sequence = 0U;
  lastTxTick = 0U;
  heldAction = 0U;
  lastReadyTick = 0U;
  lastSentAction = 0U;
#if defined(RM2027_GIMBAL_PREFOLD)
  FoldSequence_InitTypeDef config;
  FoldSequence_StructInit(&config);
  (void)FoldSequence_Init(&foldSequence, &config);
  permitTick = 0U;
  Gimbal_YawSetForwardRequest(false);
#endif
}

/** @brief 周期转发 D 的动作意图。急停或失去控制来源时优先发送停止。 */
void GimbalRcBridge_Poll(const Lower_ControlTypeDef *control)
{
  if (linkBus == NULL || control == NULL) return;
  uint32_t now = HAL_GetTick();
  if (control->Stop || control->Source == CONTROL_OFF)
  {
    heldAction = 0U;
  }
  else if (control->Ready)
  {
    heldAction = control->RaiseRequested ? 2U : 1U;
    lastReadyTick = now;
  }
  else if (now - lastReadyTick >= GIMBAL_RC_GRACE_MS)
  {
    heldAction = 0U;
  }
  uint8_t action = heldAction;
#if defined(RM2027_GIMBAL_PREFOLD)
  TwoBoard_FoldTelemetryTypeDef telemetry;
  LowerBoard_ReadFoldTelemetry(&telemetry);
  FoldSequence_InputTypeDef input = {
    .Authorized = control->Ready && !control->Stop && control->Source != CONTROL_OFF,
    .RequestedAction = action, .Raised = control->Raised,
    .StatusValid = telemetry.StatusValid, .UpperPhase = telemetry.Phase,
    .UpperFlags = telemetry.Flags, .UpperTargetRad = telemetry.TargetRad,
    .YawReached = Gimbal_YawForwardReached(),
    .YawAvailable = gimbal_yaw_status.Online && gimbal_yaw_status.State == 1U &&
        gimbal_yaw_status.Phase == YAW_TEST_RUNNING && gimbal_yaw_status.BlockMask == 0U &&
        now - gimbal_yaw_status.LastTick <= 100U
  };
  FoldSequence_Update(&foldSequence, now, &input);
  Gimbal_YawSetForwardRequest(foldSequence.YawForward);
  action = foldSequence.Action;
  if (foldSequence.PermitFold && now - permitTick >= GIMBAL_RC_PERIOD_MS &&
      HAL_CAN_GetTxMailboxesFreeLevel(linkBus) > 0U)
  {
    CAN_TxHeaderTypeDef permit = {
      .StdId = GIMBAL_RC_COMMAND_ID, .IDE = CAN_ID_STD, .RTR = CAN_RTR_DATA, .DLC = 8U
    };
    const uint8_t data[8] = {0xB4U};
    uint32_t mailbox;
    if (HAL_CAN_AddTxMessage(linkBus, &permit, data, &mailbox) == HAL_OK) permitTick = now;
  }
#endif
  bool urgentStop = action == 0U && lastSentAction != 0U;
  if (!urgentStop && now - lastTxTick < GIMBAL_RC_PERIOD_MS) return;
  if (HAL_CAN_GetTxMailboxesFreeLevel(linkBus) == 0U) return;
  uint8_t data[4] = {0xA1U, sequence, action, (uint8_t)~sequence};
  CAN_TxHeaderTypeDef header = {
    .StdId = GIMBAL_RC_COMMAND_ID, .IDE = CAN_ID_STD,
    .RTR = CAN_RTR_DATA, .DLC = 4U
  };
  uint32_t mailbox;
  if (HAL_CAN_AddTxMessage(linkBus, &header, data, &mailbox) == HAL_OK)
  {
    sequence++;
    lastTxTick = now;
    lastSentAction = action;
  }
}
