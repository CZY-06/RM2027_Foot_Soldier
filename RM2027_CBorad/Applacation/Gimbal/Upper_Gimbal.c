/**
  * @file    Upper_Gimbal.c
  * @brief   上板云台应用，分发板间意图和电机反馈，协调执行与状态回传。
  */
#include "Gimbal/Upper_Gimbal.h"
#include "Board_Config.h"

#if RM2027_BOARD_ROLE == RM2027_ROLE_UPPER && defined(RM2027_FOLD_UPPER_APP)
#include "Two_Board.h"
#if defined(RM2027_NECK_TUNE)
#include "Neck_Tune.h"
#endif
#if defined(RM2027_UPPER_TRANSPORT)
#include "Shoot/Upper_Transport.h"
#include "Shoot/Friction_Wheels.h"
#endif
#include <math.h>
#include <string.h>

#define FOLD_COMMAND_ID 0x112U           /*!< CAN1 下板发送的颈部动作与许可。 */

static CAN_HandleTypeDef *linkCAN;
static uint32_t lastSendTick;
static CAN_HandleTypeDef *motorCAN;
static uint32_t diagnosticTick, motionReportTick, gainsTick, commandTick, gainObservationTick, rawTick;
#if defined(RM2027_NECK_TUNE)
static uint32_t waveTick;
static uint16_t lastWaveSample;
static uint32_t lastTuneTick;
static uint8_t lastTuneSequence;
static bool tuneSeen;
#endif

/** @brief 上板应用分发 CAN2 反馈到双轴和摩擦轮执行模块。 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *can)
{
  if (can == NULL || can != motorCAN) return;
  while (HAL_CAN_GetRxFifoFillLevel(can, CAN_RX_FIFO0) != 0U)
  {
    CAN_RxHeaderTypeDef header;
    uint8_t data[8];
    if (HAL_CAN_GetRxMessage(can, CAN_RX_FIFO0, &header, data) != HAL_OK) break;
    NeckPitch_ParseFeedback(can, &header, data);
#if defined(RM2027_UPPER_TRANSPORT)
    (void)Friction_ParseFeedback(&header, data);
#endif
  }
}

static void ReceiveAction(void)
{
  for (unsigned i = 0; i < 3U && HAL_CAN_GetRxFifoFillLevel(linkCAN, CAN_RX_FIFO1); i++)
  {
    CAN_RxHeaderTypeDef header;
    uint8_t data[8];
    if (HAL_CAN_GetRxMessage(linkCAN, CAN_RX_FIFO1, &header, data) != HAL_OK) break;
#if defined(RM2027_UPPER_TRANSPORT)
    if (header.IDE == CAN_ID_STD && header.StdId == TWO_BOARD_CONTROL_ID)
    {
      (void)UpperTransport_Receive(&header, data);
      continue;
    }
#endif
    if (header.IDE != CAN_ID_STD || header.RTR != CAN_RTR_DATA || header.StdId != FOLD_COMMAND_ID) continue;
#if defined(RM2027_NECK_TUNE)
    if (header.DLC == 8U && data[0] == NECK_TUNE_MAGIC)
    {
      float delta;
      memcpy(&delta, data + 4, sizeof(delta));
      uint32_t now = HAL_GetTick();
      bool repeated = tuneSeen && now - lastTuneTick < NECK_TUNE_DUPLICATE_MS &&
          data[1] == lastTuneSequence;
      if (!repeated && data[2] == NECK_TUNE_ADJUST && NeckPitch_AdjustTravelGain(data[3], delta))
      {
        tuneSeen = true;
        lastTuneTick = now;
        lastTuneSequence = data[1];
      }
      continue;
    }
#endif
#if defined(RM2027_GIMBAL_PREFOLD)
    if (header.DLC == 8U && data[0] == 0xB4U)
    {
      NeckPitch_PermitFold();
      continue;
    }
#endif
    if (header.DLC != 4U ||
        data[0] != 0xA1U || data[2] > NECK_PITCH_RAISE ||
        (uint8_t)(data[1] ^ data[3]) != 0xFFU) continue;
    NeckPitch_SetAction((NeckPitch_ActionTypeDef)data[2]);
  }
}


/** @brief 设置上板关节配置，启动 CAN2 与板间 CAN1 接收。 */
HAL_StatusTypeDef UpperGimbal_Init(CAN_HandleTypeDef *link, CAN_HandleTypeDef *motorBus,
                                  const NeckPitch_InitTypeDef *config)
{
  if (linkCAN != NULL || link == NULL || link->Instance != CAN1) return HAL_ERROR;
#if defined(RM2027_UPPER_TRANSPORT)
  if (UpperTransport_Init(link, motorBus) != HAL_OK) return HAL_ERROR;
#endif
  motorCAN = motorBus;
  if (NeckPitch_Init(motorBus, config) != HAL_OK) return HAL_ERROR;
  uint32_t rxID = FOLD_COMMAND_ID;
  CAN_FilterTypeDef linkFilter = {0};
  linkFilter.FilterBank = 0U;
  linkFilter.SlaveStartFilterBank = 14U;
  linkFilter.FilterMode = CAN_FILTERMODE_IDLIST;
  linkFilter.FilterScale = CAN_FILTERSCALE_16BIT;
  linkFilter.FilterFIFOAssignment = CAN_FILTER_FIFO1;
  linkFilter.FilterActivation = ENABLE;
  linkFilter.FilterIdHigh = linkFilter.FilterIdLow = rxID << 5;
  linkFilter.FilterMaskIdHigh = linkFilter.FilterMaskIdLow = rxID << 5;
#if defined(RM2027_UPPER_TRANSPORT)
  /* 同一 FIFO 接收折叠命令和 v2 控制，由 ReceiveAction 分发。 */
  linkFilter.FilterIdLow = linkFilter.FilterMaskIdLow = TWO_BOARD_CONTROL_ID << 5;
#endif
  if (HAL_CAN_ConfigFilter(link, &linkFilter) != HAL_OK || HAL_CAN_Start(link) != HAL_OK) return HAL_ERROR;
  linkCAN = link;
  return HAL_OK;
}

static void PutWord(uint8_t *data, uint16_t word)
{
  data[0] = (uint8_t)word;
  data[1] = (uint8_t)(word >> 8);
}

static void PutScaled(uint8_t *data, float value, float scale)
{
  float scaled = isfinite(value) ? value * scale : 0.0f;
  PutWord(data, (uint16_t)(int16_t)fminf(32767.0f, fmaxf(-32768.0f, scaled)));
}

/** @brief 优先保留状态回传，每轮最多提交一帧颈部遥测。 */
static void Report(uint32_t now)
{
#if defined(RM2027_NECK_TUNE)
  const uint32_t motionPeriod = 5U;
  bool waveDue = now - waveTick >= 5U;
#else
  const uint32_t motionPeriod = 200U;
  bool waveDue = false;
#endif
  if (!waveDue && now - lastSendTick < 50U && now - diagnosticTick < 200U &&
      now - motionReportTick < motionPeriod && now - gainsTick < 100U &&
      now - commandTick < 50U && now - gainObservationTick < 50U && now - rawTick < 50U) return;
  if (HAL_CAN_GetTxMailboxesFreeLevel(linkCAN) == 0U) return;
  NeckPitch_StatusTypeDef status;
  if (!NeckPitch_ReadStatus(&status)) return;
  CAN_TxHeaderTypeDef header = {.IDE = CAN_ID_STD, .RTR = CAN_RTR_DATA, .DLC = 8U};
  uint8_t data[8] = {0};
  uint32_t *sentTick;
  uint8_t mitFlags = (status.LastMIT.Phase << 2) | (status.LastMIT.TargetReached ? 2U : 0U) |
      (status.LastMIT.Valid ? 1U : 0U);
  if (now - lastSendTick >= 50U)
  {
    header.StdId = TWO_BOARD_FOLD_STATUS_ID;
    sentTick = &lastSendTick;
    data[0] = status.Phase;
    data[1] = status.Flags;
    PutScaled(data + 2, status.MeasuredRad, 1000.0f);
    PutScaled(data + 4, status.TargetRad, 1000.0f);
    PutScaled(data + 6, status.CommandRadps, 1000.0f);
  }
  else if (now - diagnosticTick >= 200U)
  {
    header.StdId = TWO_BOARD_FOLD_DIAG_ID;
    sentTick = &diagnosticTick;
    PutWord(data, status.ReceivedFrames);
    PutWord(data + 2, status.LastCANID);
    data[4] = status.LastData0;
    data[5] = status.LastData1;
    data[6] = status.CANError;
    data[7] = status.FaultReason;
  }
  else if (now - motionReportTick >= motionPeriod)
  {
    header.StdId = TWO_BOARD_FOLD_MOTION_ID;
    sentTick = &motionReportTick;
    PutScaled(data, status.ActualRadps, 1000.0f);
    PutScaled(data + 2, status.ActualTorqueNm, 1000.0f);
    PutScaled(data + 4, status.PeakTorqueNm, 1000.0f);
    data[6] = status.MotorState;
    data[7] = status.Flags & 1U;
  }
  else if (now - gainsTick >= 100U)
  {
    header.StdId = TWO_BOARD_FOLD_GAINS_ID;
    sentTick = &gainsTick;
    data[0] = 0xB3U;
    PutScaled(data + 2, status.TravelKp, 100.0f);
    PutScaled(data + 4, status.TravelKi, 100.0f);
    PutScaled(data + 6, status.TravelKd, 100.0f);
  }
  else if (now - commandTick >= 50U)
  {
    header.StdId = TWO_BOARD_FOLD_CMD_ID;
    sentTick = &commandTick;
    data[0] = 0xB5U;
    data[1] = mitFlags;
    PutScaled(data + 2, status.LastMIT.PositionRad, 1000.0f);
    PutScaled(data + 4, status.LastMIT.VelocityRadps, 1000.0f);
    PutScaled(data + 6, status.LastMIT.TorqueNm, 1000.0f);
  }
  else if (now - gainObservationTick >= 50U)
  {
    header.StdId = TWO_BOARD_FOLD_HOLD_GAIN_ID;
    sentTick = &gainObservationTick;
    data[0] = 0xB6U;
    data[1] = mitFlags;
    PutScaled(data + 2, status.LastMIT.Kp, 100.0f);
    PutScaled(data + 4, status.LastMIT.Kd, 1000.0f);
    PutWord(data + 6, status.FeedbackSequence);
  }
  else if (now - rawTick >= 50U)
  {
    header.StdId = TWO_BOARD_FOLD_SERVO_RAW_ID;
    sentTick = &rawTick;
    data[0] = 0xB7U;
    data[1] = (status.Flags & 1U) | (status.PitchFeedbackFresh ? 2U : 0U) |
        (status.PitchEnabled ? 4U : 0U) | (status.MotorState == 1U ? 8U : 0U) |
        ((status.Flags & 64U) != 0U ? 16U : 0U);
    PutWord(data + 2, status.NeckRaw);
    PutWord(data + 4, status.PitchRaw);
    PutScaled(data + 6, status.PitchMeasuredRad, 1000.0f);
  }
#if defined(RM2027_NECK_TUNE)
  else if (waveDue && (status.Flags & 1U) != 0U &&
      status.FeedbackSequence != lastWaveSample)
  {
    header.StdId = TWO_BOARD_FOLD_WAVE_ID;
    sentTick = &waveTick;
    PutScaled(data, status.MeasuredRad, 5000.0f);
    PutScaled(data + 2, status.TargetRad, 5000.0f);
    PutScaled(data + 4, status.CommandRadps, 1000.0f);
    PutScaled(data + 6, status.ActualRadps, 1000.0f);
  }
#endif
  else return;

  uint32_t mailbox;
  if (HAL_CAN_AddTxMessage(linkCAN, &header, data, &mailbox) == HAL_OK)
  {
    *sentTick = now;
#if defined(RM2027_NECK_TUNE)
    if (header.StdId == TWO_BOARD_FOLD_WAVE_ID) lastWaveSample = status.FeedbackSequence;
#endif
  }
}

/** @brief 接收板间动作后轮询执行模块，再发送双板遥测。 */
void UpperGimbal_Poll(void)
{
  if (linkCAN == NULL) return;
  ReceiveAction();
#if defined(RM2027_UPPER_TRANSPORT)
  UpperTransport_PreparePitch();
  NeckPitch_PollWithTxSlot(!UpperTransport_ReserveFrictionSlot(HAL_GetTick()));
  UpperTransport_Poll();
#else
  NeckPitch_Poll();
#endif
  Report(HAL_GetTick());
}

#endif
