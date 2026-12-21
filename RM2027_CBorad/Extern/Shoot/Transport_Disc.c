/**
  * @file    Transport_Disc.c
  * @brief   按 FeedSequence 消费下板运输拨盘事件；单球角度待导槽实测确认。
  */
#include "Board_Config.h"
#if RM2027_BOARD_ROLE == RM2027_ROLE_LOWER
#include "Shoot/Transport_Disc.h"
#include "2006_Driver.h"
#include "Remote_Control/OperatingMode.h"
#include "Common/CAN_Tx.h"
#include <math.h>

#ifndef DISC_SHOT_OUTPUT_DEG
#define DISC_SHOT_OUTPUT_DEG 180.0f   /* 单次拨弹角度回调到 180°，速度提高由转速环路完成。 */
#endif
#ifndef DISC_GEAR_RATIO
#define DISC_GEAR_RATIO 36.0f         /* M2006 P36 手册 36:1；手动转一圈实测编码器 284583 counts 验证。 */
#endif
#ifndef DISC_DIRECTION_SIGN
#define DISC_DIRECTION_SIGN (+1.0f)   /* 推球正方向；实车方向待核对。 */
#endif
#ifndef DISC_COUNTS_PER_REV
#define DISC_COUNTS_PER_REV 8192.0f  /*!< 转子每圈的编码器计数。 */
#endif
#ifndef DISC_CURRENT_LIMIT
#define DISC_CURRENT_LIMIT 5000.0f    /* C610 原始值 5000 ≈ 5 A。 */
#endif
#ifndef DISC_ANGLE_KP
#define DISC_ANGLE_KP 12.0f           /* 拨盘速度再加大：角度环 P 提高到 12.0。 */
#endif
#ifndef DISC_ANGLE_MAX_SPEED_RADPS
#define DISC_ANGLE_MAX_SPEED_RADPS 376.9911184f /* 3600 转子 rpm，拨盘速度加大。 */
#endif
#ifndef DISC_SPEED_KP_PER_RPM
#define DISC_SPEED_KP_PER_RPM 10.0f   /* 沿用台架速度环 P（等价 95.49 command/(rad/s)）。 */
#define DISC_SPEED_KI_PER_RPM_S 50.0f /* 带载积分，消除静摩擦造成的稳态位置误差。 */
#define DISC_SPEED_I_LIMIT 800.0f     /* 积分限幅，避免低速起步饱和冲击。 */
#endif
#ifndef DISC_FEEDBACK_ALPHA_1MS
#define DISC_FEEDBACK_ALPHA_1MS 0.15f  /*!< 1 ms 周期下的转速低通系数。 */
#endif
#ifndef DISC_SETTLE_ANGLE_RAD
#define DISC_SETTLE_ANGLE_RAD 0.26179939f /* 转子侧 15°。 */
#endif
#ifndef DISC_SETTLE_SPEED_RADPS
#define DISC_SETTLE_SPEED_RADPS 3.14159265f /* 转子侧 180°/s。 */
#endif
#ifndef DISC_SETTLE_HOLD_MS
#define DISC_SETTLE_HOLD_MS 60U  /*!< 位置和速度同时到位的最短持续时间，ms。 */
#endif
#ifndef DISC_SINGLE_TIMEOUT_MS
#define DISC_SINGLE_TIMEOUT_MS 20000U  /*!< 每次 18 转子圈按 20 s 上限判断带载阻滞。 */
#endif
#ifndef DISC_FEEDBACK_MS
#define DISC_FEEDBACK_MS 50U  /*!< 拨盘反馈有效期，ms。 */
#endif
#define DISC_PERIOD_MS 1U /* 沿用台架 1 ms 角度/速度环，避免 10 ms 采样失稳 */
#define DISC_STOP_PERIOD_MS 10U /* 空闲/停车零电流帧发送周期，避免 1 kHz 刷总线 */
#define TWO_PI_RAD 6.28318530717958647692f  /*!< 转子一圈的弧度。 */

static M2006_HandleTypeDef disc;
static TestCAN_TxTypeDef transmission;
static volatile uint32_t feedbackTick;
static volatile int16_t rotorRPM;
static volatile int16_t currentRaw;
static volatile uint8_t errorCode;
static volatile int32_t positionCounts;
static volatile uint16_t lastAngle;
static volatile bool angleValid;
static volatile bool received;
static uint32_t lastPoll;
static uint32_t lastSendTick;
static int16_t requestedCurrent;
static int16_t queuedCurrent;

static uint8_t state;
static uint8_t pendingBalls;
static uint8_t fault;
static Disc_EndReason endReason;
static float targetCounts;
static float filteredRpm;
static float speedIntegral;
static bool filterValid;
static uint32_t shotStart;
static uint32_t settleMs;
static uint32_t lastFeedSequence;
static bool sequenceValid;

static float BallCounts(void)
{
  return DISC_SHOT_OUTPUT_DEG * DISC_GEAR_RATIO / 360.0f * DISC_COUNTS_PER_REV;
}

static float SignedBallCounts(void)
{
  return DISC_DIRECTION_SIGN * BallCounts();
}

static bool Permission(void)
{
  const Lower_ControlTypeDef *control = LowerControl_Read();
  return LowerMode_Allows(LOWER_DISC) && control->Source == CONTROL_RADIO &&
      control->Ready && !control->Stop && control->Raised &&
      control->FrictionRequested && control->FrictionReady;
}

static void ResetExecution(uint8_t faultCode, Disc_EndReason reason)
{
  state = 0U;
  pendingBalls = 0U;
  fault = faultCode;
  endReason = reason;
  settleMs = 0U;
  filterValid = false;
  requestedCurrent = 0;
}

HAL_StatusTypeDef Disc_TestInit(CAN_HandleTypeDef *can)
{
  M2006_InitTypeDef config = {.CAN = can, .MotorID = 5U};
  if (disc.CAN != NULL || M2006_Init(&disc, &config) != HAL_OK)
  {
    return HAL_ERROR;
  }
  CAN_FilterTypeDef filter = {0};
  filter.FilterBank = 15U;
  filter.SlaveStartFilterBank = 14U;
  filter.FilterMode = CAN_FILTERMODE_IDLIST;
  filter.FilterScale = CAN_FILTERSCALE_16BIT;
  filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
  filter.FilterActivation = ENABLE;
  filter.FilterIdHigh = filter.FilterIdLow = disc.FeedbackID << 5;
  filter.FilterMaskIdHigh = filter.FilterMaskIdLow = disc.FeedbackID << 5;
  if (HAL_CAN_ConfigFilter(can, &filter) != HAL_OK)
  {
    disc.CAN = NULL;
    return HAL_ERROR;
  }
  lastPoll = HAL_GetTick();
  lastSendTick = 0U;
  state = 0U;
  pendingBalls = 0U;
  fault = 0U;
  targetCounts = 0.0f;
  filteredRpm = 0.0f;
  filterValid = false;
  requestedCurrent = 0;
  queuedCurrent = 0;
  lastFeedSequence = 0U;
  sequenceValid = false;
  return HAL_OK;
}

void Disc_ParseFeedback(const CAN_RxHeaderTypeDef *header, const uint8_t data[8])
{
  if (header == NULL || data == NULL || disc.CAN == NULL || header->StdId != disc.FeedbackID ||
      header->IDE != CAN_ID_STD || header->RTR != CAN_RTR_DATA || header->DLC != 8U)
  {
    return;
  }
  uint16_t angle = (uint16_t)(((uint16_t)data[0] << 8) | data[1]);
  int32_t delta = 0;
  if (angle >= DISC_COUNTS_PER_REV) return;
  if (!angleValid || HAL_GetTick() - feedbackTick > DISC_FEEDBACK_MS)
  {
    lastAngle = angle;
    angleValid = true;
  }
  else
  {
    int16_t step = (int16_t)(uint16_t)(angle - lastAngle);
    if (step > 4096) step = (int16_t)(step - 8192);
    if (step < -4096) step = (int16_t)(step + 8192);
    delta = step;
    lastAngle = angle;
  }
  uint32_t irq = __get_PRIMASK();
  __disable_irq();
  positionCounts += delta;
  rotorRPM = (int16_t)(((uint16_t)data[2] << 8) | data[3]);
  currentRaw = (int16_t)(((uint16_t)data[4] << 8) | data[5]);
  errorCode = data[7];
  feedbackTick = HAL_GetTick();
  received = true;
  __set_PRIMASK(irq);
}

static void SendCurrent(int16_t current, uint32_t now)
{
  if (transmission.Pending)
  {
    return;
  }
  if (current != 0)
  {
    if ((uint32_t)(now - lastSendTick) < DISC_PERIOD_MS)
    {
      return;
    }
  }
  else if (queuedCurrent == 0 && (uint32_t)(now - lastSendTick) < DISC_STOP_PERIOD_MS)
  {
    return;
  }
  CAN_TxHeaderTypeDef header = {
    .StdId = disc.CommandID, .IDE = CAN_ID_STD, .RTR = CAN_RTR_DATA, .DLC = 8U
  };
  uint8_t data[8] = {0};
  data[disc.CommandOffset] = (uint8_t)((uint16_t)current >> 8);
  data[disc.CommandOffset + 1U] = (uint8_t)current;
  HAL_StatusTypeDef status = TestCAN_Send(disc.CAN, &header, data, &transmission);
  if (status == HAL_OK)
  {
    queuedCurrent = current;
    lastSendTick = now;
  }
}

static void StartFeed(uint32_t now, int32_t position, int16_t rpm, uint8_t count)
{
  state = 1U;
  pendingBalls = count;
  fault = 0U;
  endReason = DISC_END_NONE;
  targetCounts = (float)position + SignedBallCounts();
  filteredRpm = (float)rpm;
  filterValid = true;
  speedIntegral = 0.0f;
  settleMs = 0U;
  shotStart = now;
  lastPoll = now;
}

/** @brief 主循环调用：按 FeedSequence 消费吐球事件，权限/反馈失效立即停止。 */
void Disc_TestPoll(void)
{
  if (disc.CAN == NULL)
  {
    return;
  }
  TestCAN_TxPoll();
  uint32_t irq = __get_PRIMASK();
  __disable_irq();
  uint32_t now = HAL_GetTick();
  bool fresh = received && (uint32_t)(now - feedbackTick) <= DISC_FEEDBACK_MS;
  int32_t position = positionCounts;
  int16_t rpm = rotorRPM;
  uint8_t error = errorCode;
  __set_PRIMASK(irq);

  const Lower_ControlTypeDef *control = LowerControl_Read();
  if (!sequenceValid)
  {
    lastFeedSequence = control->FeedSequence;
    sequenceValid = true;
  }
  bool permitted = Permission();
  if (!permitted)
  {
    if (state != 0U || pendingBalls != 0U)
    {
      ResetExecution(0U, DISC_END_PERMISSION);
    }
    lastFeedSequence = control->FeedSequence;
    if (transmission.Pending && queuedCurrent != 0)
    {
      TestCAN_Abort(&transmission);
    }
    requestedCurrent = 0;
    SendCurrent(0, now);
    return;
  }

  bool newEvent = control->FeedSequence != lastFeedSequence;
  if (newEvent)
  {
    lastFeedSequence = control->FeedSequence;
    if (state == 0U && (control->FeedCount == 1U || control->FeedCount == 4U))
    {
      if (!fresh || error != 0U)
      {
        fault = !fresh ? 2U : 4U;
        endReason = !fresh ? DISC_END_FEEDBACK : DISC_END_MOTOR;
      }
      else
      {
        StartFeed(now, position, rpm, control->FeedCount);
      }
    }
  }

  if (state == 0U)
  {
    requestedCurrent = 0;
    if (transmission.Pending && queuedCurrent != 0)
    {
      TestCAN_Abort(&transmission);
    }
    SendCurrent(0, now);
    return;
  }

  if (!fresh)
  {
    ResetExecution(2U, DISC_END_FEEDBACK);
    if (transmission.Pending && queuedCurrent != 0) TestCAN_Abort(&transmission);
    SendCurrent(0, now);
    return;
  }
  if (error != 0U)
  {
    ResetExecution(4U, DISC_END_MOTOR);
    if (transmission.Pending && queuedCurrent != 0) TestCAN_Abort(&transmission);
    SendCurrent(0, now);
    return;
  }
  if ((uint32_t)(now - shotStart) >= DISC_SINGLE_TIMEOUT_MS)
  {
    ResetExecution(1U, DISC_END_TIMEOUT);
    if (transmission.Pending && queuedCurrent != 0) TestCAN_Abort(&transmission);
    SendCurrent(0, now);
    return;
  }

  if ((uint32_t)(now - lastPoll) >= DISC_PERIOD_MS)
  {
    uint32_t elapsedMs = now - lastPoll;
    if (elapsedMs > 50U) elapsedMs = 50U;
    lastPoll = now;
    float dt = (float)elapsedMs * 0.001f;
    float alpha = 1.0f - powf(1.0f - DISC_FEEDBACK_ALPHA_1MS, (float)elapsedMs);
    if (!filterValid)
    {
      filteredRpm = (float)rpm;
      filterValid = true;
    }
    else
    {
      filteredRpm += alpha * ((float)rpm - filteredRpm);
    }
    float speedRadps = (float)rpm * TWO_PI_RAD / 60.0f;
    float errorCounts = targetCounts - (float)position;
    float errorRad = errorCounts * TWO_PI_RAD / DISC_COUNTS_PER_REV;
    float speedRadpsTarget = DISC_ANGLE_KP * errorRad;
    if (speedRadpsTarget > DISC_ANGLE_MAX_SPEED_RADPS) speedRadpsTarget = DISC_ANGLE_MAX_SPEED_RADPS;
    if (speedRadpsTarget < -DISC_ANGLE_MAX_SPEED_RADPS) speedRadpsTarget = -DISC_ANGLE_MAX_SPEED_RADPS;
    float speedRpmTarget = speedRadpsTarget * 60.0f / TWO_PI_RAD;
    float rawSpeedError = speedRpmTarget - filteredRpm;
    if (DISC_DIRECTION_SIGN * rawSpeedError > 0.0f)
    {
      speedIntegral += DISC_SPEED_KI_PER_RPM_S * DISC_DIRECTION_SIGN * rawSpeedError * dt;
      if (speedIntegral > DISC_SPEED_I_LIMIT) speedIntegral = DISC_SPEED_I_LIMIT;
      if (speedIntegral < 0.0f) speedIntegral = 0.0f;
    }
    if (!isfinite(speedIntegral)) speedIntegral = 0.0f;
    float command = DISC_SPEED_KP_PER_RPM * rawSpeedError;
    if (DISC_DIRECTION_SIGN * command > 0.0f)
    {
      command += DISC_DIRECTION_SIGN * speedIntegral;
    }
    /* 单向拨盘：禁止反向驱动；已过目标时只允许对仍正向旋转的转子制动。 */
    if (DISC_DIRECTION_SIGN * command < 0.0f &&
        (DISC_DIRECTION_SIGN * filteredRpm <= 5.0f || DISC_DIRECTION_SIGN * errorCounts < -1.0f))
    {
      command = 0.0f;
    }
    if (command > DISC_CURRENT_LIMIT) command = DISC_CURRENT_LIMIT;
    if (command < -DISC_CURRENT_LIMIT) command = -DISC_CURRENT_LIMIT;
    if (!isfinite(command)) command = 0.0f;
    requestedCurrent = (int16_t)command;

    bool settled = fabsf(errorRad) <= DISC_SETTLE_ANGLE_RAD &&
        fabsf(speedRadps) <= DISC_SETTLE_SPEED_RADPS;
    if (settled)
    {
      settleMs += elapsedMs;
    }
    else
    {
      settleMs = 0U;
    }
    if (settleMs >= DISC_SETTLE_HOLD_MS)
    {
      settleMs = 0U;
      if (pendingBalls > 0U)
      {
        pendingBalls--;
      }
      if (pendingBalls == 0U)
      {
        state = 0U;
        endReason = DISC_END_SETTLED;
        requestedCurrent = 0;
        speedIntegral = 0.0f;
      }
      else
      {
        targetCounts += SignedBallCounts();
        shotStart = now;
      }
    }
  }
  SendCurrent(requestedCurrent, now);
}

void Disc_Stop(void)
{
  if (disc.CAN == NULL)
  {
    return;
  }
  if (state != 0U) endReason = DISC_END_STOP;
  state = 0U;
  pendingBalls = 0U;
  settleMs = 0U;
  speedIntegral = 0.0f;
  filterValid = false;
  requestedCurrent = 0;
  TestCAN_TxPoll();
  if (transmission.Pending && queuedCurrent != 0)
  {
    TestCAN_Abort(&transmission);
  }
  SendCurrent(0, HAL_GetTick());
}

/** @brief 复制拨盘状态与反馈，不发送控制帧。 */
void Disc_GetStatus(Disc_StatusTypeDef *status)
{
  if (status == NULL)
  {
    return;
  }
  uint32_t irq = __get_PRIMASK();
  __disable_irq();
  status->State = state;
  status->PendingBalls = pendingBalls;
  status->Fault = fault;
  status->PositionCounts = positionCounts;
  status->TargetCounts = targetCounts;
  status->RotorRPM = rotorRPM;
  status->CurrentRaw = currentRaw;
  status->Command = queuedCurrent;
  status->EndReason = endReason;
  status->FeedbackFresh = received && HAL_GetTick() - feedbackTick <= DISC_FEEDBACK_MS;
  status->FeedSequence = lastFeedSequence;
  __set_PRIMASK(irq);
}

#endif
