/**
  * @file    Friction_Wheels.c
  * @brief   上板双 M3508 摩擦轮速度环，低频台架参数按实际周期换算。
  */
#include "Shoot/Friction_Wheels.h"
#include "3508_Driver.h"
#include "Common/CAN_Tx.h"
#include <math.h>

#define FRICTION_COMMAND_ID 0x200U      /*!< 上板 C620 ID 3、4 的电流组帧。 */

typedef struct
{
  float Kp;
  float Ki;
  float Kd;
  float Sign;
} Friction_Params;

static const Friction_Params parameters[FRICTION_WHEEL_COUNT] = {
  {FRICTION_KP_RIGHT, FRICTION_KI_RIGHT, FRICTION_KD_RIGHT, FRICTION_SIGN_RIGHT},
  {FRICTION_KP_LEFT, FRICTION_KI_LEFT, FRICTION_KD_LEFT, FRICTION_SIGN_LEFT}
};

static CAN_HandleTypeDef *canBus;
static TestCAN_TxTypeDef frictionTx;
static bool driveFramePending;
static M3508_HandleTypeDef motors[FRICTION_WHEEL_COUNT];
static Friction_WheelState wheels[FRICTION_WHEEL_COUNT];
static bool initialized;
static bool running;
static bool faulted;
static bool ready;
static uint32_t lastControlTick;
static uint32_t lastSendTick;
static uint32_t readySinceTick;
static uint8_t stopFrames;
static bool braking;
static uint32_t brakeStartTick;
static uint32_t brakeStillTick;

static bool FeedbackFresh(const Friction_WheelState *wheel, uint32_t now)
{
  /* ISR 可能把时间戳更新到与主循环快照 now 相同的下一毫秒，负差值视为刚更新。 */
  int32_t ageMs = (int32_t)(now - wheel->LastRxTick);
  return wheel->Seen && ageMs <= (int32_t)FRICTION_FEEDBACK_TIMEOUT_MS;
}

static void ResetWheel(Friction_WheelState *wheel)
{
  wheel->FilteredRPM = (float)wheel->RawRPM;
  wheel->PreviousFilteredRPM = wheel->FilteredRPM;
  wheel->DerivativeFiltered = 0.0f;
  wheel->TargetRPM = (float)wheel->RawRPM;
  wheel->Integral = 0.0f;
  wheel->Output = 0;
}

static void StopAll(void)
{
  if (driveFramePending && frictionTx.Pending) TestCAN_Abort(&frictionTx);
  driveFramePending = false;
  for (unsigned i = 0U; i < FRICTION_WHEEL_COUNT; ++i)
  {
    Friction_WheelState *wheel = &wheels[i];
    wheel->FinalTargetRPM = 0.0f;
    wheel->Integral = 0.0f;
    wheel->Output = 0;
  }
  running = false;
  ready = false;
  readySinceTick = 0U;
  braking = false;
}

/* 与折叠轴共用邮箱跟踪，复用邮箱前先保存上一帧结果。 */
static HAL_StatusTypeDef SendCommand(uint32_t now, bool force)
{
  if (!force && (uint32_t)(now - lastSendTick) < FRICTION_SEND_PERIOD_MS)
  {
    return HAL_BUSY;
  }
  CAN_TxHeaderTypeDef header = {
    .StdId = FRICTION_COMMAND_ID,
    .IDE = CAN_ID_STD,
    .RTR = CAN_RTR_DATA,
    .DLC = 8U
  };
  uint8_t data[8] = {0};
  for (unsigned i = 0U; i < FRICTION_WHEEL_COUNT; ++i)
  {
    int32_t value = wheels[i].Output;
    if (value > 32767) value = 32767;
    if (value < -32768) value = -32768;
    uint8_t offset = motors[i].CommandOffset;
    data[offset] = (uint8_t)((uint16_t)(int16_t)value >> 8);
    data[offset + 1U] = (uint8_t)((uint16_t)(int16_t)value & 0xFFU);
  }
  HAL_StatusTypeDef status = TestCAN_Send(canBus, &header, data, &frictionTx);
  if (status == HAL_OK)
  {
    lastSendTick = now;
    driveFramePending = running && (wheels[0].Output != 0 || wheels[1].Output != 0);
  }
  return status;
}

bool Friction_Init(CAN_HandleTypeDef *can)
{
  if (can == NULL)
  {
    return false;
  }
  canBus = can;
  initialized = false;
  running = false;
  faulted = false;
  ready = false;
  lastControlTick = 0U;
  lastSendTick = 0U;
  readySinceTick = 0U;
  stopFrames = 0U;
  braking = false;
  brakeStartTick = 0U;
  brakeStillTick = 0U;
  const uint8_t ids[FRICTION_WHEEL_COUNT] = {FRICTION_RIGHT_ID, FRICTION_LEFT_ID};
  for (unsigned i = 0U; i < FRICTION_WHEEL_COUNT; ++i)
  {
    M3508_InitTypeDef config = {.CAN = can, .MotorID = ids[i]};
    if (M3508_Init(&motors[i], &config) != HAL_OK)
    {
      return false;
    }
    wheels[i] = (Friction_WheelState){0};
  }
  initialized = true;
  return true;
}

HAL_StatusTypeDef Friction_ConfigureFilter(CAN_HandleTypeDef *can)
{
  if (!initialized || can == NULL || can != canBus)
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
  filter.FilterIdHigh = filter.FilterIdLow = motors[0].FeedbackID << 5;
  filter.FilterMaskIdHigh = filter.FilterMaskIdLow = motors[1].FeedbackID << 5;
  return HAL_CAN_ConfigFilter(can, &filter);
}

bool Friction_ParseFeedback(const CAN_RxHeaderTypeDef *header, const uint8_t data[8])
{
  if (!initialized || header == NULL || data == NULL ||
      header->IDE != CAN_ID_STD || header->RTR != CAN_RTR_DATA || header->DLC != 8U)
  {
    return false;
  }
  for (unsigned i = 0U; i < FRICTION_WHEEL_COUNT; ++i)
  {
    if (header->StdId == motors[i].FeedbackID)
    {
      Friction_WheelState *wheel = &wheels[i];
      wheel->RawRPM = (int16_t)(((uint16_t)data[2] << 8) | data[3]);
      wheel->CurrentRaw = (int16_t)(((uint16_t)data[4] << 8) | data[5]);
      wheel->Temperature = data[6];
      wheel->ErrorCode = data[7];
      wheel->LastRxTick = HAL_GetTick();
      wheel->Seen = true;
      return true;
    }
  }
  return false;
}

/** @brief 供上板调度查询，只有有待发动作时才抢占一次双轴发送时隙。 */
bool Friction_SendDue(uint32_t now, bool enable)
{
  if (!initialized) return false;
  if (running && !enable) return true;
  if (enable && !running && !faulted)
  {
    return FeedbackFresh(&wheels[FRICTION_WHEEL_RIGHT], now) &&
           FeedbackFresh(&wheels[FRICTION_WHEEL_LEFT], now);
  }
  return (enable || braking || stopFrames != 0U) &&
      now - lastSendTick >= FRICTION_SEND_PERIOD_MS;
}

void Friction_Poll(uint32_t now, bool enable)
{
  if (!initialized)
  {
    return;
  }
  if (!enable)
  {
    if (faulted)
    {
      if (running || braking || ready)
      {
        StopAll();
      }
      faulted = false;
      if (stopFrames != 0U && SendCommand(now, false) == HAL_OK)
      {
        stopFrames--;
      }
      return;
    }
    if (running || ready)
    {
      StopAll();
      if (FeedbackFresh(&wheels[FRICTION_WHEEL_RIGHT], now) &&
          FeedbackFresh(&wheels[FRICTION_WHEEL_LEFT], now) &&
          (fabsf((float)wheels[FRICTION_WHEEL_RIGHT].RawRPM) > FRICTION_BRAKE_SPEED_RPM ||
           fabsf((float)wheels[FRICTION_WHEEL_LEFT].RawRPM) > FRICTION_BRAKE_SPEED_RPM))
      {
        braking = true;
        brakeStartTick = now;
        brakeStillTick = 0U;
        lastControlTick = now - 1U;
      }
      else
      {
        stopFrames = 10U;
      }
    }
    if (braking)
    {
      if (!FeedbackFresh(&wheels[FRICTION_WHEEL_RIGHT], now) ||
          !FeedbackFresh(&wheels[FRICTION_WHEEL_LEFT], now))
      {
        for (unsigned i = 0U; i < FRICTION_WHEEL_COUNT; ++i)
        {
          wheels[i].Output = 0;
        }
        braking = false;
        stopFrames = 10U;
        if (SendCommand(now, true) == HAL_OK)
        {
          stopFrames--;
        }
        return;
      }
      if (now != lastControlTick)
      {
        lastControlTick = now;
        bool stopped = true;
        for (unsigned i = 0U; i < FRICTION_WHEEL_COUNT; ++i)
        {
          Friction_WheelState *wheel = &wheels[i];
          float output = -FRICTION_BRAKE_KP_RAW_PER_RPM * (float)wheel->RawRPM;
          if (output > FRICTION_BRAKE_LIMIT) output = FRICTION_BRAKE_LIMIT;
          if (output < -FRICTION_BRAKE_LIMIT) output = -FRICTION_BRAKE_LIMIT;
          if (!isfinite(output)) output = 0.0f;
          wheel->Output = (int16_t)output;
          wheel->FinalTargetRPM = 0.0f;
          wheel->TargetRPM = 0.0f;
          wheel->Integral = 0.0f;
          if (fabsf((float)wheel->RawRPM) > FRICTION_BRAKE_SPEED_RPM)
          {
            stopped = false;
          }
        }
        if (stopped)
        {
          if (brakeStillTick == 0U) brakeStillTick = now;
        }
        else
        {
          brakeStillTick = 0U;
        }
        if ((brakeStillTick != 0U && (uint32_t)(now - brakeStillTick) >= FRICTION_BRAKE_HOLD_MS) ||
            (uint32_t)(now - brakeStartTick) >= FRICTION_BRAKE_TIMEOUT_MS)
        {
          for (unsigned i = 0U; i < FRICTION_WHEEL_COUNT; ++i)
          {
            wheels[i].Output = 0;
          }
          braking = false;
          stopFrames = 10U;
        }
      }
      if (braking)
      {
        (void)SendCommand(now, false);
      }
      else if (stopFrames != 0U && SendCommand(now, true) == HAL_OK)
      {
        stopFrames--;
      }
      return;
    }
    faulted = false;
    if (stopFrames != 0U)
    {
      if (SendCommand(now, false) == HAL_OK)
      {
        stopFrames--;
      }
    }
    return;
  }
  if (braking)
  {
    braking = false;
    stopFrames = 0U;
    for (unsigned i = 0U; i < FRICTION_WHEEL_COUNT; ++i)
    {
      wheels[i].Output = 0;
    }
  }
  if (!running)
  {
    if (faulted)
    {
      (void)SendCommand(now, false);
      return;
    }
    if (!FeedbackFresh(&wheels[FRICTION_WHEEL_RIGHT], now) ||
        !FeedbackFresh(&wheels[FRICTION_WHEEL_LEFT], now))
    {
      ready = false;
      return;
    }
    for (unsigned i = 0U; i < FRICTION_WHEEL_COUNT; ++i)
    {
      Friction_WheelState *wheel = &wheels[i];
      ResetWheel(wheel);
      wheel->FinalTargetRPM = parameters[i].Sign * FRICTION_TARGET_RPM;
      if (fabsf((float)wheel->RawRPM) < FRICTION_START_FF_RPM_WIN)
      {
        wheel->Integral = wheel->FinalTargetRPM > 0.0f
            ? FRICTION_START_FF_RAW : -FRICTION_START_FF_RAW;
      }
    }
    if (faulted)
    {
      StopAll();
      (void)SendCommand(now, true);
      return;
    }
    running = true;
    ready = false;
    readySinceTick = 0U;
    lastControlTick = now - 1U;
    lastSendTick = now - FRICTION_SEND_PERIOD_MS;
  }

  for (unsigned i = 0U; i < FRICTION_WHEEL_COUNT; ++i)
  {
    if (!FeedbackFresh(&wheels[i], now))
    {
      faulted = true;
    }
  }
  if (faulted)
  {
    StopAll();
    stopFrames = 10U;
    if (SendCommand(now, true) == HAL_OK)
    {
      stopFrames--;
    }
    return;
  }
  if (now == lastControlTick)
  {
    (void)SendCommand(now, false);
    return;
  }
  uint32_t elapsedMs = now - lastControlTick;
  lastControlTick = now;
  if (elapsedMs > 50U)
  {
    elapsedMs = 50U;
  }
  float dt = (float)elapsedMs * 0.001f;
  float alphaFb = 1.0f - powf(1.0f - FRICTION_FB_ALPHA_1MS, (float)elapsedMs);
  float alphaD = 1.0f - powf(1.0f - FRICTION_D_ALPHA_1MS, (float)elapsedMs);
  bool bothInWindow = true;
  for (unsigned i = 0U; i < FRICTION_WHEEL_COUNT; ++i)
  {
    Friction_WheelState *wheel = &wheels[i];
    const Friction_Params *p = &parameters[i];
    float difference = wheel->FinalTargetRPM - wheel->TargetRPM;
    float rampStep = FRICTION_RAMP_RPM_S * dt;
    if (difference > rampStep) difference = rampStep;
    if (difference < -rampStep) difference = -rampStep;
    wheel->TargetRPM += difference;

    wheel->FilteredRPM += alphaFb * ((float)wheel->RawRPM - wheel->FilteredRPM);
    float rawDerivative = -(wheel->FilteredRPM - wheel->PreviousFilteredRPM) / dt;
    wheel->PreviousFilteredRPM = wheel->FilteredRPM;
    wheel->DerivativeFiltered += alphaD * (rawDerivative - wheel->DerivativeFiltered);

    float error = wheel->TargetRPM - wheel->FilteredRPM;
    float output = p->Kp * error + wheel->Integral + p->Kd * wheel->DerivativeFiltered;
    float limit = FRICTION_OUTPUT_LIMIT;
    if (!((output >= limit && error > 0.0f) || (output <= -limit && error < 0.0f)))
    {
      wheel->Integral += p->Ki * error * dt;
      if (wheel->Integral > limit) wheel->Integral = limit;
      if (wheel->Integral < -limit) wheel->Integral = -limit;
    }
    output = p->Kp * error + wheel->Integral + p->Kd * wheel->DerivativeFiltered;
    if (output > limit) output = limit;
    if (output < -limit) output = -limit;
    if (!isfinite(output))
    {
      faulted = true;
      output = 0.0f;
    }
    wheel->Output = (int16_t)output;
    if (fabsf(wheel->FilteredRPM - wheel->FinalTargetRPM) > FRICTION_READY_WINDOW_RPM)
    {
      bothInWindow = false;
    }
  }
  if (faulted)
  {
    StopAll();
    (void)SendCommand(now, true);
    return;
  }
  if (bothInWindow)
  {
    if (readySinceTick == 0U)
    {
      readySinceTick = now;
    }
    ready = (uint32_t)(now - readySinceTick) >= FRICTION_READY_STABLE_MS;
  }
  else
  {
    readySinceTick = 0U;
    ready = false;
  }
  (void)SendCommand(now, false);
}

bool Friction_IsRunning(void) { return running; }
bool Friction_IsReady(void) { return ready; }
bool Friction_HasFault(void) { return faulted; }

uint8_t Friction_FeedbackMask(void)
{
  uint8_t mask = 0U;
  uint32_t now = HAL_GetTick();
  if (initialized)
  {
    if (FeedbackFresh(&wheels[FRICTION_WHEEL_RIGHT], now)) mask |= 1U;
    if (FeedbackFresh(&wheels[FRICTION_WHEEL_LEFT], now)) mask |= 2U;
  }
  return mask;
}

const Friction_WheelState *Friction_GetWheel(unsigned index)
{
  if (!initialized || index >= FRICTION_WHEEL_COUNT)
  {
    return NULL;
  }
  return &wheels[index];
}
