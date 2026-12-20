/**
  * @file    Fold_Angle_Test.c
  * @brief   外层角度 PI -> 速度限幅 -> MIT 速度给定，测试折叠轴。
  */
#include "Fold_Angle_Test.h"
#if defined(RM2027_UPPER_TRANSPORT)
#include "Upper_Transport.h"
#include "Two_Board.h"
#include "Shoot/Friction_Wheels.h"
#endif
#include "Board_Config.h"
#include "Upper_Board/Upper_Motor_Config.h"
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#define FOLD_COMMAND_ID 0x112U            /*!< CAN1 命令帧 ID，下板向上板请求停止、折叠或升起。 */
#define FOLD_STATUS_ID  0x113U            /*!< CAN1 状态帧 ID，上板向下板报告阶段、角度和目标速度。 */
#define FOLD_DIAGNOSTIC_ID 0x114U         /*!< CAN1 诊断帧 ID，上报 CAN2 接收统计和首次故障原因。 */
#define FOLD_MOTION_ID 0x115U             /*!< CAN1 运动反馈帧 ID，上报实测速度、转矩、转矩峰值和电机状态。 */
#define LINK_TIMEOUT_MS 200U              /*!< 板间通信超时（ms），上板检查命令帧，下板检查状态帧。 */
#define FEEDBACK_TIMEOUT_MS 500U          /*!< 折叠电机反馈有效期（ms），达到时限即判为过期。 */
#define CONTROL_PERIOD_MS 10U             /*!< 角度环标称更新周期（ms），同时限制电机指令的最短发送间隔。 */
#define FEEDBACK_JUMP_RAD 0.20f           /*!< 相邻位置采样允许的最大变化量（rad），超过即触发跳变保护。 */
#define WRONG_DIRECTION_RAD 0.04f         /*!< 角度误差比本次最小误差增加此值（rad）时，开始观察回位。 */
#define DIRECTION_FAULT_RAD 0.12f         /*!< 角度误差比本次最小误差增加此值（rad）时，立即触发反向位移保护。 */
#define DIRECTION_WINDOW_MS 500U          /*!< 回位观察窗口（ms），每个窗口结束时检查回位量。 */
#define RETURN_PROGRESS_RAD 0.005f        /*!< 窗口结束时，角度误差须比窗口内最大值至少减小此量（rad）。 */
#define ACTUAL_SPEED_LIMIT_RADPS 1.50f    /*!< 实测角速度阈值（rad/s），按行程或保持的持续时间判定。 */
#define MOTION_FEEDFORWARD_NM 2.50f       /*!< 升起动作的前馈转矩幅值上限（N·m），给定值随目标速度变化。 */
#define FOLD_FEEDFORWARD_NM 3.50f         /*!< 折叠动作的前馈转矩幅值上限（N·m），给定值随目标速度变化。 */
#define HOLD_KP_FACTOR 2.50f              /*!< 首次到位后，角度环比例增益相对行程增益的倍数。 */
#define HOLD_RECOVERY_MAX_RAD 0.45f       /*!< 保持阶段允许的最大位置偏差（rad），超过立即停机。 */
#define HOLD_RANGE_MARGIN_RAD 0.30f       /*!< 保持阶段两端软限位外的恢复余量（rad）。 */
#define HOLD_OVERSPEED_MS 120U            /*!< 保持阶段实测超速需持续此时间（ms）才判故障。 */
#define TRAVEL_OVERSPEED_MS 100U          /*!< 行程阶段超速持续此时间才判故障，过滤起步峰值。 */
#define FOLD_SPEED_LIMIT_RADPS 0.48f      /*!< 折叠动作的目标角速度绝对值上限（rad/s）。 */
#define DEVICE_TIMEOUT_TICKS 2000U        /*!< 驱动器 CAN 超时计数，每计数 50 μs，2000 对应 100 ms。 */
#define REQUIRED_PARAMETERS 31U           /*!< 参数就绪掩码，位 0～4 分别对应模式、PMAX、VMAX、TMAX、TIMEOUT。 */

#ifndef RM2027_FOLD_LEVEL_CLEARANCE_RAD
#define RM2027_FOLD_LEVEL_CLEARANCE_RAD UPPER_NECK_FOLD_CALIBRATION_RAD /*!< 默认折叠目标和让位边界，rad。 */
#endif
#define ORIGINAL_FOLD_LIMIT_RAD (-0.958f) /*!< 原机构折叠位置，配置的让位边界须位于其升起侧。 */
#define LEVEL_FOLD_LEAD_RAD 0.05f         /*!< 折叠时颈部沿目标方向先行的最大要求，rad。 */
#define LEVEL_PITCH_RATE_RADPS 1.50f      /*!< 下巴 MIT 位置给定的最大变化率，rad/s。 */
#define LEVEL_PROGRESS_MS 10000U          /*!< 两轴让位或追踪无进展的判定窗口，ms。 */
#define LEVEL_PROGRESS_RAD 0.02f          /*!< 窗口内认可的最小角度改善量，rad。 */

enum { FOLD_STOP, FOLD_CLOSED, FOLD_RAISED };
enum { PHASE_STOP, PHASE_WAIT, PHASE_ALIGN, PHASE_ENABLE, PHASE_RUN, PHASE_FAULT };
/* 首次故障的条件位，允许同一采样周期记录多个原因。 */
enum {
  FAULT_DIRECTION = 1U, FAULT_JUMP = 2U, FAULT_SPEED = 4U,
  FAULT_FEEDBACK = 8U, FAULT_LINK = 16U, FAULT_MOTOR = 32U,
  FAULT_SEND = 64U, FAULT_OTHER = 128U,
  FAULT_ARRIVAL_TIMEOUT = 0xFFU  /* 独立故障码，独占诊断字节。 */
};
static CAN_HandleTypeDef *linkCAN;
static UART_HandleTypeDef *console;
static uint32_t lastSendTick;
static uint8_t action;

/**
  * @brief  填写首轮测试参数。
  * @param  config 输出参考角度、外环增益、限速和 MIT 阻尼。
  * @retval None
  */
void FoldAngle_StructInit(FoldAngle_InitTypeDef *config)
{
  if (config == NULL) return;
  *config = (FoldAngle_InitTypeDef){
    .FoldRad = RM2027_FOLD_LEVEL_CLEARANCE_RAD, .RaisedRad = UPPER_NECK_RAISED_RAD, .Kp = 1.5f,
    .VelocityLimit = 0.90f, .MotorKd = 5.0f, .PositionTolerance = 0.05f,
    .Ki = 0.30f, .IntegralLimit = 0.06f
  };
}

#if RM2027_BOARD_ROLE == RM2027_ROLE_UPPER
#include "DM_J4310_2EC_Driver.h"
#include "PID.h"
#include "Common/CAN_Tx.h"

static DMJ4310_HandleTypeDef motor;
static DMJ4310_HandleTypeDef pitch;
static FoldAngle_InitTypeDef settings;
static PID_HandleTypeDef anglePID;
static TestCAN_TxTypeDef request;
static volatile DM_MITRangeTypeDef range;
static volatile uint32_t mode, parameterMask, feedbackTick, feedbackCount, deviceTimeout;
static volatile uint16_t positionRaw, velocityRaw, torqueRaw;
static volatile uint8_t motorState;
static volatile uint16_t pitchPositionRaw, pitchVelocityRaw, pitchTorqueRaw;
static volatile uint32_t pitchFeedbackTick, pitchFeedbackCount;
static volatile uint8_t pitchState;
static volatile uint16_t busReceived, busLastID;
static volatile uint8_t busLastData0, busLastData1;
static uint32_t diagnosticTick, motionReportTick;
static uint8_t phase, previousAction, faultReason;
static bool linkSeen;
static uint32_t linkTick, controlTick, parameterTick, enableTick, runTick;
static unsigned parameterIndex;
static bool txTracked;
static float target, measured, velocity;
static float actualSpeed, actualTorque, peakTorque;
static float closestError, windowPeakError, previousPosition;
static uint32_t directionTick;
static bool watchingDirection;
static bool havePosition, targetReached;
static bool pitchEnableSent, foldClearSent, pitchClearSent, pitchTurn;
static uint32_t overSpeedTick, foldControlTick;
static bool overSpeedActive;
static float neckStart, neckReference, pitchSetpoint, pitchReferenceError;
static uint32_t neckProgressTick, pitchProgressTick, pitchCommandTick;
static bool pitchReleased, pitchWatching;

/** @brief 按两个水平标定点，将颈部实测角映射为下巴水平目标（rad）。 */
static float HorizontalPitchForNeck(float neckRad)
{
  const float slope = (UPPER_PITCH_HORIZONTAL_RAD - UPPER_PITCH_FOLD_HORIZONTAL_RAD) /
                      (UPPER_NECK_RAISED_RAD - UPPER_NECK_FOLD_CALIBRATION_RAD);
  return UPPER_PITCH_FOLD_HORIZONTAL_RAD + slope * (neckRad - UPPER_NECK_FOLD_CALIBRATION_RAD);
}

static void StartLevelMotion(float pitchMeasured, uint32_t now)
{
  neckStart = neckReference = measured;
  pitchSetpoint = pitchMeasured;
  pitchCommandTick = neckProgressTick = pitchProgressTick = now;
  pitchReleased = pitchWatching = false;
}

/** @brief 等颈部沿目标方向让位，再监测下巴实测位置向最终目标的进展。 */
static bool LevelFault(float pitchMeasured, uint32_t now)
{
  float direction = neckStart > settings.FoldRad ? -1.0f : 1.0f;
  float lead = fminf(LEVEL_FOLD_LEAD_RAD, 0.7f * fabsf(settings.FoldRad - neckStart));
  bool ready = measured <= settings.FoldRad;
  if (action == FOLD_CLOSED)
  {
    ready = direction * (measured - neckStart) >= lead ||
            direction * (measured - settings.FoldRad) >= 0.0f;
  }
  if (!ready)
  {
    if (pitchReleased) return true;
    if (direction * (measured - neckReference) >= LEVEL_PROGRESS_RAD)
    {
      neckReference = measured;
      neckProgressTick = now;
    }
    return now - neckProgressTick >= LEVEL_PROGRESS_MS;
  }
  pitchReleased = true;
  float goal = HorizontalPitchForNeck(measured);
  float error = fabsf(goal - pitchMeasured);
  if (error <= settings.PositionTolerance)
  {
    pitchWatching = false;
    return false;
  }
  if (!pitchWatching || pitchReferenceError - error >= LEVEL_PROGRESS_RAD)
  {
    pitchWatching = true;
    pitchReferenceError = error;
    pitchProgressTick = now;
  }
  return now - pitchProgressTick >= LEVEL_PROGRESS_MS;
}


static bool ValidConfig(const FoldAngle_InitTypeDef *config)
{
  return config != NULL && isfinite(config->FoldRad) && isfinite(config->RaisedRad) &&
      config->RaisedRad < config->FoldRad && config->FoldRad < ORIGINAL_FOLD_LIMIT_RAD && isfinite(config->Kp) && config->Kp > 0.0f &&
      isfinite(config->Ki) && config->Ki >= 0.0f &&
      isfinite(config->IntegralLimit) && config->IntegralLimit >= 0.0f &&
      config->IntegralLimit <= config->VelocityLimit && isfinite(config->VelocityLimit) && config->VelocityLimit > 0.0f &&
      isfinite(config->MotorKd) && config->MotorKd > 0.0f && config->MotorKd <= 5.0f &&
      isfinite(config->PositionTolerance) && config->PositionTolerance > 0.0f;
}

static void Stop(void)
{
  velocity = 0.0f;
  PID_Reset(&anglePID);
  havePosition = false;
  targetReached = false;
  watchingDirection = false;
  overSpeedActive = false;
  pitchEnableSent = false;
  pitchTurn = false;
  foldClearSent = false;
  pitchClearSent = false;
  if (request.Pending) TestCAN_Abort(&request);
  txTracked = false;
}

/** @brief 用位置反馈检查是否持续远离目标，短时受推后允许闭环回位。 */
static bool DirectionFault(float error, uint32_t now)
{
  closestError = fminf(closestError, error);
  float retreat = error - closestError;
  if (retreat >= DIRECTION_FAULT_RAD) return true;
  if (retreat <= WRONG_DIRECTION_RAD * 0.5f)
  {
    watchingDirection = false;
    return false;
  }
  if (!watchingDirection)
  {
    if (retreat < WRONG_DIRECTION_RAD) return false;
    watchingDirection = true;
    directionTick = now;
    windowPeakError = error;
  }
  windowPeakError = fmaxf(windowPeakError, error);
  if (now - directionTick < DIRECTION_WINDOW_MS) return false;
  bool stalled = windowPeakError - error < RETURN_PROGRESS_RAD;
  directionTick = now;
  windowPeakError = error;
  return stalled;
}

/** @brief 检查到位后的最大误差及两端恢复余量。保持阶段不按停留时长停机。 */
static bool HoldFault(float error, float position)
{
  return error > HOLD_RECOVERY_MAX_RAD || position < settings.RaisedRad - HOLD_RANGE_MARGIN_RAD ||
      position > settings.FoldRad + HOLD_RANGE_MARGIN_RAD;
}

/** @brief 实测速度连续超限达到本阶段时限时停机。 */
static bool OverSpeedFault(bool over, uint32_t now, uint32_t duration_ms)
{
  if (!over)
  {
    overSpeedActive = false;
    return false;
  }
  if (!overSpeedActive)
  {
    overSpeedActive = true;
    overSpeedTick = now;
  }
  return now - overSpeedTick >= duration_ms;
}

/** @brief 分别解析颈部和下巴的标准反馈帧。 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *can)
{
  if (can != motor.CAN) return;
  while (HAL_CAN_GetRxFifoFillLevel(can, CAN_RX_FIFO0) != 0U)
  {
    CAN_RxHeaderTypeDef header;
    uint8_t data[8];
    if (HAL_CAN_GetRxMessage(can, CAN_RX_FIFO0, &header, data) != HAL_OK) break;
    if (header.IDE != CAN_ID_STD || header.RTR != CAN_RTR_DATA) continue;
    busReceived++;
    busLastID = header.StdId;
    busLastData0 = header.DLC > 0U ? data[0] : 0U;
    busLastData1 = header.DLC > 1U ? data[1] : 0U;
#if defined(RM2027_UPPER_TRANSPORT)
    if (Friction_ParseFeedback(&header, data)) continue;
#endif
    /* 下巴 Pitch：独立反馈，先于折叠轴 FeedbackID 过滤解析。 */
    if (header.DLC == 8U && header.StdId == pitch.FeedbackID &&
        (data[0] & 15U) == pitch.MotorID &&
        !(data[1] == 0U && (data[2] == 0x33U || data[2] == 0x55U || data[2] == 0xAAU)))
    {
      pitchPositionRaw = ((uint16_t)data[1] << 8) | data[2];
      pitchVelocityRaw = ((uint16_t)data[3] << 4) | (data[4] >> 4);
      pitchTorqueRaw = ((uint16_t)(data[4] & 15U) << 8) | data[5];
      pitchState = data[0] >> 4;
      pitchFeedbackTick = HAL_GetTick();
      pitchFeedbackCount++;
      continue;
    }
    if (header.DLC != 8U || header.StdId != motor.FeedbackID) continue;
    if (data[0] == motor.MotorID && data[1] == 0U &&
        (data[2] == 0x33U || data[2] == 0x55U))
    {
      /* 写入应答不作为位置反馈，生效结果以随后 0x33 回读为准。 */
      if (data[2] == 0x55U) continue;
      if (data[3] == 0x0AU)
      {
        mode = (uint32_t)data[4] | ((uint32_t)data[5] << 8) |
               ((uint32_t)data[6] << 16) | ((uint32_t)data[7] << 24);
        parameterMask |= 1U;
      }
      else if (data[3] == 0x09U)
      {
        deviceTimeout = (uint32_t)data[4] | ((uint32_t)data[5] << 8) |
                        ((uint32_t)data[6] << 16) | ((uint32_t)data[7] << 24);
        parameterMask |= 16U;
      }
      else if (data[3] >= 0x15U && data[3] <= 0x17U)
      {
        float value;
        memcpy(&value, data + 4, 4U);
        parameterMask &= ~(2U << (data[3] - 0x15U));
        if (!isfinite(value) || value <= 0.0f) continue;
        if (data[3] == 0x15U) range.PositionMaxRad = value;
        if (data[3] == 0x16U) range.VelocityMaxRadps = value;
        if (data[3] == 0x17U) range.TorqueMaxNm = value;
        parameterMask |= 2U << (data[3] - 0x15U);
      }
      continue;
    }
    if ((data[0] & 15U) != motor.MotorID) continue;
    if (feedbackCount != 0U && HAL_GetTick() - feedbackTick >= FEEDBACK_TIMEOUT_MS)
    {
      parameterMask = 0U;
    }
    positionRaw = ((uint16_t)data[1] << 8) | data[2];
    velocityRaw = ((uint16_t)data[3] << 4) | (data[4] >> 4);
    torqueRaw = ((uint16_t)(data[4] & 15U) << 8) | data[5];
    motorState = data[0] >> 4;
    feedbackTick = HAL_GetTick();
    feedbackCount++;
  }
}

/** @brief 本模块使用既有邮箱跟踪，逐帧确认后提交下一次给定。 */
static HAL_StatusTypeDef SendMotor(uint16_t id, uint8_t length, const uint8_t data[8])
{
  CAN_TxHeaderTypeDef header = {
    .StdId = id, .IDE = CAN_ID_STD, .RTR = CAN_RTR_DATA, .DLC = length
  };
  HAL_StatusTypeDef status = TestCAN_Send(motor.CAN, &header, data, &request);
  if (status == HAL_OK) txTracked = true;
  return status;
}

/**
  * @brief  发送零速 MIT 阻尼帧，等待使能反馈期间维持通信。
  * @param  limits 已从驱动器读回的 MIT 量程。
  * @retval HAL_OK 已提交，HAL_BUSY 邮箱忙，HAL_ERROR 编码或发送失败。
  */
static HAL_StatusTypeDef SendNeutral(const DM_MITRangeTypeDef *limits)
{
  DM_MITCommandTypeDef neutral = {.Kd = settings.MotorKd};
  uint8_t data[8];
  if (!DM_EncodeMIT(limits, &neutral, data)) return HAL_ERROR;
  return SendMotor(motor.CommandID, 8U, data);
}

static void ReceiveAction(uint32_t now)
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
    if (header.IDE != CAN_ID_STD || header.RTR != CAN_RTR_DATA ||
        header.DLC != 4U || header.StdId != FOLD_COMMAND_ID ||
        data[0] != 0xA1U || data[2] > FOLD_RAISED ||
        (uint8_t)(data[1] ^ data[3]) != 0xFFU) continue;
    action = data[2];
    linkSeen = true;
    linkTick = now;
  }
}

#else
static uint8_t sequence, phase, flags;
static float measured, target, velocity;
static uint32_t statusTick, reportTick;
static bool statusSeen;
static uint16_t busReceived, busLastID;
static uint8_t busLastData0, busLastData1, busError, faultReason;
static float actualSpeed, actualTorque, peakTorque;
static uint32_t motionTick;
static uint8_t reportedMotorState;
static bool motionSeen, motionFresh;
#endif

/**
  * @brief  初始化本板测试，默认停止；上板仅绑定折叠和俯仰地址。
  * @param  link 两板连接的 CAN1。
  * @param  motorBus 上板电机 CAN2；下板不使用该参数。
  * @param  serial 下板用于操作和状态输出的 UART1。
  * @param  config 首轮参考角度和控制参数。
  * @retval HAL_OK 初始化完成；其他值表示参数或外设配置失败。
  */
HAL_StatusTypeDef FoldAngle_Init(CAN_HandleTypeDef *link, CAN_HandleTypeDef *motorBus,
                                 UART_HandleTypeDef *serial,
                                 const FoldAngle_InitTypeDef *config)
{
  if (linkCAN != NULL || link == NULL || link->Instance != CAN1 || serial == NULL) return HAL_ERROR;
#if RM2027_BOARD_ROLE == RM2027_ROLE_UPPER
  if (motorBus == NULL || motorBus->Instance != CAN2 || !ValidConfig(config)) return HAL_ERROR;
  settings = *config;
  DMJ4310_InitTypeDef init;
  DMJ4310_StructInit(&init);
  init.CAN = motorBus;
  init.MotorID = UPPER_FOLD_CAN_ID;
  init.MasterID = UPPER_FOLD_MASTER_ID;
  if (DMJ4310_Init(&motor, &init) != HAL_OK) return HAL_ERROR;
  init.MotorID = UPPER_PITCH_CAN_ID;
  init.MasterID = UPPER_PITCH_MASTER_ID;
  if (DMJ4310_Init(&pitch, &init) != HAL_OK) return HAL_ERROR;
  PID_InitTypeDef pid;
  PID_StructInit(&pid);
  pid.Kp = settings.Kp;
  pid.Ki = settings.Ki;
  pid.OutputLimit = settings.VelocityLimit;
  pid.IntegralLimit = settings.IntegralLimit;
  if (!PID_Init(&anglePID, &pid)) return HAL_ERROR;
  CAN_FilterTypeDef filter = {0};
  filter.FilterBank = 14U;
  filter.SlaveStartFilterBank = 14U;
  filter.FilterMode = CAN_FILTERMODE_IDLIST;
  filter.FilterScale = CAN_FILTERSCALE_16BIT;
  filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
  filter.FilterActivation = ENABLE;
  filter.FilterIdHigh = filter.FilterIdLow = motor.FeedbackID << 5;
  filter.FilterMaskIdHigh = filter.FilterMaskIdLow = motor.FeedbackID << 5;
  if (HAL_CAN_ConfigFilter(motorBus, &filter) != HAL_OK) return HAL_ERROR;
  /* 下巴 Pitch 使用独立 bank16，明确放行 Master2，避免被折叠轴滤波器拦截。 */
  filter.FilterBank = 16U;
  filter.FilterMode = CAN_FILTERMODE_IDLIST;
  filter.FilterScale = CAN_FILTERSCALE_16BIT;
  filter.FilterIdHigh = filter.FilterIdLow = pitch.FeedbackID << 5;
  filter.FilterMaskIdHigh = filter.FilterMaskIdLow = pitch.FeedbackID << 5;
  if (HAL_CAN_ConfigFilter(motorBus, &filter) != HAL_OK || HAL_CAN_Start(motorBus) != HAL_OK ||
      HAL_CAN_ActivateNotification(motorBus, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK) return HAL_ERROR;
  uint32_t rxID = FOLD_COMMAND_ID;
#else
  (void)motorBus;
  (void)config;
  uint32_t rxID = FOLD_STATUS_ID;
#endif
  CAN_FilterTypeDef linkFilter = {0};
  linkFilter.FilterBank = 0U;
  linkFilter.SlaveStartFilterBank = 14U;
  linkFilter.FilterMode = CAN_FILTERMODE_IDLIST;
  linkFilter.FilterScale = CAN_FILTERSCALE_16BIT;
  linkFilter.FilterFIFOAssignment = CAN_FILTER_FIFO1;
  linkFilter.FilterActivation = ENABLE;
  linkFilter.FilterIdHigh = linkFilter.FilterIdLow = rxID << 5;
  linkFilter.FilterMaskIdHigh = linkFilter.FilterMaskIdLow = rxID << 5;
#if RM2027_BOARD_ROLE == RM2027_ROLE_LOWER
  linkFilter.FilterIdLow = linkFilter.FilterMaskIdLow = FOLD_DIAGNOSTIC_ID << 5;
  linkFilter.FilterMaskIdHigh = FOLD_MOTION_ID << 5;
#elif defined(RM2027_UPPER_TRANSPORT)
  /* 同一 FIFO 接收折叠命令和 v2 控制，由 ReceiveAction 分发。 */
  linkFilter.FilterIdLow = linkFilter.FilterMaskIdLow = TWO_BOARD_CONTROL_ID << 5;
#endif
  if (HAL_CAN_ConfigFilter(link, &linkFilter) != HAL_OK || HAL_CAN_Start(link) != HAL_OK) return HAL_ERROR;
  linkCAN = link;
  console = serial;
  return HAL_OK;
}

#if RM2027_BOARD_ROLE == RM2027_ROLE_UPPER
static void Report(uint32_t now, bool fresh, bool validMode)
{
  if (now - lastSendTick < 50U || HAL_CAN_GetTxMailboxesFreeLevel(linkCAN) == 0U) return;
  CAN_TxHeaderTypeDef header = {
    .StdId = FOLD_STATUS_ID, .IDE = CAN_ID_STD, .RTR = CAN_RTR_DATA, .DLC = 8U
  };
  uint8_t data[8] = {0};
  data[0] = phase;
  bool recovering = fresh && (parameterMask & 2U) != 0U &&
      (measured < settings.RaisedRad || measured > settings.FoldRad);
  data[1] = (fresh ? 1U : 0U) | (validMode ? 2U : 0U) |
            ((motorState == 1U) ? 4U : 0U) | ((parameterMask == REQUIRED_PARAMETERS) ? 8U : 0U) |
            (recovering ? 16U : 0U) |
            ((deviceTimeout == DEVICE_TIMEOUT_TICKS) ? 32U : 0U) |
            (targetReached ? 64U : 0U);
  float values[3] = {measured, target, velocity};
  for (unsigned i = 0; i < 3U; i++)
  {
    float bounded = fminf(32.0f, fmaxf(-32.0f, values[i]));
    int16_t value = (int16_t)(bounded * 1000.0f);
    data[2U + i * 2U] = (uint8_t)value;
    data[3U + i * 2U] = (uint8_t)((uint16_t)value >> 8);
  }
  uint32_t mailbox;
  if (HAL_CAN_AddTxMessage(linkCAN, &header, data, &mailbox) == HAL_OK) lastSendTick = now;
  if (now - diagnosticTick >= 200U && HAL_CAN_GetTxMailboxesFreeLevel(linkCAN) > 0U)
  {
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    uint16_t count = busReceived;
    uint16_t id = busLastID;
    uint8_t first = busLastData0;
    uint8_t second = busLastData1;
    __set_PRIMASK(irq);
    const uint8_t diagnostic[8] = {
      (uint8_t)count, (uint8_t)(count >> 8),
      (uint8_t)id, (uint8_t)(id >> 8), first, second,
      (uint8_t)motor.CAN->Instance->ESR, faultReason
    };
    header.StdId = FOLD_DIAGNOSTIC_ID;
    if (HAL_CAN_AddTxMessage(linkCAN, &header, diagnostic, &mailbox) == HAL_OK) diagnosticTick = now;
  }
  if (now - motionReportTick >= 200U && HAL_CAN_GetTxMailboxesFreeLevel(linkCAN) > 0U)
  {
    /* 实测转矩与本次运行峰值用于判断带载情况，三个量均按千分之一发送。 */
    float feedback[3] = {actualSpeed, actualTorque, peakTorque};
    uint8_t motion[8] = {0};
    for (unsigned i = 0; i < 3U; i++)
    {
      float bounded = fminf(32.0f, fmaxf(-32.0f, feedback[i]));
      int16_t value = (int16_t)(bounded * 1000.0f);
      motion[2U * i] = (uint8_t)value;
      motion[2U * i + 1U] = (uint8_t)((uint16_t)value >> 8);
    }
    motion[6] = motorState;
    motion[7] = fresh ? 1U : 0U;
    header.StdId = FOLD_MOTION_ID;
    if (HAL_CAN_AddTxMessage(linkCAN, &header, motion, &mailbox) == HAL_OK) motionReportTick = now;
  }
}

/** @brief 主循环运行角度外环，通信和反馈失效时停止并锁存故障。 */
void FoldAngle_Poll(void)
{
  if (linkCAN == NULL) return;
  uint32_t now = HAL_GetTick();
  ReceiveAction(now);
  TestCAN_TxPoll();
  if (txTracked && !request.Pending)
  {
    txTracked = false;
    if ((request.Flags & CAN_TSR_TXOK0) == 0U && phase != PHASE_STOP)
    {
      if (phase != PHASE_FAULT) faultReason = FAULT_SEND;
      phase = PHASE_FAULT;
      Stop();
    }
  }
  uint32_t irq = __get_PRIMASK();
  __disable_irq();
  now = HAL_GetTick();  /* 与接收时间戳一起快照，避免刚到达的帧被判过期。 */
  DM_MITRangeTypeDef limits = range;
  bool fresh = feedbackCount && now - feedbackTick < FEEDBACK_TIMEOUT_MS;
  uint8_t state = motorState;
  uint32_t parameters = parameterMask;
  bool timeoutReady = deviceTimeout == DEVICE_TIMEOUT_TICKS;
  bool validMode = mode == DM_MODE_MIT && (parameters & 1U);
  uint16_t raw = positionRaw;
  uint16_t speedRaw = velocityRaw;
  uint16_t currentRaw = torqueRaw;
  uint32_t sampleTick = feedbackTick;
  uint8_t pitchStateNow = pitchState;
  bool pitchFresh = pitchFeedbackCount && now - pitchFeedbackTick < FEEDBACK_TIMEOUT_MS;
  float pitchMeasured = ((float)pitchPositionRaw * 2.0f / 65535.0f - 1.0f) * 12.5f;
  __set_PRIMASK(irq);
  measured = ((float)raw * 2.0f / 65535.0f - 1.0f) * limits.PositionMaxRad;
  actualSpeed = ((float)speedRaw * 2.0f / 4095.0f - 1.0f) * limits.VelocityMaxRadps;
  actualTorque = ((float)currentRaw * 2.0f / 4095.0f - 1.0f) * limits.TorqueMaxNm;
  bool linked = linkSeen && now - linkTick < LINK_TIMEOUT_MS;
  if (!linked && phase != PHASE_STOP)
  {
    if (phase != PHASE_FAULT) faultReason = FAULT_LINK;
    phase = PHASE_FAULT;
    Stop();
  }
  if (linked && action == FOLD_STOP)
  {
    if (phase != PHASE_STOP) Stop();
    phase = PHASE_STOP;
    faultReason = 0U;
  }
  else if (linked && phase != PHASE_FAULT)
  {
    bool holdMode = phase == PHASE_RUN && targetReached;
    bool overSpeed = fabsf(actualSpeed) > ACTUAL_SPEED_LIMIT_RADPS;
    bool overSpeedFault = OverSpeedFault(overSpeed, now,
        holdMode ? HOLD_OVERSPEED_MS : TRAVEL_OVERSPEED_MS);
    /* D(0x0D)=通讯丢失是失能/停止后的超时状态，未进入RUN前允许重新使能清除。 */
    bool stateBad = state > 1U && !(phase != PHASE_RUN && state == 13U);
    /* 顺序联动以两轴新鲜反馈为基础，运行中失能时停止。 */
    bool pitchBad = phase == PHASE_RUN && pitchStateNow != 1U;
    if (!linked || !fresh || !validMode || stateBad || !pitchFresh || pitchBad ||
        parameters != REQUIRED_PARAMETERS || !timeoutReady ||
        overSpeedFault ||
        (phase == PHASE_RUN && state != 1U))
    {
      faultReason = ((!fresh || !pitchFresh) ? FAULT_FEEDBACK : 0U) |
                    (overSpeedFault ? FAULT_SPEED : 0U) |
                    ((stateBad || pitchBad || (phase == PHASE_RUN && state != 1U)) ? FAULT_MOTOR : 0U) |
                    ((!validMode || parameters != REQUIRED_PARAMETERS || !timeoutReady) ? FAULT_OTHER : 0U);
      phase = PHASE_FAULT;
      Stop();
    }
    else if (action != previousAction || phase == PHASE_STOP)
    {
      faultReason = 0U;
      target = action == FOLD_CLOSED ? settings.FoldRad : settings.RaisedRad;
      runTick = now;
      peakTorque = 0.0f;
      if (phase == PHASE_RUN)
      {
        /* 运行中切换升起/折叠：保持两轴使能，只换目标，避免短暂失能下坠。 */
        targetReached = false;
        watchingDirection = false;
        PID_Reset(&anglePID);
        StartLevelMotion(pitchMeasured, now);
        closestError = fabsf(target - measured);
        previousPosition = measured;
        havePosition = true;
      }
      else
      {
        phase = PHASE_WAIT;
        Stop();
      }
    }
  }
  if (phase == PHASE_RUN)
  {
    if (LevelFault(pitchMeasured, now))
    {
      faultReason = FAULT_OTHER;
      phase = PHASE_FAULT;
      Stop();
    }
  }
  if (phase == PHASE_RUN)
  {
    /* 软限位端点的反馈量化可能略越界，允许一个到位公差。 */
    if (measured >= settings.RaisedRad - settings.PositionTolerance &&
        measured <= settings.FoldRad + settings.PositionTolerance &&
        fabsf(target - measured) <= settings.PositionTolerance)
    {
      targetReached = true;
    }
    peakTorque = fmaxf(peakTorque, fabsf(actualTorque));
    bool hold = targetReached;
    /* 行程阶段保留反方向/跳变保护；到位后只判断恢复窗口、范围和持续超速。 */
    bool wrongDirection = !hold && DirectionFault(fabsf(target - measured), now);
    bool jumped = !hold && havePosition && fabsf(measured - previousPosition) > FEEDBACK_JUMP_RAD;
    bool holdFault = hold && HoldFault(fabsf(target - measured), measured);
    if (wrongDirection || jumped || holdFault)
    {
      faultReason = ((wrongDirection || holdFault) ? FAULT_DIRECTION : 0U) |
                    (jumped ? FAULT_JUMP : 0U);
      phase = PHASE_FAULT;
      Stop();
    }
    else
    {
      previousPosition = measured;
      havePosition = true;
    }
  }
  previousAction = action;
  float low = settings.RaisedRad;
  float high = settings.FoldRad;
  if (action != FOLD_STOP && phase != PHASE_FAULT &&
      (fabsf(target) > limits.PositionMaxRad || (!targetReached && now - runTick > 30000U)))
  {
    faultReason = fabsf(target) > limits.PositionMaxRad ? FAULT_OTHER : FAULT_ARRIVAL_TIMEOUT;
    phase = PHASE_FAULT;
    Stop();
  }
  Report(now, fresh, validMode);
  if (request.Pending || now - controlTick < CONTROL_PERIOD_MS) return;
  controlTick = now;
  if (phase == PHASE_STOP || phase == PHASE_FAULT)
  {
    static bool stopPitch;
    if ((parameters & 16U) != 0U && !timeoutReady && fresh && state == 0U &&
        now - parameterTick >= 50U)
    {
      /* TIMEOUT 为运行参数：失能时写入 100 ms，再请求独立回读。 */
      const uint8_t data[8] = {
        UPPER_FOLD_CAN_ID, 0U, 0x55U, 0x09U,
        (uint8_t)DEVICE_TIMEOUT_TICKS, (uint8_t)(DEVICE_TIMEOUT_TICKS >> 8),
        (uint8_t)(DEVICE_TIMEOUT_TICKS >> 16), (uint8_t)(DEVICE_TIMEOUT_TICKS >> 24)
      };
      if (SendMotor(0x7FFU, 8U, data) == HAL_OK)
      {
        uint32_t mask = __get_PRIMASK();
        __disable_irq();
        parameterMask &= ~16U;
        __set_PRIMASK(mask);
        parameterIndex = 4U;
        parameterTick = now;
      }
    }
    else if (parameters != REQUIRED_PARAMETERS && now - parameterTick >= 50U)
    {
      static const uint8_t registers[] = {0x0A, 0x15, 0x16, 0x17, 0x09};
      const uint8_t data[8] = {UPPER_FOLD_CAN_ID, 0, 0x33, registers[parameterIndex], 0, 0, 0, 0};
      if (SendMotor(0x7FFU, 4U, data) == HAL_OK)
      {
        parameterIndex = (parameterIndex + 1U) % (sizeof(registers) / sizeof(registers[0]));
        parameterTick = now;
      }
    }
    else
    {
      const uint8_t disable[8] = {255,255,255,255,255,255,255,253};
      if (SendMotor(stopPitch ? pitch.CommandID : motor.CommandID, 8U, disable) == HAL_OK)
      {
        stopPitch = !stopPitch;
      }
    }
    return;
  }
  if (phase == PHASE_WAIT)
  {
    HAL_StatusTypeDef result = SendNeutral(&limits);
    if (result == HAL_OK)
    {
      phase = PHASE_ALIGN;
    }
    else if (result != HAL_BUSY)
    {
      faultReason = FAULT_SEND;
      phase = PHASE_FAULT;
      Stop();
    }
    return;
  }
  if (phase == PHASE_ALIGN)
  {
    const uint8_t enable[8] = {255,255,255,255,255,255,255,252};
    const uint8_t clear[8] = {255,255,255,255,255,255,255,251};
    /* D=通讯丢失需先清除错误，再使能；其他故障码不走此路径。 */
    if (state == 13U && !foldClearSent)
    {
      if (SendMotor(motor.CommandID, 8U, clear) == HAL_OK) foldClearSent = true;
      return;
    }
    if (pitchStateNow == 13U && !pitchClearSent)
    {
      if (SendMotor(pitch.CommandID, 8U, clear) == HAL_OK) pitchClearSent = true;
      return;
    }
    /* 共用一个发送邮箱，每次只提交一轴的使能帧。 */
    if (!pitchEnableSent)
    {
      HAL_StatusTypeDef pitchResult = SendMotor(pitch.CommandID, 8U, enable);
      if (pitchResult == HAL_OK) pitchEnableSent = true;
      else if (pitchResult != HAL_BUSY)
      {
        faultReason = FAULT_SEND;
        phase = PHASE_FAULT;
        Stop();
        return;
      }
      return;
    }
    if (SendMotor(motor.CommandID, 8U, enable) == HAL_OK)
    {
      enableTick = now;
      phase = PHASE_ENABLE;
    }
    return;
  }
  if (phase == PHASE_ENABLE)
  {
    const uint8_t clear[8] = {255,255,255,255,255,255,255,251};
    if (state == 13U && !foldClearSent)
    {
      if (SendMotor(motor.CommandID, 8U, clear) == HAL_OK) foldClearSent = true;
      return;
    }
    if (pitchStateNow == 13U && !pitchClearSent)
    {
      if (SendMotor(pitch.CommandID, 8U, clear) == HAL_OK) pitchClearSent = true;
      return;
    }
    /* 取得两轴使能反馈后，按下巴当前位置初始化随动目标。 */
    bool foldEnabledNow = state == 1U && fresh && now - sampleTick < now - enableTick;
    if (foldEnabledNow && pitchFresh && pitchStateNow == 1U)
    {
      phase = PHASE_RUN;
      foldControlTick = now;
      StartLevelMotion(pitchMeasured, now);
      closestError = fabsf(target - measured);
      previousPosition = measured;
      havePosition = true;
    }
    else if (now - enableTick >= 200U)
    {
      faultReason = FAULT_MOTOR;
      phase = PHASE_FAULT;
      Stop();
    }
    else
    {
      /* 达妙按收到的报文返回状态，继续零速给定以取得使能后的反馈。 */
      HAL_StatusTypeDef result = SendNeutral(&limits);
      if (result != HAL_OK && result != HAL_BUSY)
      {
        faultReason = FAULT_SEND;
        phase = PHASE_FAULT;
        Stop();
      }
    }
    return;
  }
  /* 两轴交替发送，每个时隙只提交一帧，颈部 PI 使用两次颈部给定间的时间。 */
  if (pitchTurn)
  {
    DM_MITRangeTypeDef pitchLimits = {12.5f, 30.0f, 10.0f};
    float pitchTarget = pitchSetpoint;
    if (pitchReleased)
    {
      float goal = HorizontalPitchForNeck(measured);
      float step = LEVEL_PITCH_RATE_RADPS * fminf((now - pitchCommandTick) * 0.001f, 0.02f);
      pitchTarget += fminf(step, fmaxf(-step, goal - pitchTarget));
    }
    DM_MITCommandTypeDef pitchCommand = {
      .PositionRad = pitchTarget,
      .VelocityRadps = 0.0f,
      .Kp = UPPER_PITCH_HOLD_KP,
      .Kd = UPPER_PITCH_HOLD_KD,
      .TorqueNm = 0.0f
    };
    uint8_t pitchData[8];
    HAL_StatusTypeDef pitchResult = DM_EncodeMIT(&pitchLimits, &pitchCommand, pitchData) ?
        SendMotor(pitch.CommandID, 8U, pitchData) : HAL_ERROR;
    if (pitchResult == HAL_OK)
    {
      pitchTurn = false;
      pitchCommandTick = now;
      pitchSetpoint = pitchTarget;
    }
    if (pitchResult != HAL_OK && pitchResult != HAL_BUSY)
    {
      faultReason = FAULT_SEND;
      phase = PHASE_FAULT;
      Stop();
    }
    return;
  }

  float elapsedS = (now - foldControlTick) * 0.001f;
  foldControlTick = now;
  /* 条件积分按本次动作及驱动器的实际速度上限判断饱和。 */
  float speedLimit = action == FOLD_CLOSED ? fminf(FOLD_SPEED_LIMIT_RADPS, settings.VelocityLimit) :
                                              settings.VelocityLimit;
  /* 首次到位后增强小偏差回拉，切换目标时恢复行程增益。 */
  anglePID.Init.Kp = targetReached ? settings.Kp * HOLD_KP_FACTOR : settings.Kp;
  anglePID.Init.OutputLimit = fminf(speedLimit, limits.VelocityMaxRadps);
  anglePID.Init.IntegralLimit = fminf(settings.IntegralLimit, anglePID.Init.OutputLimit);
  /* 到达边界时撤销向外的积分，区间外只能朝区间内恢复。 */
  if (measured <= low) anglePID.Integral = fmaxf(0.0f, anglePID.Integral);
  if (measured >= high) anglePID.Integral = fminf(0.0f, anglePID.Integral);
  velocity = PID_Calculate(&anglePID, target, measured, elapsedS);
  if (measured <= low) velocity = fmaxf(0.0f, velocity);
  if (measured >= high) velocity = fminf(0.0f, velocity);
  /* 前馈随目标速度缩小，方向随速度给定，受到回读的转矩量程约束。 */
  float feedforwardLimit = action == FOLD_CLOSED ? FOLD_FEEDFORWARD_NM : MOTION_FEEDFORWARD_NM;
  float feedforward = fminf(feedforwardLimit, limits.TorqueMaxNm) * velocity / speedLimit;
  DM_MITCommandTypeDef command = {
    .VelocityRadps = velocity, .Kd = settings.MotorKd, .TorqueNm = feedforward
  };
  uint8_t data[8];
  HAL_StatusTypeDef result = DM_EncodeMIT(&limits, &command, data) ?
      SendMotor(motor.CommandID, 8U, data) : HAL_ERROR;
  if (result == HAL_OK) pitchTurn = true;
  else if (result != HAL_BUSY)
  {
    faultReason = FAULT_SEND;
    phase = PHASE_FAULT;
    Stop();
  }
}
#if defined(RM2027_UPPER_TRANSPORT)
/** @brief 读取颈部和下巴反馈在线位图，位 0 和位 1 对应两轴。 */
uint8_t FoldAngle_UpperFeedbackMask(void)
{
  uint32_t irq = __get_PRIMASK();
  __disable_irq();
  uint32_t now = HAL_GetTick();
  uint8_t mask = 0U;
  if (feedbackCount && now - feedbackTick < FEEDBACK_TIMEOUT_MS) mask |= 1U;
  if (pitchFeedbackCount && now - pitchFeedbackTick < FEEDBACK_TIMEOUT_MS) mask |= 2U;
  __set_PRIMASK(irq);
  return mask;
}

/** @brief 升起意图、双轴使能和实际到位同时有效才返回 true。 */
bool FoldAngle_UpperRaised(void)
{
  uint32_t irq = __get_PRIMASK();
  __disable_irq();
  bool enabled = motorState == 1U && pitchState == 1U;
  float pitchMeasured = ((float)pitchPositionRaw * 2.0f / 65535.0f - 1.0f) * 12.5f;
  __set_PRIMASK(irq);
  return phase == PHASE_RUN && action == FOLD_RAISED && faultReason == 0U &&
      targetReached && pitchReleased && enabled && FoldAngle_UpperFeedbackMask() == 3U &&
      fabsf(measured - settings.RaisedRad) <= settings.PositionTolerance &&
      fabsf(pitchMeasured - UPPER_PITCH_HORIZONTAL_RAD) <= settings.PositionTolerance;
}
#endif

#if defined(FOLD_ANGLE_HOST_TEST)
/* 主机测试钩子：只编译到测试目标，便于直接注入反馈和检查状态机。 */
void FoldAngle_TestSetAction(uint8_t value)
{
  action = value;
  linkSeen = true;
  linkTick = HAL_GetTick();
}

void FoldAngle_TestSetReady(void)
{
  mode = DM_MODE_MIT;
  parameterMask = REQUIRED_PARAMETERS;
  deviceTimeout = DEVICE_TIMEOUT_TICKS;
  range.PositionMaxRad = 12.5f;
  range.VelocityMaxRadps = 30.0f;
  range.TorqueMaxNm = 10.0f;
  feedbackCount = 1U;
  feedbackTick = HAL_GetTick();
  motorState = 0U;
  pitchFeedbackCount = 1U;
  pitchFeedbackTick = HAL_GetTick();
  pitchState = 0U;
  pitchPositionRaw = (uint16_t)(((UPPER_PITCH_HORIZONTAL_RAD / 12.5f) + 1.0f) * 32767.5f);
  pitchVelocityRaw = 2048U;
  pitchTorqueRaw = 2048U;
}

void FoldAngle_TestSetState(uint8_t state)
{
  motorState = state;
  pitchState = state;
  feedbackTick = HAL_GetTick();
  pitchFeedbackTick = feedbackTick;
  feedbackCount++;
  pitchFeedbackCount++;
}

void FoldAngle_TestSetMeasured(float position, float speed)
{
  float bounded = fminf(12.5f, fmaxf(-12.5f, position));
  positionRaw = (uint16_t)((bounded / 12.5f + 1.0f) * 32767.5f);
  float speedBounded = fminf(30.0f, fmaxf(-30.0f, speed));
  velocityRaw = (uint16_t)((speedBounded / 30.0f + 1.0f) * 2047.5f);
  torqueRaw = 2048U;
  feedbackTick = HAL_GetTick();
  feedbackCount++;
}

void FoldAngle_TestSetPitchMeasured(float position)
{
  pitchPositionRaw = (uint16_t)((position / 12.5f + 1.0f) * 32767.5f);
}

uint8_t FoldAngle_TestPhase(void) { return phase; }
bool FoldAngle_TestTargetReached(void) { return targetReached; }
uint8_t FoldAngle_TestFault(void) { return faultReason; }
float FoldAngle_TestTarget(void) { return target; }
float FoldAngle_TestMeasured(void) { return measured; }
#endif

#else
/** @brief 下板读取串口操作并回传上板状态。 */
void FoldAngle_Poll(void)
{
  if (linkCAN == NULL) return;
  uint32_t now = HAL_GetTick();
  if ((console->Instance->SR & (USART_SR_ORE | USART_SR_FE | USART_SR_NE)) != 0U)
  {
    (void)console->Instance->DR;
    action = FOLD_STOP;
  }
  else if ((console->Instance->SR & USART_SR_RXNE) != 0U)
  {
    uint8_t key = (uint8_t)console->Instance->DR;
    if (key == 'f') action = FOLD_CLOSED;
    if (key == 'u') action = FOLD_RAISED;
    if (key == 'x' || key == '!') action = FOLD_STOP;
  }
  for (unsigned i = 0; i < 3U && HAL_CAN_GetRxFifoFillLevel(linkCAN,CAN_RX_FIFO1); i++)
  {
    CAN_RxHeaderTypeDef header;
    uint8_t data[8];
    if (HAL_CAN_GetRxMessage(linkCAN,CAN_RX_FIFO1,&header,data) != HAL_OK) break;
    if (header.IDE != CAN_ID_STD || header.RTR != CAN_RTR_DATA || header.DLC != 8U) continue;
    if (header.StdId == FOLD_DIAGNOSTIC_ID)
    {
      busReceived = (uint16_t)data[0] | ((uint16_t)data[1] << 8);
      busLastID = (uint16_t)data[2] | ((uint16_t)data[3] << 8);
      busLastData0 = data[4];
      busLastData1 = data[5];
      busError = data[6];
      faultReason = data[7];
      continue;
    }
    if (header.StdId == FOLD_MOTION_ID)
    {
      actualSpeed = (int16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8)) * 0.001f;
      actualTorque = (int16_t)((uint16_t)data[2] | ((uint16_t)data[3] << 8)) * 0.001f;
      peakTorque = (int16_t)((uint16_t)data[4] | ((uint16_t)data[5] << 8)) * 0.001f;
      reportedMotorState = data[6];
      motionFresh = data[7] != 0U;
      motionSeen = true;
      motionTick = now;
      continue;
    }
    if (header.StdId != FOLD_STATUS_ID || data[0] > PHASE_FAULT) continue;
    phase = data[0];
    flags = data[1];
    measured = (int16_t)((uint16_t)data[2] | ((uint16_t)data[3] << 8)) * 0.001f;
    target = (int16_t)((uint16_t)data[4] | ((uint16_t)data[5] << 8)) * 0.001f;
    velocity = (int16_t)((uint16_t)data[6] | ((uint16_t)data[7] << 8)) * 0.001f;
    statusTick = now;
    statusSeen = true;
  }
  bool online = statusSeen && now - statusTick < LINK_TIMEOUT_MS;
  if (!online) action = FOLD_STOP;
  if (now - lastSendTick >= 50U && HAL_CAN_GetTxMailboxesFreeLevel(linkCAN))
  {
    CAN_TxHeaderTypeDef header = {.StdId=FOLD_COMMAND_ID,.IDE=CAN_ID_STD,.RTR=CAN_RTR_DATA,.DLC=4U};
    uint8_t data[8] = {0xA1U,sequence,action,(uint8_t)~sequence,0,0,0,0};
    uint32_t mailbox;
    if (HAL_CAN_AddTxMessage(linkCAN,&header,data,&mailbox) == HAL_OK)
    {
      sequence++;
      lastSendTick = now;
    }
  }
  static char line[384];
  static unsigned pos,length;
  if (pos < length)
  {
    if ((console->Instance->SR & USART_SR_TXE) != 0U) console->Instance->DR=(uint8_t)line[pos++];
    return;
  }
  if (now - reportTick < 200U) return;
  reportTick = now;
  int count = snprintf(line,sizeof(line),
      "FOLD_CTL link=%u action=%u phase=%u flags=0x%02X recover=%u timeout_ok=%u angle=%.3f target=%.3f velocity=%.3f bus_rx=%u last_id=0x%03X d0=%02X d1=%02X esr8=%02X fault=0x%02X motion=%u motor=%u speed_fb=%.3f torque_fb=%.3f peak_torque=%.3f\r\n",
      (unsigned)online,action,phase,flags,(unsigned)((flags & 16U) != 0U),(unsigned)((flags & 32U) != 0U),(double)measured,(double)target,(double)velocity,
      busReceived, busLastID, busLastData0, busLastData1, busError, faultReason,
      (unsigned)(online && motionSeen && motionFresh && now - motionTick < 600U),
      reportedMotorState, (double)actualSpeed, (double)actualTorque, (double)peakTorque);
  pos=0U;
  length=count>0 && (unsigned)count<sizeof(line) ? (unsigned)count : 0U;
}
#endif
