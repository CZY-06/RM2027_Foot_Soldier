/**
  * @file    Two_Board.c
  * @brief   CAN1 标准帧通信，FIFO1 轮询收包并定时发送。
  */
#include "Two_Board.h"
#include <math.h>

#define TWO_BOARD_STATUS_ID  0x101U       /*!< 上板向下板发送状态帧使用的 CAN1 标准 ID。 */
#define TWO_BOARD_FOLD_STATUS_MS 200U     /*!< 50 ms 周期状态帧的有效时限，ms。 */
#define TWO_BOARD_FOLD_DIAG_MS 600U       /*!< 200 ms 周期诊断帧的有效时限，ms。 */
#define TWO_BOARD_FOLD_MOTION_MS 600U     /*!< 运动反馈有效期，ms。 */
#define TWO_BOARD_FOLD_GAINS_MS 500U      /*!< 行程增益有效期，ms。 */
#define TWO_BOARD_FOLD_WAVE_MS 80U        /*!< 高频波形有效期，ms。 */
#define TWO_BOARD_FOLD_OBSERVE_MS 200U    /*!< MIT 给定、增益和双轴编码有效期，ms。 */
#define TWO_BOARD_FRICTION_AGE_MS 300U   /*!< 摩擦轮遥测有效时限，ms。 */
#define TWO_BOARD_VERSION    2U           /*!< 板间协议版本号，接收端按首字节校验版本。 */
#define TWO_BOARD_HEADING_AGE_MS 200U      /*!< 姿态帧和样本的最大有效年龄，ms。 */
#define TWO_BOARD_HEADING_TX_MS 5U         /*!< 上板姿态帧最短发送周期，ms。 */

/** @brief 填写 CAN1 双板通信的默认参数。 */
void TwoBoard_StructInit(TwoBoard_InitTypeDef *config)
{
  if (config != NULL)
  {
    *config = (TwoBoard_InitTypeDef){.Role = TWO_BOARD_LOWER, .TimeoutMs = 100U};
  }
}

/**
  * @brief 在本板 CAN1 的 bank 0 配置对端报文，接收放入 FIFO1。
  * @param handle 调用者持有的独立通信实例，成功后可轮询。
  * @param config 已完成 MX_CAN1_Init 的句柄、板卡角色和超时。
  * @retval HAL_OK 配置成功，HAL_ERROR 参数无效，其他 HAL 状态表示配置失败。
  */
HAL_StatusTypeDef TwoBoard_Init(TwoBoard_HandleTypeDef *handle,
                                const TwoBoard_InitTypeDef *config)
{
  if (handle == NULL || config == NULL || config->CAN == NULL ||
      config->CAN->Instance != CAN1 || config->TimeoutMs == 0U ||
      (config->Role != TWO_BOARD_LOWER && config->Role != TWO_BOARD_UPPER))
  {
    return HAL_ERROR;
  }
  uint32_t rxID = config->Role == TWO_BOARD_LOWER ? TWO_BOARD_STATUS_ID : TWO_BOARD_CONTROL_ID;
  CAN_FilterTypeDef filter = {0};
  filter.FilterBank = 0U;
  filter.SlaveStartFilterBank = 14U;
  filter.FilterMode = CAN_FILTERMODE_IDLIST;
  filter.FilterScale = CAN_FILTERSCALE_16BIT;
  filter.FilterFIFOAssignment = CAN_FILTER_FIFO1;
  filter.FilterActivation = ENABLE;
  filter.FilterIdHigh = filter.FilterIdLow = rxID << 5;
  filter.FilterMaskIdHigh = filter.FilterMaskIdLow = rxID << 5;
  if (config->Role == TWO_BOARD_LOWER)
  {
    filter.FilterIdLow = TWO_BOARD_FRICTION_TELEMETRY_ID << 5;
    filter.FilterMaskIdHigh = TWO_BOARD_FOLD_STATUS_ID << 5;
    filter.FilterMaskIdLow = TWO_BOARD_FOLD_DIAG_ID << 5;
  }
  HAL_StatusTypeDef status = HAL_CAN_ConfigFilter(config->CAN, &filter);
  if (status != HAL_OK) return status;
  if (config->Role == TWO_BOARD_LOWER)
  {
    filter.FilterBank = 2U;
    filter.FilterIdHigh = TWO_BOARD_HEADING_TELEMETRY_ID << 5;
    filter.FilterIdLow = TWO_BOARD_FOLD_MOTION_ID << 5;
    filter.FilterMaskIdHigh = TWO_BOARD_FOLD_CMD_ID << 5;
    filter.FilterMaskIdLow = TWO_BOARD_FOLD_HOLD_GAIN_ID << 5;
    status = HAL_CAN_ConfigFilter(config->CAN, &filter);
    if (status != HAL_OK) return status;
    /* bank1 留给上板应用的自动升级入口。 */
    filter.FilterBank = 3U;
    filter.FilterIdHigh = TWO_BOARD_FOLD_SERVO_RAW_ID << 5;
    filter.FilterIdLow = TWO_BOARD_FOLD_GAINS_ID << 5;
    filter.FilterMaskIdHigh = filter.FilterMaskIdLow = TWO_BOARD_FOLD_WAVE_ID << 5;
    status = HAL_CAN_ConfigFilter(config->CAN, &filter);
    if (status != HAL_OK) return status;
  }
  status = HAL_CAN_Start(config->CAN);
  if (status != HAL_OK) return status;
  *handle = (TwoBoard_HandleTypeDef){.Init = *config, .LastTxTick = HAL_GetTick()};
  return HAL_OK;
}

/** @brief 附接已经由折叠上板管理的 CAN1，不重复配置或启动外设。 */
HAL_StatusTypeDef TwoBoard_Attach(TwoBoard_HandleTypeDef *handle,
                                  const TwoBoard_InitTypeDef *config)
{
  if (handle == NULL || config == NULL || config->CAN == NULL ||
      config->CAN->Instance != CAN1 || config->TimeoutMs == 0U ||
      (config->Role != TWO_BOARD_LOWER && config->Role != TWO_BOARD_UPPER))
  {
    return HAL_ERROR;
  }
  *handle = (TwoBoard_HandleTypeDef){.Init = *config, .LastTxTick = HAL_GetTick(),
      .SharedRx = true};
  return HAL_OK;
}

static bool ValidCommand(const TwoBoard_CommandTypeDef *command)
{
  return command != NULL && command->Source <= 2U &&
      (command->FeedCount == 0U || command->FeedCount == 1U || command->FeedCount == 4U) &&
      command->Fold <= TWO_BOARD_FOLD_UP && command->Fold >= TWO_BOARD_FOLD_NONE &&
      command->PitchPermille >= -1000 && command->PitchPermille <= 1000;
}

/** @brief 更新下板下一周期发送的意图，不改变任何电机寄存器。 */
HAL_StatusTypeDef TwoBoard_SetCommand(TwoBoard_HandleTypeDef *handle,
                                      const TwoBoard_CommandTypeDef *command)
{
  if (handle == NULL || handle->Init.Role != TWO_BOARD_LOWER || !ValidCommand(command))
  {
    return HAL_ERROR;
  }
  handle->Command = *command;
  if (!command->Enabled || command->Source == 0U)
  {
    handle->Command = (TwoBoard_CommandTypeDef){0};
  }
  else if (!command->PitchEnabled)
  {
    handle->Command.PitchPermille = 0;
  }
  return HAL_OK;
}

/** @brief 上板发布经过执行层确认的状态。 */
HAL_StatusTypeDef TwoBoard_SetStatus(TwoBoard_HandleTypeDef *handle,
                                     const TwoBoard_StatusTypeDef *status)
{
  if (handle == NULL || status == NULL || handle->Init.Role != TWO_BOARD_UPPER ||
      status->MotorMask > 15U) return HAL_ERROR;
  handle->LocalStatus = *status;
  return HAL_OK;
}

/** @brief 下板读取上板状态，过期时输出 false 和零位图。 */
bool TwoBoard_ReadStatus(const TwoBoard_HandleTypeDef *handle, TwoBoard_StatusTypeDef *status)
{
  if (status == NULL) return false;
  *status = (TwoBoard_StatusTypeDef){0};
  if (!TwoBoard_Online(handle) || handle->Init.Role != TWO_BOARD_LOWER) return false;
  *status = handle->PeerStatus;
  return true;
}

/** @brief 按有效对端帧的接收时间判断在线。 */
bool TwoBoard_Online(const TwoBoard_HandleTypeDef *handle)
{
  return handle != NULL && handle->Init.CAN != NULL && handle->ReceivedFrames != 0U &&
      HAL_GetTick() - handle->LastRxTick < handle->Init.TimeoutMs;
}

/** @brief 上板获取有效控制意图；掉线时返回全零输出。 */
bool TwoBoard_ReadCommand(const TwoBoard_HandleTypeDef *handle,
                           TwoBoard_CommandTypeDef *command)
{
  if (command == NULL) return false;
  *command = (TwoBoard_CommandTypeDef){0};
  if (!TwoBoard_Online(handle) || handle->Init.Role != TWO_BOARD_UPPER) return false;
  *command = handle->Command;
  return true;
}

/** @brief 复制只读状态，超时时分别清除有效位。诊断帧不刷新控制心跳。 */
void TwoBoard_ReadFoldTelemetry(const TwoBoard_HandleTypeDef *handle, TwoBoard_FoldTelemetryTypeDef *out)
{
  if (out == NULL) return;
  *out = (TwoBoard_FoldTelemetryTypeDef){0};
  if (handle == NULL || handle->Init.Role != TWO_BOARD_LOWER) return;
  *out = handle->FoldTelemetry;
  TwoBoard_ExpireFoldTelemetry(out, HAL_GetTick());
}

static float UnpackMilli(const uint8_t *data)
{
  return (int16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8)) * 0.001f;
}

static uint16_t ReadFoldWord(const uint8_t *data)
{
  return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}

/** @brief 按独立接收时刻更新各只读遥测的有效性。 */
void TwoBoard_ExpireFoldTelemetry(TwoBoard_FoldTelemetryTypeDef *fold, uint32_t now)
{
  fold->StatusValid &= now - fold->StatusTick < TWO_BOARD_FOLD_STATUS_MS;
  fold->DiagnosticValid &= now - fold->DiagnosticTick < TWO_BOARD_FOLD_DIAG_MS;
  fold->MotionValid &= now - fold->MotionTick < TWO_BOARD_FOLD_MOTION_MS;
  fold->GainsValid &= now - fold->GainsTick < TWO_BOARD_FOLD_GAINS_MS;
  fold->WaveValid &= now - fold->WaveTick < TWO_BOARD_FOLD_WAVE_MS;
  fold->CmdValid &= now - fold->CmdTick < TWO_BOARD_FOLD_OBSERVE_MS;
  fold->HoldGainValid &= now - fold->HoldGainTick < TWO_BOARD_FOLD_OBSERVE_MS;
  fold->ServoRawValid &= now - fold->ServoRawTick < TWO_BOARD_FOLD_OBSERVE_MS;
}

/** @brief 联调与独立测试共用的颈部只读解码，完全独立于控制心跳。 */
bool TwoBoard_ParseFoldTelemetry(TwoBoard_FoldTelemetryTypeDef *fold,
    const CAN_RxHeaderTypeDef *header, const uint8_t data[8])
{
  if (fold == NULL || header == NULL || data == NULL ||
      header->IDE != CAN_ID_STD || header->RTR != CAN_RTR_DATA || header->DLC != 8U) return false;
  uint32_t now = HAL_GetTick();
  switch (header->StdId)
  {
    case TWO_BOARD_FOLD_STATUS_ID:
      if (data[0] > 5U) return false;
      fold->Phase = data[0];
      fold->Flags = data[1];
      fold->MeasuredRad = UnpackMilli(data + 2);
      fold->TargetRad = UnpackMilli(data + 4);
      fold->VelocityRadps = UnpackMilli(data + 6);
      fold->StatusValid = true;
      fold->StatusTick = now;
      return true;
    case TWO_BOARD_FOLD_DIAG_ID:
      fold->BusReceived = ReadFoldWord(data);
      fold->BusLastID = ReadFoldWord(data + 2);
      fold->BusLastData0 = data[4];
      fold->BusLastData1 = data[5];
      fold->BusEsr = data[6];
      fold->Fault = data[7];
      fold->DiagnosticValid = true;
      fold->DiagnosticTick = now;
      return true;
    case TWO_BOARD_FOLD_MOTION_ID:
      if (data[7] > 1U) return false;
      fold->ActualSpeedRadps = UnpackMilli(data);
      fold->ActualTorqueNm = UnpackMilli(data + 2);
      fold->PeakTorqueNm = UnpackMilli(data + 4);
      fold->MotorState = data[6];
      fold->MotionValid = data[7] != 0U;
      fold->MotionTick = now;
      return true;
    case TWO_BOARD_FOLD_GAINS_ID:
      if (data[0] != 0xB3U) return false;
      fold->Kp = (int16_t)ReadFoldWord(data + 2) * 0.01f;
      fold->Ki = (int16_t)ReadFoldWord(data + 4) * 0.01f;
      fold->Kd = (int16_t)ReadFoldWord(data + 6) * 0.01f;
      fold->GainsValid = true;
      fold->GainsTick = now;
      return true;
    case TWO_BOARD_FOLD_WAVE_ID:
      fold->WaveMeasuredRad = (int16_t)ReadFoldWord(data) * 0.0002f;
      fold->WaveTargetRad = (int16_t)ReadFoldWord(data + 2) * 0.0002f;
      fold->WaveVelocityCmdRadps = UnpackMilli(data + 4);
      fold->WaveActualSpeedRadps = UnpackMilli(data + 6);
      fold->WaveValid = true;
      fold->WaveTick = now;
      return true;
    case TWO_BOARD_FOLD_CMD_ID:
      if (data[0] != 0xB5U || (data[1] & 0xE0U) != 0U) return false;
      fold->CmdFlags = data[1];
      fold->CmdPositionRad = UnpackMilli(data + 2);
      fold->CmdVelocityRadps = UnpackMilli(data + 4);
      fold->CmdTorqueNm = UnpackMilli(data + 6);
      fold->CmdValid = (data[1] & 1U) != 0U;
      fold->CmdTick = now;
      return true;
    case TWO_BOARD_FOLD_HOLD_GAIN_ID:
      if (data[0] != 0xB6U || (data[1] & 0xE0U) != 0U) return false;
      fold->HoldGainFlags = data[1];
      fold->HoldKp = (int16_t)ReadFoldWord(data + 2) * 0.01f;
      fold->HoldKd = UnpackMilli(data + 4);
      fold->HoldFeedbackCount = ReadFoldWord(data + 6);
      fold->HoldGainValid = (data[1] & 1U) != 0U;
      fold->HoldGainTick = now;
      return true;
    case TWO_BOARD_FOLD_SERVO_RAW_ID:
      if (data[0] != 0xB7U || (data[1] & 0xE0U) != 0U) return false;
      fold->ServoRawFlags = data[1];
      fold->NeckRaw = ReadFoldWord(data + 2);
      fold->PitchRaw = ReadFoldWord(data + 4);
      fold->PitchMeasuredRad = UnpackMilli(data + 6);
      fold->ServoRawValid = true;
      fold->ServoRawTick = now;
      return true;
    default:
      return false;
  }
}

static bool Receive(TwoBoard_HandleTypeDef *handle, const CAN_RxHeaderTypeDef *header,
                    const uint8_t data[8])
{
  if (header->IDE != CAN_ID_STD || header->RTR != CAN_RTR_DATA || header->DLC != 8U) return false;
  if (handle->Init.Role == TWO_BOARD_LOWER && header->StdId == TWO_BOARD_HEADING_TELEMETRY_ID)
  {
    if (data[0] != TWO_BOARD_HEADING_VERSION || (data[2] & ~3U) != 0U) return false;
    uint32_t now = HAL_GetTick();
    bool recent = handle->HeadingSeen && now - handle->HeadingTelemetry.RxTickMs < TWO_BOARD_HEADING_AGE_MS;
    if (recent && data[1] == handle->HeadingLastSequence) return true;
    if (handle->HeadingSeen && data[1] != (uint8_t)(handle->HeadingLastSequence + 1U))
      handle->HeadingSequenceGaps++;
    handle->HeadingSeen = true;
    handle->HeadingLastSequence = data[1];
    handle->HeadingTelemetry = (TwoBoard_HeadingTelemetryTypeDef){
      .Valid = (data[2] & 1U) != 0U, .Calibrated = (data[2] & 2U) != 0U,
      .Sequence = data[1], .AgeMs = data[3], .RxTickMs = now,
      .HeadingRad = UnpackMilli(data + 4), .YawRateRadps = UnpackMilli(data + 6)
    };
    return true;
  }
  if (handle->Init.Role == TWO_BOARD_LOWER && header->StdId >= TWO_BOARD_FOLD_STATUS_ID &&
      header->StdId <= TWO_BOARD_FOLD_SERVO_RAW_ID)
    return TwoBoard_ParseFoldTelemetry(&handle->FoldTelemetry, header, data);
  if (handle->Init.Role == TWO_BOARD_LOWER &&
      header->StdId == TWO_BOARD_FRICTION_TELEMETRY_ID)
  {
    handle->FrictionTelemetry = (TwoBoard_FrictionTelemetryTypeDef){
      .Valid = true,
      .LastRxTick = HAL_GetTick(),
      .RightRPM = (int16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8)),
      .LeftRPM = (int16_t)((uint16_t)data[2] | ((uint16_t)data[3] << 8)),
      .RightCurrent = (int16_t)((uint16_t)data[4] | ((uint16_t)data[5] << 8)),
      .LeftCurrent = (int16_t)((uint16_t)data[6] | ((uint16_t)data[7] << 8))
    };
    return true;
  }
  uint32_t expected = handle->Init.Role == TWO_BOARD_LOWER ? TWO_BOARD_STATUS_ID : TWO_BOARD_CONTROL_ID;
  if (header->StdId != expected || data[0] != TWO_BOARD_VERSION) return false;
  if (handle->Init.Role == TWO_BOARD_UPPER)
  {
    TwoBoard_CommandTypeDef command = {
      .Enabled = (data[2] & 1U) != 0U,
      .PitchEnabled = (data[2] & 2U) != 0U,
      .FrictionEnabled = (data[2] & 4U) != 0U,
      .Fold = (TwoBoard_FoldTypeDef)data[3],
      .PitchPermille = (int16_t)((uint16_t)data[4] | ((uint16_t)data[5] << 8)),
      .FeedCount = data[7],
      .Source = data[6]
    };
    if ((data[2] & ~7U) != 0U || !ValidCommand(&command)) return false;
    if (!command.Enabled || command.Source == 0U)
    {
      command = (TwoBoard_CommandTypeDef){0};
    }
    if (!command.PitchEnabled) command.PitchPermille = 0;
    handle->Command = command;
  }
  else
  {
    if ((data[2] & ~7U) != 0U || (data[3] & ~15U) != 0U) return false;
    handle->PeerMotorMask = data[3];
    handle->PeerStatus = (TwoBoard_StatusTypeDef){
      .Raised = (data[2] & 2U) != 0U,
      .FrictionReady = (data[2] & 4U) != 0U,
      .MotorMask = data[3]
    };
  }
  handle->ReceivedFrames++;
  handle->LastRxTick = HAL_GetTick();
  return true;
}

/** @brief 由共用 FIFO 分发器提交标准报文。 */
bool TwoBoard_ReceiveFrame(TwoBoard_HandleTypeDef *handle, const CAN_RxHeaderTypeDef *header,
                           const uint8_t data[8])
{
  return handle != NULL && handle->Init.CAN != NULL && header != NULL && data != NULL &&
      Receive(handle, header, data);
}

/** @brief 复制仍新鲜的摩擦轮遥测，过期或无数据时返回 false 和全零。 */
bool TwoBoard_ReadFrictionTelemetry(const TwoBoard_HandleTypeDef *handle,
                                    TwoBoard_FrictionTelemetryTypeDef *telemetry)
{
  if (telemetry == NULL) return false;
  *telemetry = (TwoBoard_FrictionTelemetryTypeDef){0};
  if (handle == NULL || handle->Init.Role != TWO_BOARD_LOWER || !handle->FrictionTelemetry.Valid ||
      HAL_GetTick() - handle->FrictionTelemetry.LastRxTick >= TWO_BOARD_FRICTION_AGE_MS) return false;
  *telemetry = handle->FrictionTelemetry;
  return true;
}

/** @brief 提交上板 IMU 快照，非有限样本明确发布无效状态。 */
HAL_StatusTypeDef TwoBoard_SetHeadingTelemetry(TwoBoard_HandleTypeDef *handle,
    bool valid, bool calibrated, float headingRad, float yawRateRadps, uint8_t ageMs)
{
  if (handle == NULL || handle->Init.CAN == NULL || handle->Init.Role != TWO_BOARD_UPPER) return HAL_ERROR;
  bool finite = isfinite(headingRad) && isfinite(yawRateRadps);
  handle->LocalHeading = (TwoBoard_HeadingTelemetryTypeDef){
    .Valid = valid && finite, .Calibrated = calibrated && finite, .AgeMs = ageMs,
    .HeadingRad = finite ? headingRad : 0.0f, .YawRateRadps = finite ? yawRateRadps : 0.0f
  };
  handle->HeadingSetTick = HAL_GetTick();
  handle->LocalHeadingSeen = true;
  return HAL_OK;
}

/** @brief 读取独立姿态快照，并合计上板样本年龄与本板接收后年龄。 */
bool TwoBoard_ReadHeadingTelemetry(const TwoBoard_HandleTypeDef *handle,
                                   TwoBoard_HeadingTelemetryTypeDef *out)
{
  if (out == NULL) return false;
  *out = (TwoBoard_HeadingTelemetryTypeDef){0};
  if (handle == NULL || handle->Init.Role != TWO_BOARD_LOWER || !handle->HeadingSeen) return false;
  *out = handle->HeadingTelemetry;
  uint32_t elapsed = HAL_GetTick() - out->RxTickMs;
  out->Valid = out->Valid && out->Calibrated && out->AgeMs < TWO_BOARD_HEADING_AGE_MS &&
      elapsed < TWO_BOARD_HEADING_AGE_MS - out->AgeMs;
  return out->Valid;
}

static void SendHeadingTelemetry(TwoBoard_HandleTypeDef *handle, uint32_t now)
{
  if (handle->Init.Role != TWO_BOARD_UPPER || !handle->LocalHeadingSeen ||
      now - handle->HeadingTxTick < TWO_BOARD_HEADING_TX_MS ||
      HAL_CAN_GetTxMailboxesFreeLevel(handle->Init.CAN) == 0U) return;
  const TwoBoard_HeadingTelemetryTypeDef *heading = &handle->LocalHeading;
  int16_t angle = (int16_t)(remainderf(heading->HeadingRad, 6.28318530718f) * 1000.0f);
  int16_t rate = (int16_t)fminf(32767.0f, fmaxf(-32767.0f, heading->YawRateRadps * 1000.0f));
  uint32_t pendingAge = now - handle->HeadingSetTick;
  uint32_t age = pendingAge < 255U - heading->AgeMs ? pendingAge + heading->AgeMs : 255U;
  const uint8_t data[8] = {
    TWO_BOARD_HEADING_VERSION, handle->HeadingSequence,
    (uint8_t)(heading->Valid | (heading->Calibrated << 1)), (uint8_t)age,
    (uint8_t)angle, (uint8_t)((uint16_t)angle >> 8),
    (uint8_t)rate, (uint8_t)((uint16_t)rate >> 8)
  };
  CAN_TxHeaderTypeDef header = {
    .StdId = TWO_BOARD_HEADING_TELEMETRY_ID, .IDE = CAN_ID_STD, .RTR = CAN_RTR_DATA, .DLC = 8U
  };
  uint32_t mailbox;
  if (HAL_CAN_AddTxMessage(handle->Init.CAN, &header, data, &mailbox) == HAL_OK)
  {
    handle->HeadingTxTick = now;
    handle->HeadingSequence++;
  }
}

/** @brief 每轮接收后独立发送心跳和姿态，下板意图 10 ms，上板心跳 20 ms、姿态 5 ms。 */
void TwoBoard_Poll(TwoBoard_HandleTypeDef *handle)
{
  if (handle == NULL || handle->Init.CAN == NULL) return;
  for (unsigned i = 0; i < 3U && !handle->SharedRx; i++)
  {
    if (HAL_CAN_GetRxFifoFillLevel(handle->Init.CAN, CAN_RX_FIFO1) == 0U) break;
    CAN_RxHeaderTypeDef header;
    uint8_t data[8];
    if (HAL_CAN_GetRxMessage(handle->Init.CAN, CAN_RX_FIFO1, &header, data) != HAL_OK) break;
    (void)Receive(handle, &header, data);
  }

  uint32_t now = HAL_GetTick();
  bool lower = handle->Init.Role == TWO_BOARD_LOWER;
  if (now - handle->LastTxTick >= (lower ? 10U : 20U) &&
      HAL_CAN_GetTxMailboxesFreeLevel(handle->Init.CAN) > 0U)
  {
    handle->LastTxTick = now;
    uint8_t data[8] = {TWO_BOARD_VERSION, handle->Sequence};
    if (lower)
    {
      const TwoBoard_CommandTypeDef *command = &handle->Command;
      data[2] = command->Enabled | (command->PitchEnabled << 1) | (command->FrictionEnabled << 2);
      data[3] = command->Fold;
      data[4] = (uint8_t)command->PitchPermille;
      data[5] = (uint8_t)((uint16_t)command->PitchPermille >> 8);
      data[6] = command->Source;
      data[7] = command->FeedCount;
    }
    else
    {
      data[2] = TwoBoard_Online(handle) | (handle->LocalStatus.Raised << 1) |
                (handle->LocalStatus.FrictionReady << 2);
      data[3] = handle->LocalStatus.MotorMask;
      for (unsigned i = 0; i < 4U; i++) data[4U + i] = (uint8_t)(now >> (8U * i));
    }
    CAN_TxHeaderTypeDef header = {
      .StdId = lower ? TWO_BOARD_CONTROL_ID : TWO_BOARD_STATUS_ID,
      .IDE = CAN_ID_STD, .RTR = CAN_RTR_DATA, .DLC = 8U
    };
    uint32_t mailbox;
    HAL_StatusTypeDef status = HAL_CAN_AddTxMessage(handle->Init.CAN, &header, data, &mailbox);
    if (status == HAL_OK)
    {
      handle->Sequence++;
      handle->QueuedFrames++;
    }
    else
    {
      handle->TxErrors++;
    }
  }
  SendHeadingTelemetry(handle, now);
}
