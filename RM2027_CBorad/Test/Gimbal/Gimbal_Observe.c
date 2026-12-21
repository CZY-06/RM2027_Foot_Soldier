/**
  * @file    Gimbal_Observe.c
  * @brief   折叠与俯仰 DM-J4310-2EC 的失能状态反馈观察。
  */
#include "Common/Uart1_Buffer.h"
#include "Gimbal_Observe.h"
#if defined(RM2027_GIMBAL_RELAY)
#include "Gimbal_Relay.h"
#endif
#include "Board_Config.h"
#include "DM_J4310_2EC_Driver.h"
#include "Upper_Board/Upper_Motor_Config.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#if RM2027_BOARD_ROLE == RM2027_ROLE_UPPER

#define FOLD_MOTOR_MASTER_ID    UPPER_FOLD_MASTER_ID  /*!< 折叠轴反馈帧的 CAN 标准 ID，取自上板配置。 */
#define PITCH_MOTOR_MASTER_ID   UPPER_PITCH_MASTER_ID  /*!< 俯仰轴反馈帧的 CAN 标准 ID，取自上板配置。 */
#define FEEDBACK_TIMEOUT_MS   100U        /*!< 云台电机反馈的有效时限（ms），超时标记为离线。 */
#define QUERY_PERIOD_MS        20U        /*!< 每 20 ms 查询一个轴的位置和 PMAX。 */
#define REPORT_PERIOD_MS      200U        /*!< 云台观测结果的上报间隔（ms），每次上报一个轴。 */

volatile Gimbal_FoldFeedbackTypeDef gimbal_fold_feedback;
volatile Gimbal_FoldFeedbackTypeDef gimbal_pitch_feedback;

static CAN_HandleTypeDef *testCAN;
static UART_HandleTypeDef *testUART;
static UpperGimbal_HandleTypeDef motors;
static uint32_t lastQueryTick;
static uint32_t lastReportTick;
static uint16_t previousRaw[2];
static uint8_t haveBaseline[2];
#if !defined(RM2027_GIMBAL_RELAY)
static uint32_t statusQueued[2];
static uint32_t pmaxQueued[2];
static char reportLine[384];
#endif

HAL_StatusTypeDef Gimbal_TestInit(CAN_HandleTypeDef *can, UART_HandleTypeDef *uart)
{
  if (can == NULL || uart == NULL || testCAN != NULL)
  {
    return HAL_ERROR;
  }

  /* 保持电机失能，按驱动器 Master ID 接收只读查询的反馈。 */
  if (UpperGimbal_Init(&motors, can) != HAL_OK)
  {
    return HAL_ERROR;
  }

  /* CAN2 的反馈列表只接收本测试所需的折叠与 Pitch Master ID。 */
  CAN_FilterTypeDef filter = {0};
  filter.FilterBank = 14U;
  filter.SlaveStartFilterBank = 14U;
  filter.FilterMode = CAN_FILTERMODE_IDLIST;
  filter.FilterScale = CAN_FILTERSCALE_16BIT;
  filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
  filter.FilterActivation = ENABLE;
  filter.FilterIdHigh = FOLD_MOTOR_MASTER_ID << 5;
  filter.FilterIdLow = PITCH_MOTOR_MASTER_ID << 5;
  filter.FilterMaskIdHigh = FOLD_MOTOR_MASTER_ID << 5;
  filter.FilterMaskIdLow = PITCH_MOTOR_MASTER_ID << 5;
  if (HAL_CAN_ConfigFilter(can, &filter) != HAL_OK)
  {
    return HAL_ERROR;
  }

  testCAN = can;
  testUART = uart;
  if (HAL_CAN_Start(can) != HAL_OK ||
      HAL_CAN_ActivateNotification(can, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
  {
    testCAN = NULL;
    testUART = NULL;
    return HAL_ERROR;
  }
  return HAL_OK;
}

/** @brief 更新 DM4310 反馈，记录单圈位置和本次上电后的连续相对行程。 */
#if RM2027_BOARD_ROLE == RM2027_ROLE_UPPER
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *can)
{
  if (can != testCAN)
  {
    return;
  }

  CAN_RxHeaderTypeDef header;
  uint8_t data[8];
  while (HAL_CAN_GetRxFifoFillLevel(can, CAN_RX_FIFO0) != 0U)
  {
    if (HAL_CAN_GetRxMessage(can, CAN_RX_FIFO0, &header, data) != HAL_OK)
    {
      break;
    }
    if (header.IDE != CAN_ID_STD || header.RTR != CAN_RTR_DATA || header.DLC != 8U)
    {
      continue;
    }
    unsigned index;
    if (header.StdId == motors.Fold.FeedbackID) index = 0U;
    else if (header.StdId == motors.Pitch.FeedbackID) index = 1U;
    else continue;
    uint8_t expectedID = index == 0U ? UPPER_FOLD_CAN_ID : UPPER_PITCH_CAN_ID;
    volatile Gimbal_FoldFeedbackTypeDef *feedback =
        index == 0U ? &gimbal_fold_feedback : &gimbal_pitch_feedback;
    if (data[0] == expectedID && data[1] == 0U && data[2] == 0x33U)
    {
      if (data[3] == 0x15U)
      {
        float maximum;
        memcpy(&maximum, data + 4, sizeof(maximum));
        if (isfinite(maximum) && maximum > 0.0f)
        {
          if (!feedback->RangeReceived || feedback->PositionMax != maximum)
          {
            haveBaseline[index] = 0U;
            feedback->TravelFromStart = 0.0f;
            feedback->MinTravel = feedback->MaxTravel = 0.0f;
          }
          feedback->PositionMax = maximum;
          feedback->RangeReceived = 1U;
        }
      }
      continue;
    }
    if ((data[0] & 0x0FU) != expectedID) continue;

    uint16_t raw = ((uint16_t)data[1] << 8) | data[2];
    uint32_t now = HAL_GetTick();
    if (feedback->Frames != 0U && now - feedback->LastTick > FEEDBACK_TIMEOUT_MS)
    {
      /* 反馈中断后重新读取量程，下一段测量重新建立原点和范围。 */
      feedback->RangeReceived = 0U;
      haveBaseline[index] = 0U;
    }
    feedback->State = data[0] >> 4;
    feedback->PositionRaw = raw;
    feedback->PositionRad = ((float)raw / 65535.0f * 2.0f - 1.0f) * feedback->PositionMax;
    feedback->LastTick = now;
    feedback->Frames++;

    if (!feedback->RangeReceived) continue;
    if (!haveBaseline[index])
    {
      previousRaw[index] = raw;
      haveBaseline[index] = 1U;
      feedback->TravelFromStart = 0.0f;
      feedback->MinTravel = 0.0f;
      feedback->MaxTravel = 0.0f;
      feedback->OriginRad = feedback->PositionRad;
      feedback->UnwrappedRad = feedback->PositionRad;
      feedback->MinPositionRad = feedback->PositionRad;
      feedback->MaxPositionRad = feedback->PositionRad;
      feedback->Segment++;
    }
    else
    {
      int32_t difference = (int32_t)raw - previousRaw[index];
      if (difference > 32767) difference -= 65536;
      if (difference < -32768) difference += 65536;
      feedback->TravelFromStart += (float)difference * (2.0f * feedback->PositionMax / 65536.0f);
      previousRaw[index] = raw;
      feedback->UnwrappedRad = feedback->OriginRad + feedback->TravelFromStart;
      if (feedback->UnwrappedRad < feedback->MinPositionRad)
      {
        feedback->MinPositionRad = feedback->UnwrappedRad;
      }
      if (feedback->UnwrappedRad > feedback->MaxPositionRad)
      {
        feedback->MaxPositionRad = feedback->UnwrappedRad;
      }
      if (feedback->TravelFromStart < feedback->MinTravel)
      {
        feedback->MinTravel = feedback->TravelFromStart;
      }
      if (feedback->TravelFromStart > feedback->MaxTravel)
      {
        feedback->MaxTravel = feedback->TravelFromStart;
      }
    }
  }
}
#endif

/** @brief 请求反馈并通过 UART1 输出当前角度与手动检查行程。 */
void Gimbal_TestPoll(void)
{
  if (testCAN == NULL || testUART == NULL)
  {
    return;
  }

  uint32_t now = HAL_GetTick();
  if (now - lastQueryTick >= QUERY_PERIOD_MS)
  {
    lastQueryTick = now;
    static unsigned queryAxis;
    const DMJ4310_HandleTypeDef *motor = queryAxis == 0U ? &motors.Fold : &motors.Pitch;
    uint16_t motorID = queryAxis == 0U ? UPPER_FOLD_CAN_ID : UPPER_PITCH_CAN_ID;
    (void)DMJ4310_Disable(motor);
    const CAN_TxHeaderTypeDef header = {
      .StdId = 0x7FFU, .IDE = CAN_ID_STD, .RTR = CAN_RTR_DATA, .DLC = 8U
    };
    const uint8_t statusQuery[8] = {(uint8_t)motorID, (uint8_t)(motorID >> 8), 0xCCU};
    const uint8_t pmaxQuery[8] = {(uint8_t)motorID, (uint8_t)(motorID >> 8), 0x33U, 0x15U};
    uint32_t mailbox;
    HAL_StatusTypeDef status = HAL_CAN_AddTxMessage(testCAN, &header, statusQuery, &mailbox);
    HAL_StatusTypeDef pmax = HAL_CAN_AddTxMessage(testCAN, &header, pmaxQuery, &mailbox);
#if !defined(RM2027_GIMBAL_RELAY)
    statusQueued[queryAxis] += status == HAL_OK;
    pmaxQueued[queryAxis] += pmax == HAL_OK;
#else
    (void)status;
    (void)pmax;
#endif
    queryAxis ^= 1U;
  }

  gimbal_fold_feedback.Online =
      (gimbal_fold_feedback.Frames != 0U) &&
      (now - gimbal_fold_feedback.LastTick <= FEEDBACK_TIMEOUT_MS);

#if defined(RM2027_GIMBAL_RELAY)
  /* CAN1 分包发布与发送由同一个控制任务顺序执行。 */
  Gimbal_TestReport();
#endif
}

/** @brief 位置观察输出，UART 版本由诊断任务调用。 */
void Gimbal_TestReport(void)
{
  if (testCAN == NULL || testUART == NULL) return;
  uint32_t now = HAL_GetTick();
  if (now - lastReportTick < REPORT_PERIOD_MS)
  {
    return;
  }
  lastReportTick = now;

  static unsigned reportAxis;
  volatile Gimbal_FoldFeedbackTypeDef *feedback =
      reportAxis == 0U ? &gimbal_fold_feedback : &gimbal_pitch_feedback;
  const char *name = reportAxis == 0U ? "FOLD" : "PITCH";
  reportAxis ^= 1U;
  uint32_t irq = __get_PRIMASK();
  __disable_irq();
  Gimbal_FoldFeedbackTypeDef snapshot = *feedback;
  snapshot.Online = snapshot.Frames != 0U && now - snapshot.LastTick <= FEEDBACK_TIMEOUT_MS;
  __set_PRIMASK(irq);
#if defined(RM2027_GIMBAL_RELAY)
  GimbalRelay_Publish(name[0] == 'F' ? 0U : 1U, &snapshot);
#else
  unsigned axis = reportAxis ^ 1U;
  int length = snprintf(reportLine, sizeof(reportLine),
      "%s online=%u state=%u raw=%u pmaxRead=%u pmax=%.3f angle_rad=%.4f "
      "travel_rad=%.3f range=[%.3f,%.3f] min_rad=%.3f max_rad=%.3f segment=%lu frames=%lu "
      "statusQueued=%lu pmaxQueued=%lu can2_esr=0x%08lX\r\n",
      name, (unsigned)snapshot.Online,
      (unsigned)snapshot.State,
      (unsigned)snapshot.PositionRaw,
      (unsigned)snapshot.RangeReceived, (double)snapshot.PositionMax,
      (double)snapshot.PositionRad,
      (double)snapshot.TravelFromStart,
      (double)snapshot.MinTravel,
      (double)snapshot.MaxTravel,
      (double)snapshot.MinPositionRad, (double)snapshot.MaxPositionRad,
      (unsigned long)snapshot.Segment, (unsigned long)snapshot.Frames,
      (unsigned long)statusQueued[axis], (unsigned long)pmaxQueued[axis],
      (unsigned long)testCAN->Instance->ESR);
  if (length > 0 && (size_t)length < sizeof(reportLine))
  {
    (void)Uart1_Buffer_Write((const uint8_t *)reportLine, (uint16_t)length);
  }
#endif
}

#endif
