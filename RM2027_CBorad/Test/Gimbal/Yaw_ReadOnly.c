/**
  * @file    Yaw_ReadOnly.c
  * @brief   下板只读观测入口。替代常规 LowerBoard 实现，仅启用 CAN2 Yaw 查询。
  */
#include "Common/Uart1_Buffer.h"
#include "Board/LowerBoard.h"
#include "Gimbal/Yaw_Axis.h"
#include "usart.h"
#include <stdio.h>

#define YAW_QUERY_PERIOD_MS 20U
#define YAW_REPORT_PERIOD_MS 200U
#define YAW_FEEDBACK_TIMEOUT_MS 100U

static CAN_HandleTypeDef *yawBus;
static uint32_t queued, failed;
static const uint8_t parameterRegisters[] = {0x0AU, 0x15U, 0x16U, 0x17U};

HAL_StatusTypeDef LowerBoard_Init(CAN_HandleTypeDef *can)
{
  if (yawBus != NULL || can == NULL || Gimbal_YawTestInit(can) != HAL_OK ||
      HAL_CAN_Start(can) != HAL_OK)
  {
    return HAL_ERROR;
  }
  if (HAL_CAN_ActivateNotification(can, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
  {
    (void)HAL_CAN_Stop(can);
    return HAL_ERROR;
  }
  yawBus = can;
  return HAL_OK;
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *can)
{
  while (can == yawBus && HAL_CAN_GetRxFifoFillLevel(can, CAN_RX_FIFO0) != 0U)
  {
    CAN_RxHeaderTypeDef header;
    uint8_t data[8];
    if (HAL_CAN_GetRxMessage(can, CAN_RX_FIFO0, &header, data) != HAL_OK) break;
    Gimbal_YawParseFeedback(can, &header, data);
  }
}

void LowerBoard_Poll(void)
{
  static uint32_t lastQuery;
  static unsigned nextQuery;
  static bool queryStatus = true;
  if (yawBus == NULL) return;

  uint32_t now = HAL_GetTick();
  if (now - lastQuery >= YAW_QUERY_PERIOD_MS)
  {
    lastQuery = now;
    const CAN_TxHeaderTypeDef header = {
      .StdId = 0x7FFU, .IDE = CAN_ID_STD, .RTR = CAN_RTR_DATA, .DLC = 8U
    };
    const uint8_t data[8] = {
      GIMBAL_YAW_MOTOR_ID, 0U, queryStatus ? 0xCCU : 0x33U,
      queryStatus ? 0U : parameterRegisters[nextQuery]
    };
    uint32_t mailbox;
    if (HAL_CAN_AddTxMessage(yawBus, &header, data, &mailbox) == HAL_OK)
    {
      ++queued;
      if (!queryStatus) nextQuery = (nextQuery + 1U) % sizeof(parameterRegisters);
      queryStatus = !queryStatus;
    }
    else
    {
      ++failed;
    }
  }

}

/** @brief 诊断任务读取反馈和查询计数。 */
void LowerBoard_Report(void)
{
  static char line[384];
  static uint32_t lastReport;
  if (yawBus == NULL) return;
  uint32_t now = HAL_GetTick();

  if (now - lastReport < YAW_REPORT_PERIOD_MS) return;
  lastReport = now;

  uint32_t irq = __get_PRIMASK();
  __disable_irq();
  now = HAL_GetTick();
  Gimbal_YawStatusTypeDef feedback = gimbal_yaw_status;
  uint32_t reportQueued = queued, reportFailed = failed;
  __set_PRIMASK(irq);

  bool online = feedback.Frames != 0U && now - feedback.LastTick <= YAW_FEEDBACK_TIMEOUT_MS;
  float angle = (2.0f * (float)feedback.PositionRaw / 65535.0f - 1.0f) * feedback.PositionMax;
  int count = snprintf(line, sizeof(line),
      "YAW_READ id=%u master=%u online=%u state=%u modeRead=%u mode=%lu "
      "pmaxRead=%u pmax=%.3f vmax=%.3f tmax=%.3f raw=%u angle_rad=%.4f "
      "frames=%lu queued=%lu failed=%lu\r\n",
      GIMBAL_YAW_MOTOR_ID, GIMBAL_YAW_MASTER_ID, (unsigned)online, (unsigned)feedback.State,
      (unsigned)feedback.ModeReceived, (unsigned long)feedback.MotorMode,
      (unsigned)feedback.PositionMaxReceived,
      (double)feedback.PositionMax, (double)feedback.VelocityMax, (double)feedback.TorqueMax,
      (unsigned)feedback.PositionRaw, (double)angle, (unsigned long)feedback.Frames,
      (unsigned long)reportQueued, (unsigned long)reportFailed);
  if (count > 0 && (unsigned)count < sizeof(line))
    (void)Uart1_Buffer_Write((const uint8_t *)line, (uint16_t)count);
}
