/**
  * @file    Shoot_Observe.c
  * @brief   观察上板两个无减速箱摩擦轮，周期发送零电流。
  */
#include "Common/Uart1_Buffer.h"
#include "Shoot_Observe.h"
#include "../Gimbal/Upper_Board/Upper_Motor_Config.h"
#include <stdio.h>

static UpperShoot_HandleTypeDef motors;
static UART_HandleTypeDef *serial;
static CAN_HandleTypeDef *bus;
static uint32_t lastSend, lastReport;
static unsigned nextReport;
static volatile struct
{
  int16_t RPM;
  uint32_t LastTick;
  uint32_t Frames;
} feedback[2];

/**
  * @brief  绑定上板 CAN2，只监听右 ID3 与左 ID4 的 C620 反馈。
  * @param  can 上板 CAN2。
  * @param  uart 状态输出串口。
  * @retval HAL_OK 初始化完成，其他值表示失败。
  */
HAL_StatusTypeDef ShootObserve_Init(CAN_HandleTypeDef *can, UART_HandleTypeDef *uart)
{
  if (bus != NULL || uart == NULL || UpperShoot_Init(&motors, can) != HAL_OK) return HAL_ERROR;
  CAN_FilterTypeDef filter = {0};
  filter.FilterBank = 14U;
  filter.SlaveStartFilterBank = 14U;
  filter.FilterMode = CAN_FILTERMODE_IDLIST;
  filter.FilterScale = CAN_FILTERSCALE_16BIT;
  filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
  filter.FilterActivation = ENABLE;
  filter.FilterIdHigh = filter.FilterMaskIdHigh = motors.FrictionRight.FeedbackID << 5;
  filter.FilterIdLow = filter.FilterMaskIdLow = motors.FrictionLeft.FeedbackID << 5;
  if (HAL_CAN_ConfigFilter(can, &filter) != HAL_OK || HAL_CAN_Start(can) != HAL_OK ||
      HAL_CAN_ActivateNotification(can, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
  {
    (void)HAL_CAN_Stop(can);
    return HAL_ERROR;
  }
  bus = can;
  serial = uart;
  return HAL_OK;
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *can)
{
  if (can != bus) return;
  while (HAL_CAN_GetRxFifoFillLevel(can, CAN_RX_FIFO0) != 0U)
  {
    CAN_RxHeaderTypeDef header;
    uint8_t data[8];
    if (HAL_CAN_GetRxMessage(can, CAN_RX_FIFO0, &header, data) != HAL_OK) break;
    if (header.IDE != CAN_ID_STD || header.RTR != CAN_RTR_DATA || header.DLC != 8U) continue;
    unsigned index;
    if (header.StdId == motors.FrictionRight.FeedbackID) index = 0U;
    else if (header.StdId == motors.FrictionLeft.FeedbackID) index = 1U;
    else continue;
    feedback[index].RPM = (int16_t)(((uint16_t)data[2] << 8) | data[3]);
    feedback[index].LastTick = HAL_GetTick();
    feedback[index].Frames++;
  }
}

/** @brief 观察两个电调的在线情况；转速与正反转尚待实测配置。 */
void ShootObserve_Poll(void)
{
  if (bus == NULL) return;
  uint32_t now = HAL_GetTick();
  if (now - lastSend >= 10U)
  {
    const uint8_t zero[8] = {0};
    CAN_TxHeaderTypeDef header = {
      .StdId = motors.FrictionRight.CommandID, .IDE = CAN_ID_STD,
      .RTR = CAN_RTR_DATA, .DLC = 8U
    };
    uint32_t mailbox;
    if (HAL_CAN_GetTxMailboxesFreeLevel(bus) > 0U)
    {
      (void)HAL_CAN_AddTxMessage(bus, &header, zero, &mailbox);
    }
    lastSend = now;
  }
}

/** @brief 低优先级输出摩擦轮只读快照。 */
void ShootObserve_Report(void)
{
  if (bus == NULL) return;
  uint32_t now = HAL_GetTick();
  if (now - lastReport < 200U) return;
  lastReport = now;
  unsigned index = nextReport;
  nextReport ^= 1U;
  uint32_t irq = __get_PRIMASK();
  __disable_irq();
  int16_t rpm = feedback[index].RPM;
  uint32_t frames = feedback[index].Frames;
  uint32_t lastTick = feedback[index].LastTick;
  __set_PRIMASK(irq);
  char line[128];
  int length = snprintf(line, sizeof(line),
      "SHOOT wheel=%s id=%u online=%u rpm=%d frames=%lu\r\n",
      index == 0U ? "RIGHT" : "LEFT", index == 0U ? 3U : 4U,
      (unsigned)(frames != 0U && now - lastTick <= 100U), rpm, (unsigned long)frames);
  if (length > 0 && (unsigned)length < sizeof(line))
  {
    (void)Uart1_Buffer_Write((const uint8_t *)line, (uint16_t)length);
  }
}
