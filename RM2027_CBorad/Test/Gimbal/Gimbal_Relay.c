/**
  * @file    Gimbal_Relay.c
  * @brief   仅用于位置观察的 CAN1 分包与下板串口输出。
  */
#include "Common/Uart1_Buffer.h"
#include "Gimbal_Relay.h"
#include "Board_Config.h"
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#define RELAY_PARTS 7U                    /*!< 单轴一份观测数据在板间传输时拆分的帧数。 */
#define RELAY_LENGTH 42U                  /*!< 单轴一份完整观测数据的长度（字节）。 */
#define RELAY_TIMEOUT_MS 600U             /*!< 下板收到的单轴观测数据的有效时限（ms）。 */

static CAN_HandleTypeDef *relayCAN;
static UART_HandleTypeDef *relayUART;
static uint8_t payload[2][RELAY_LENGTH];
static uint8_t sequence[2];
static uint8_t nextPart[2];
#if RM2027_BOARD_ROLE == RM2027_ROLE_LOWER
static uint32_t updateTick[2];
static uint32_t receivedParts[2];
static uint32_t rejectedParts[2];
#endif
static uint8_t haveState[2];
static unsigned nextAxis;

HAL_StatusTypeDef GimbalRelay_Init(CAN_HandleTypeDef *can, UART_HandleTypeDef *uart)
{
  if (can == NULL || can->Instance != CAN1 || relayCAN != NULL) return HAL_ERROR;
#if RM2027_BOARD_ROLE == RM2027_ROLE_LOWER
  if (uart == NULL) return HAL_ERROR;
#endif
  CAN_FilterTypeDef filter = {0};
  filter.FilterBank = 0U;
  filter.SlaveStartFilterBank = 14U;
  filter.FilterMode = CAN_FILTERMODE_IDLIST;
  filter.FilterScale = CAN_FILTERSCALE_16BIT;
  filter.FilterFIFOAssignment = CAN_FILTER_FIFO1;
  filter.FilterActivation = ENABLE;
  filter.FilterIdHigh = filter.FilterMaskIdHigh = 0x110U << 5;
  filter.FilterIdLow = filter.FilterMaskIdLow = 0x111U << 5;
  if (HAL_CAN_ConfigFilter(can, &filter) != HAL_OK || HAL_CAN_Start(can) != HAL_OK) return HAL_ERROR;
  relayCAN = can;
  relayUART = uart;
  return HAL_OK;
}

#if RM2027_BOARD_ROLE == RM2027_ROLE_UPPER
static void PutFloat(uint8_t *data, float value)
{
  memcpy(data, &value, sizeof(value));
}

/** @brief 每份快照七个连续分包，发送中保留原快照以免混合两次测量。 */
void GimbalRelay_Publish(unsigned axis, const Gimbal_FoldFeedbackTypeDef *state)
{
  if (axis > 1U || state == NULL || haveState[axis]) return;
  uint8_t *p = payload[axis];
  p[0] = state->Online;
  p[1] = state->State;
  p[2] = (uint8_t)state->PositionRaw;
  p[3] = (uint8_t)(state->PositionRaw >> 8);
  PutFloat(p + 4, state->PositionMax);
  PutFloat(p + 8, state->PositionRad);
  PutFloat(p + 12, state->TravelFromStart);
  PutFloat(p + 16, state->MinTravel);
  PutFloat(p + 20, state->MaxTravel);
  PutFloat(p + 24, state->MinPositionRad);
  PutFloat(p + 28, state->MaxPositionRad);
  memcpy(p + 32, &state->Segment, 4U);
  memcpy(p + 36, &state->Frames, 4U);
  p[40] = state->RangeReceived;
  p[41] = 1U;
  sequence[axis]++;
  nextPart[axis] = 0U;
  haveState[axis] = 1U;
}

/* 同 ID 分包只保留一帧在途，避免多个邮箱按邮箱号仲裁而改变包序。 */
static uint8_t txPending;
static uint32_t txMailbox;
static uint32_t txTick;
static unsigned txAxis;

void GimbalRelay_Poll(void)
{
  if (relayCAN == NULL) return;
  uint32_t now = HAL_GetTick();
  if (txPending)
  {
    if (HAL_CAN_IsTxMessagePending(relayCAN, txMailbox))
    {
      if (now - txTick >= 10U)
      {
        (void)HAL_CAN_AbortTxRequest(relayCAN, txMailbox);
      }
      return;
    }
    uint32_t shift = 8U * POSITION_VAL(txMailbox);
    uint32_t result = (relayCAN->Instance->TSR >> shift) & 0x0FU;
    relayCAN->Instance->TSR = CAN_TSR_RQCP0 << shift;
    txPending = 0U;
    if ((result & CAN_TSR_TXOK0) != 0U)
    {
      nextPart[txAxis]++;
      if (nextPart[txAxis] == RELAY_PARTS) haveState[txAxis] = 0U;
      nextAxis = txAxis ^ 1U;
    }
    else
    {
      /* 未成功的分包保持原序号重试，不能跳过后继续发送。 */
      txTick = now;
      return;
    }
  }
  if (now - txTick < 1U) return;
  unsigned axis = nextAxis;
  if (!haveState[axis]) axis ^= 1U;
  if (!haveState[axis] || HAL_CAN_GetTxMailboxesFreeLevel(relayCAN) == 0U) return;
  uint8_t part = nextPart[axis];
  uint8_t data[8] = {sequence[axis], part};
  memcpy(data + 2, payload[axis] + part * 6U, 6U);
  CAN_TxHeaderTypeDef header = {
    .StdId = 0x110U + axis, .IDE = CAN_ID_STD, .RTR = CAN_RTR_DATA, .DLC = 8U
  };
  if (HAL_CAN_AddTxMessage(relayCAN, &header, data, &txMailbox) == HAL_OK)
  {
    txAxis = axis;
    txTick = now;
    txPending = 1U;
  }
}
#else
static uint8_t assembling[2][RELAY_LENGTH];
static uint32_t assemblyTick[2];

/** @brief 下板不发布位置数据。 */
void GimbalRelay_Publish(unsigned axis, const Gimbal_FoldFeedbackTypeDef *state)
{
  (void)axis;
  (void)state;
}

static void Receive(void)
{
  for (unsigned i = 0U; i < 3U; i++)
  {
    if (HAL_CAN_GetRxFifoFillLevel(relayCAN, CAN_RX_FIFO1) == 0U) break;
    CAN_RxHeaderTypeDef header;
    uint8_t data[8];
    if (HAL_CAN_GetRxMessage(relayCAN, CAN_RX_FIFO1, &header, data) != HAL_OK) break;
    if (header.IDE != CAN_ID_STD || header.RTR != CAN_RTR_DATA ||
        header.DLC != 8U || header.StdId < 0x110U || header.StdId > 0x111U) continue;
    unsigned axis = header.StdId - 0x110U;
    receivedParts[axis]++;
    unsigned part = data[1];
    if (part == 0U)
    {
      sequence[axis] = data[0];
      nextPart[axis] = 0U;
      assemblyTick[axis] = HAL_GetTick();
    }
    if (part >= RELAY_PARTS || part != nextPart[axis] || sequence[axis] != data[0] ||
        HAL_GetTick() - assemblyTick[axis] > 100U)
    {
      nextPart[axis] = RELAY_PARTS;
      rejectedParts[axis]++;
      continue;
    }
    memcpy(assembling[axis] + part * 6U, data + 2, 6U);
    nextPart[axis]++;
    if (nextPart[axis] == RELAY_PARTS && assembling[axis][41] == 1U)
    {
      memcpy(payload[axis], assembling[axis], RELAY_LENGTH);
      haveState[axis] = 1U;
      updateTick[axis] = HAL_GetTick();
    }
  }
}

static float ReadFloat(const uint8_t *data)
{
  float value;
  memcpy(&value, data, sizeof(value));
  return value;
}

/** @brief 仅下板 UART1 输出完整快照，链路过期时标记 link=0。 */
void GimbalRelay_Poll(void)
{
  if (relayCAN != NULL) Receive();
}

/** @brief 诊断任务输出完整 CAN1 组包快照。 */
void GimbalRelay_Report(void)
{
  static char line[320];
  static uint32_t lastReport;
  if (relayCAN == NULL || relayUART == NULL) return;

  uint32_t now = HAL_GetTick();
  if (now - lastReport < 200U) return;
  lastReport = now;
  unsigned axis = nextAxis;
  nextAxis ^= 1U;
  uint8_t snapshot[RELAY_LENGTH];
  uint32_t irq = __get_PRIMASK();
  __disable_irq();
  memcpy(snapshot, payload[axis], sizeof(snapshot));
  bool link = haveState[axis] && now - updateTick[axis] < RELAY_TIMEOUT_MS;
  uint32_t received = receivedParts[axis], rejected = rejectedParts[axis];
  __set_PRIMASK(irq);
  const uint8_t *p = snapshot;
  uint32_t segment, frames;
  memcpy(&segment, p + 32, 4U);
  memcpy(&frames, p + 36, 4U);
  int count = snprintf(line, sizeof(line),
      "%s link=%u online=%u state=%u raw=%u pmaxRead=%u pmax=%.3f angle_rad=%.3f "
      "travel_rad=%.3f range=[%.3f,%.3f] min_rad=%.3f max_rad=%.3f segment=%lu frames=%lu rx_parts=%lu bad_parts=%lu can1_esr=0x%08lX\r\n",
      axis == 0U ? "FOLD" : "PITCH", (unsigned)link, (unsigned)(link && p[0]),
      p[1], (unsigned)((uint16_t)p[2] | ((uint16_t)p[3] << 8)),
      (unsigned)(link && p[40]), (double)ReadFloat(p + 4), (double)ReadFloat(p + 8),
      (double)ReadFloat(p + 12), (double)ReadFloat(p + 16), (double)ReadFloat(p + 20),
      (double)ReadFloat(p + 24), (double)ReadFloat(p + 28),
      (unsigned long)segment, (unsigned long)frames,
      (unsigned long)received, (unsigned long)rejected,
      (unsigned long)relayCAN->Instance->ESR);
  if (count > 0 && (unsigned)count < sizeof(line))
    (void)Uart1_Buffer_Write((const uint8_t *)line, (uint16_t)count);
}
#endif

#if RM2027_BOARD_ROLE == RM2027_ROLE_UPPER
void GimbalRelay_Report(void) {}
#endif
