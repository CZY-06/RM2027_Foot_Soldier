/** @file test_fold_telemetry.c
  * @brief 从下板 CAN1 轮询入口验证颈部遥测、独立过期及心跳隔离。
  */
#include "Two_Board.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

CAN_TypeDef test_can1;
static CAN_HandleTypeDef can = {.Instance = CAN1};
static uint32_t now;
static CAN_RxHeaderTypeDef frame;
static uint8_t payload[8];
static bool queued;
static uint32_t txFree;
static CAN_TxHeaderTypeDef txHeader;
static uint8_t txData[8];

uint32_t HAL_GetTick(void) { return now; }
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *bus) { assert(bus == &can); return HAL_OK; }
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *bus, CAN_FilterTypeDef *f)
{
  assert(bus == &can && f->FilterFIFOAssignment == CAN_FILTER_FIFO1);
  if (f->FilterBank == 0U)
  {
    assert(f->FilterIdHigh == (0x101U << 5) && f->FilterMaskIdHigh == (0x113U << 5));
    assert(f->FilterIdLow == (0x102U << 5));
    assert(f->FilterMaskIdLow == (0x114U << 5));
  }
  else if (f->FilterBank == 2U)
  {
    assert(f->FilterIdHigh == (0x103U << 5) && f->FilterIdLow == (0x115U << 5));
    assert(f->FilterMaskIdHigh == (0x118U << 5) && f->FilterMaskIdLow == (0x119U << 5));
  }
  else
  {
    assert(f->FilterBank == 3U && f->FilterIdHigh == (0x11AU << 5));
    assert(f->FilterIdLow == (0x116U << 5) && f->FilterMaskIdHigh == (0x117U << 5) &&
        f->FilterMaskIdLow == (0x117U << 5));
  }
  return HAL_OK;
}
uint32_t HAL_CAN_GetRxFifoFillLevel(CAN_HandleTypeDef *bus, uint32_t fifo)
{
  assert(bus == &can && fifo == CAN_RX_FIFO1);
  return queued;
}
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *bus, uint32_t fifo,
                                      CAN_RxHeaderTypeDef *header, uint8_t *data)
{
  assert(bus == &can && fifo == CAN_RX_FIFO1 && queued);
  *header = frame;
  memcpy(data, payload, sizeof(payload));
  queued = false;
  return HAL_OK;
}
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *bus) { assert(bus == &can); return txFree; }
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *bus, const CAN_TxHeaderTypeDef *header,
                                      const uint8_t *data, uint32_t *mailbox)
{
  assert(bus == &can && txFree != 0U);
  txHeader = *header;
  memcpy(txData, data, sizeof(txData));
  *mailbox = 1U;
  return HAL_OK;
}
static void Receive(TwoBoard_HandleTypeDef *link, uint32_t id, const uint8_t data[8])
{
  frame = (CAN_RxHeaderTypeDef){.IDE=CAN_ID_STD,.RTR=CAN_RTR_DATA,.DLC=8U,.StdId=id};
  memcpy(payload, data, sizeof(payload));
  queued = true;
  TwoBoard_Poll(link);
}
int main(void)
{
  TwoBoard_InitTypeDef config;
  TwoBoard_StructInit(&config);
  config.CAN = &can;
  TwoBoard_HandleTypeDef link;
  TwoBoard_FoldTelemetryTypeDef fold;
  assert(TwoBoard_Init(&link, &config) == HAL_OK);
  Receive(&link, 0x114U, (uint8_t[8]){0x34,0x12,1,0,7,8,0,0x80});
  TwoBoard_ReadFoldTelemetry(&link, &fold);
  assert(!fold.StatusValid && fold.DiagnosticValid && fold.Fault == 0x80U);
  Receive(&link, 0x113U, (uint8_t[8]){4,0x6f,0x16,0xfc,0x08,0xf8,0x64,0x00});
  TwoBoard_ReadFoldTelemetry(&link, &fold);
  assert(fold.StatusValid && fold.Phase == 4U && fold.Flags == 0x6fU);
  assert(fabsf(fold.MeasuredRad + 1.002f) < 0.0001f && fabsf(fold.TargetRad + 2.040f) < 0.0001f);
  assert(!TwoBoard_Online(&link));
  TwoBoard_FrictionTelemetryTypeDef friction;
  Receive(&link, 0x102U, (uint8_t[8]){0x60,0xf0,0xa0,0x0f,0x9c,0xff,0x64,0});
  assert(TwoBoard_ReadFrictionTelemetry(&link, &friction));
  assert(friction.RightRPM == -4000 && friction.LeftRPM == 4000);
  assert(friction.RightCurrent == -100 && friction.LeftCurrent == 100);
  assert(!TwoBoard_Online(&link));
  Receive(&link, 0x115U, (uint8_t[8]){0x18,0xfc,0x88,0x13,0x70,0x17,1,1});
  Receive(&link, 0x116U, (uint8_t[8]){0xB3,0,150,0,30,0,1,0});
  Receive(&link, 0x117U, (uint8_t[8]){0x78,0xec,0x28,0xec,0x18,0xfc,0x64,0});
  Receive(&link, 0x118U, (uint8_t[8]){0xB5,19,0x08,0xf8,0,0,0,0});
  Receive(&link, 0x119U, (uint8_t[8]){0xB6,19,0xb8,0x0b,0xb8,0x0b,0x34,0x12});
  Receive(&link, 0x11AU, (uint8_t[8]){0xB7,31,0x02,0x69,0x89,0x59,0x54,0xf1});
  TwoBoard_ReadFoldTelemetry(&link, &fold);
  assert(fold.MotionValid && fold.MotorState == 1U && fold.ActualSpeedRadps == -1.0f);
  assert(fold.GainsValid && fabsf(fold.Kp - 1.5f) < 0.001f && fabsf(fold.Ki - .3f) < 0.001f);
  assert(fold.WaveValid && fabsf(fold.WaveMeasuredRad + 1.0f) < 0.001f);
  assert(fold.CmdValid && fabsf(fold.CmdPositionRad + 2.04f) < 0.001f);
  assert(fold.HoldGainValid && fold.HoldKp == 30.0f && fold.HoldFeedbackCount == 0x1234U);
  assert(fold.ServoRawValid && fold.NeckRaw == 0x6902U && fold.PitchRaw == 0x5989U);
  Receive(&link, 0x119U, (uint8_t[8]){0x00,0});
  assert(link.FoldTelemetry.HoldGainValid);
  Receive(&link, 0x118U, (uint8_t[8]){0xB5,0});
  assert(!link.FoldTelemetry.CmdValid);
  assert(link.ReceivedFrames == 0U && !TwoBoard_Online(&link));
  now = 80U;
  TwoBoard_ReadFoldTelemetry(&link, &fold);
  assert(!fold.WaveValid && fold.MotionValid && fold.GainsValid);
  now = 200U;
  TwoBoard_ReadFoldTelemetry(&link, &fold);
  assert(!fold.StatusValid && fold.DiagnosticValid && fold.BusReceived == 0x1234U);
  assert(!fold.HoldGainValid && !fold.ServoRawValid && fold.GainsValid);
  now = 300U;
  assert(!TwoBoard_ReadFrictionTelemetry(&link, &friction) && !friction.Valid);
  now = 600U;
  TwoBoard_ReadFoldTelemetry(&link, &fold);
  assert(!fold.DiagnosticValid && !fold.MotionValid && !fold.GainsValid);
  Receive(&link, 0x101U, (uint8_t[8]){2,0,0,0,0,0,0,0});
  assert(TwoBoard_Online(&link));
  TwoBoard_HeadingTelemetryTypeDef heading;
  assert(!TwoBoard_ReadHeadingTelemetry(&link, &heading));
  now = 610U;
  Receive(&link, 0x103U, (uint8_t[8]){1,255,3,7,0xD2,0x04,0x3C,0xF6});
  assert(TwoBoard_ReadHeadingTelemetry(&link, &heading));
  assert(fabsf(heading.HeadingRad - 1.234f) < 0.001f && fabsf(heading.YawRateRadps + 2.5f) < 0.001f);
  assert(heading.Sequence == 255U && heading.AgeMs == 7U && link.LastRxTick == 600U);
  now = 620U;
  Receive(&link, 0x103U, (uint8_t[8]){1,255,3,0,0,0,0,0});
  assert(link.HeadingTelemetry.RxTickMs == 610U);
  Receive(&link, 0x103U, (uint8_t[8]){1,0,3,0,0,0,0,0});
  assert(link.HeadingSequenceGaps == 0U);
  Receive(&link, 0x103U, (uint8_t[8]){1,2,3,190,0,0,0,0});
  assert(link.HeadingSequenceGaps == 1U);
  now = 629U;
  assert(TwoBoard_ReadHeadingTelemetry(&link, &heading));
  now = 630U;
  assert(!TwoBoard_ReadHeadingTelemetry(&link, &heading));
  now = 700U;
  assert(!TwoBoard_Online(&link));
  Receive(&link, 0x103U, (uint8_t[8]){1,3,3,0,0,0,0,0});
  assert(TwoBoard_ReadHeadingTelemetry(&link, &heading) && !TwoBoard_Online(&link));
  Receive(&link, 0x103U, (uint8_t[8]){1,4,1,0,0,0,0,0});
  assert(!TwoBoard_ReadHeadingTelemetry(&link, &heading));
  Receive(&link, 0x103U, (uint8_t[8]){1,5,3,255,0,0,0,0});
  assert(!TwoBoard_ReadHeadingTelemetry(&link, &heading));
  uint32_t rx = link.HeadingTelemetry.RxTickMs;
  Receive(&link, 0x103U, (uint8_t[8]){2,6,3,0,0,0,0,0});
  assert(link.HeadingTelemetry.RxTickMs == rx && link.HeadingLastSequence == 5U);
  Receive(&link, 0x103U, (uint8_t[8]){1,6,7,0,0,0,0,0});
  assert(link.HeadingLastSequence == 5U);
  now = 1000U;
  Receive(&link, 0x103U, (uint8_t[8]){1,5,3,0,0,0,0,0});
  assert(TwoBoard_ReadHeadingTelemetry(&link, &heading) && heading.RxTickMs == now);

  config.Role = TWO_BOARD_UPPER;
  TwoBoard_HandleTypeDef upper;
  assert(TwoBoard_Attach(&upper, &config) == HAL_OK);
  assert(TwoBoard_SetHeadingTelemetry(&upper, true, true, 1.234f, -2.5f, 7U) == HAL_OK);
  assert(TwoBoard_SetHeadingTelemetry(&link, true, true, 0.0f, 0.0f, 0U) == HAL_ERROR);
  txFree = 1U;
  now = 1005U;
  TwoBoard_Poll(&upper);
  assert(txHeader.StdId == 0x103U && txHeader.DLC == 8U && txData[2] == 3U && txData[3] == 12U);
  assert((int16_t)((uint16_t)txData[4] | ((uint16_t)txData[5] << 8)) == 1234);
  assert((int16_t)((uint16_t)txData[6] | ((uint16_t)txData[7] << 8)) == -2500);
  uint8_t sequence = upper.HeadingSequence;
  now = 1009U;
  TwoBoard_Poll(&upper);
  assert(upper.HeadingSequence == sequence);
  now = 1010U;
  TwoBoard_Poll(&upper);
  assert(upper.HeadingSequence == (uint8_t)(sequence + 1U));
  txFree = 0U;
  now = 1015U;
  TwoBoard_Poll(&upper);
  assert(upper.HeadingSequence == (uint8_t)(sequence + 1U));
  txFree = 1U;
  assert(TwoBoard_SetHeadingTelemetry(&upper, true, true, NAN, INFINITY, 0U) == HAL_OK);
  now = 1020U;
  TwoBoard_Poll(&upper);
  assert(txHeader.StdId == 0x103U && txData[2] == 0U);
  assert(TwoBoard_SetHeadingTelemetry(&upper, true, true, 1000.0f, 100.0f, 255U) == HAL_OK);
  now = 1025U;
  TwoBoard_Poll(&upper);
  assert(txData[3] == 255U);
  assert(abs((int16_t)((uint16_t)txData[4] | ((uint16_t)txData[5] << 8))) <= 3142);
  assert((int16_t)((uint16_t)txData[6] | ((uint16_t)txData[7] << 8)) == 32767);
  puts("Board telemetry: heading encoding/cadence/age/sequence, independent expiry and heartbeat isolation PASS");
  return 0;
}
