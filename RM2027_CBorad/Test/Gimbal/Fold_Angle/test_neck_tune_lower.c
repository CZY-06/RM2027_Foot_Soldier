/** @file test_neck_tune_lower.c
  * @brief 验证下板调参字节流、CAN 发送和 JustFloat 编码。
  */
#include "Neck_Tune.h"
#include "Common/Uart1_Buffer.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

CAN_TypeDef test_can1;
static CAN_HandleTypeDef link = {.Instance = CAN1};
static unsigned available = 1U, canCount;
static uint8_t canFrame[8], uartFrame[160];
static uint16_t uartLength;
static bool acceptUart = true;

uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *bus)
{
  assert(bus == &link);
  return available;
}

HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *bus, const CAN_TxHeaderTypeDef *header,
    const uint8_t *data, uint32_t *mailbox)
{
  assert(bus == &link && header->StdId == NECK_TUNE_ID && header->DLC == 8U && available);
  memcpy(canFrame, data, sizeof(canFrame));
  canCount++;
  *mailbox = 1U;
  return HAL_OK;
}

bool Uart1_Buffer_Write(const uint8_t *data, uint16_t length)
{
  if (!acceptUart) return false;
  assert(length <= sizeof(uartFrame));
  memcpy(uartFrame, data, length);
  uartLength = length;
  return true;
}

static void Keys(const char *text, uint32_t now)
{
  while (*text != '\0') NeckTune_ReadKey((uint8_t)*text++, now);
}

int main(void)
{
  Keys("p+ i- d+", 10U);
  available = 0U;
  NeckTune_ControlPoll(&link, 10U, true);
  assert(canCount == 0U);
  available = 1U;
  NeckTune_ControlPoll(&link, 11U, true);
  assert(canCount == 1U && canFrame[0] == NECK_TUNE_MAGIC);
  assert(canFrame[1] == 0U && canFrame[2] == NECK_TUNE_ADJUST && canFrame[3] == 0U);
  float delta;
  memcpy(&delta, canFrame + 4, sizeof(delta));
  assert(delta == NECK_TUNE_P_STEP);
  NeckTune_ControlPoll(&link, 30U, true);
  assert(canCount == 1U);
  NeckTune_ControlPoll(&link, 31U, true);
  memcpy(&delta, canFrame + 4, sizeof(delta));
  assert(canCount == 2U && canFrame[1] == 1U && canFrame[3] == 1U && delta == -NECK_TUNE_I_STEP);
  NeckTune_Cancel();
  NeckTune_ControlPoll(&link, 51U, true);
  assert(canCount == 2U);

  Keys("d", 60U);
  Keys("+", 560U);
  NeckTune_ControlPoll(&link, 560U, true);
  Keys("p-", 561U);
  NeckTune_ControlPoll(&link, 1061U, true);
  Keys("i+", 1062U);
  NeckTune_ControlPoll(&link, 1062U, false);
  NeckTune_ControlPoll(&link, 1063U, true);
  assert(canCount == 2U);

  TwoBoard_FoldTelemetryTypeDef fold = {
    .WaveValid = true, .MotionValid = true, .GainsValid = true, .WaveTick = 1065U,
    .WaveTargetRad = -2.0f, .WaveMeasuredRad = -1.5f, .WaveVelocityCmdRadps = -0.5f,
    .WaveActualSpeedRadps = -0.25f, .ActualTorqueNm = -1.0f, .Kp = 1.5f, .Ki = 0.3f, .Kd = 0.01f
  };
  Keys("?", 1064U);
  assert(!NeckTune_Report(1065U, &fold));
  assert(uartLength > 7U && memcmp(uartFrame, "NECKPID", 7U) == 0);
  Keys("v?", 1065U);
  assert(NeckTune_WaveActive());
  acceptUart = false;
  assert(NeckTune_Report(1065U, &fold));
  acceptUart = true;
  uartLength = 0U;
  assert(NeckTune_Report(1070U, &fold) && uartLength == 40U);
  float samples[9];
  memcpy(samples, uartFrame, sizeof(samples));
  assert(fabsf(samples[2] + 28.64789f) < 0.001f);
  assert(samples[3] == -0.5f && samples[4] == -0.25f && samples[5] == -1.0f && samples[8] == 0.01f);
  const uint8_t tail[4] = {0,0,0x80,0x7F};
  assert(memcmp(uartFrame + 36, tail, sizeof(tail)) == 0);
  uartLength = 0U;
  assert(NeckTune_Report(1075U, &fold) && uartLength == 0U);
  Keys("V", 1076U);
  assert(!NeckTune_WaveActive() && !NeckTune_Report(1080U, &fold) && uartLength == 0U);
  puts("Neck tuning UART/CAN: queue, timeout, link loss, JustFloat and text isolation PASS");
  return 0;
}
