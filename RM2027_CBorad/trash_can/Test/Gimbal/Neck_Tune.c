/**
  * @file    Neck_Tune.c
  * @brief   独立下板调参解析与有界提交，诊断任务唯一负责 UART1 输出。
  */
#include "Neck_Tune.h"
#include "Common/Uart1_Buffer.h"
#include <stdio.h>
#include <string.h>

#define NECK_TUNE_QUEUE_SIZE 8U             /*!< 可缓存的调参请求数量。 */
#define NECK_TUNE_KEY_TIMEOUT_MS 500U        /*!< 前缀或待发调参请求的有效期，ms。 */
#define NECK_TUNE_SEND_MS 20U                /*!< 两次成功调参提交的最短间隔，ms。 */
#define NECK_TUNE_DEG_PER_RAD 57.295779513f  /*!< rad 转 deg。 */

typedef struct
{
  uint32_t Tick;                            /*!< 请求形成时刻，ms。 */
  uint8_t Gain;                             /*!< 0 为 P，1 为 I，2 为 D。 */
  float Delta;                              /*!< 带方向的单次步进。 */
} NeckTune_Request;

static NeckTune_Request requests[NECK_TUNE_QUEUE_SIZE];
static uint8_t queueHead, queueLength, prefix, sequence;
static uint32_t prefixTick, sentTick;
static bool sent;
static volatile bool waveActive, reportRequested;
static uint32_t waveTick, lastWaveSample;
static bool waveSampleSent;
static uint32_t discardedRequests;

/** @brief 控制任务解析单字节，完整的增减命令进入有界队列。 */
void NeckTune_ReadKey(uint8_t key, uint32_t now)
{
  if (now - prefixTick >= NECK_TUNE_KEY_TIMEOUT_MS) prefix = 0U;
  if (key == 'p' || key == 'P') prefix = 1U;
  else if (key == 'i' || key == 'I') prefix = 2U;
  else if (key == 'd' || key == 'D') prefix = 3U;
  else if (key == 'v' || key == 'V')
  {
    waveActive = !waveActive;
    prefix = 0U;
    return;
  }
  else if (key == '?')
  {
    reportRequested = !waveActive;
    prefix = 0U;
    return;
  }
  else if ((key == '+' || key == '-') && prefix != 0U)
  {
    static const float steps[] = {NECK_TUNE_P_STEP, NECK_TUNE_I_STEP, NECK_TUNE_D_STEP};
    if (queueLength < NECK_TUNE_QUEUE_SIZE)
    {
      uint8_t index = (uint8_t)((queueHead + queueLength) % NECK_TUNE_QUEUE_SIZE);
      float step = steps[prefix - 1U];
      requests[index] = (NeckTune_Request){.Tick = now, .Gain = prefix - 1U,
          .Delta = key == '+' ? step : -step};
      queueLength++;
    }
    else
    {
      discardedRequests++;
    }
    prefix = 0U;
    return;
  }
  else if (key == ' ' || key == '\r' || key == '\n') return;
  else prefix = 0U;
  prefixTick = now;
}

/** @brief 急停、串口错误或遥测失联时撤销尚未上总线的调参。 */
void NeckTune_Cancel(void)
{
  discardedRequests += queueLength;
  prefix = 0U;
  queueLength = 0U;
}

static void PopRequest(void)
{
  queueHead = (uint8_t)((queueHead + 1U) % NECK_TUNE_QUEUE_SIZE);
  queueLength--;
}

/** @brief 控制任务每轮执行，动作心跳先于调参，由原折叠测试入口发送。 */
void NeckTune_ControlPoll(CAN_HandleTypeDef *bus, uint32_t now, bool online)
{
  if (!online)
  {
    NeckTune_Cancel();
    return;
  }
  while (queueLength != 0U && now - requests[queueHead].Tick >= NECK_TUNE_KEY_TIMEOUT_MS)
  {
    discardedRequests++;
    PopRequest();
  }
  if (queueLength == 0U || (sent && now - sentTick < NECK_TUNE_SEND_MS) ||
      HAL_CAN_GetTxMailboxesFreeLevel(bus) == 0U) return;

  const NeckTune_Request *request = &requests[queueHead];
  uint8_t data[8] = {NECK_TUNE_MAGIC, sequence, NECK_TUNE_ADJUST, request->Gain};
  memcpy(data + 4, &request->Delta, sizeof(request->Delta));
  CAN_TxHeaderTypeDef header = {
    .StdId = NECK_TUNE_ID, .IDE = CAN_ID_STD, .RTR = CAN_RTR_DATA, .DLC = 8U
  };
  uint32_t mailbox;
  if (HAL_CAN_AddTxMessage(bus, &header, data, &mailbox) == HAL_OK)
  {
    sequence++;
    sent = true;
    sentTick = now;
    PopRequest();
  }
}

bool NeckTune_WaveActive(void)
{
  return waveActive;
}

/** @brief DiagnosticsTask 写文本或新鲜的 JustFloat 样本，返回当前是否占用文本输出。 */
bool NeckTune_Report(uint32_t now, const TwoBoard_FoldTelemetryTypeDef *fold)
{
  if (waveActive)
  {
    if (now - waveTick < NECK_TUNE_WAVE_MS || !fold->WaveValid ||
        (waveSampleSent && fold->WaveTick == lastWaveSample)) return true;

    float targetDeg = fold->WaveTargetRad * NECK_TUNE_DEG_PER_RAD;
    float measuredDeg = fold->WaveMeasuredRad * NECK_TUNE_DEG_PER_RAD;
    float channels[9] = {
      targetDeg, measuredDeg, targetDeg - measuredDeg, fold->WaveVelocityCmdRadps,
      fold->WaveActualSpeedRadps, fold->MotionValid ? fold->ActualTorqueNm : 0.0f,
      fold->GainsValid ? fold->Kp : 0.0f, fold->GainsValid ? fold->Ki : 0.0f,
      fold->GainsValid ? fold->Kd : 0.0f
    };
    static const uint8_t tail[] = {0x00U, 0x00U, 0x80U, 0x7FU};
    uint8_t data[sizeof(channels) + sizeof(tail)];
    memcpy(data, channels, sizeof(channels));
    memcpy(data + sizeof(channels), tail, sizeof(tail));
    if (Uart1_Buffer_Write(data, sizeof(data)))
    {
      lastWaveSample = fold->WaveTick;
      waveSampleSent = true;
    }
    waveTick = now;
    return true;
  }
  waveSampleSent = false;

  uint32_t irq = __get_PRIMASK();
  __disable_irq();
  bool report = reportRequested;
  uint32_t discarded = discardedRequests;
  reportRequested = false;
  __set_PRIMASK(irq);
  if (report)
  {
    char text[128];
    int length = snprintf(text, sizeof(text),
        "NECKPID gains_ok=%u kp=%.2f ki=%.2f kd=%.2f dropped=%lu\r\n",
        (unsigned)fold->GainsValid, (double)fold->Kp, (double)fold->Ki, (double)fold->Kd,
        (unsigned long)discarded);
    if (length > 0 && (size_t)length < sizeof(text))
      (void)Uart1_Buffer_Write((const uint8_t *)text, (uint16_t)length);
  }
  return false;
}
