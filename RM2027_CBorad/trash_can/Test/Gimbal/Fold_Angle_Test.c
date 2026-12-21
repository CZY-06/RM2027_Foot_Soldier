/**
  * @file    Fold_Angle_Test.c
  * @brief   下板折叠专项测试，处理 UART1 命令与 CAN1 状态回传。
  */
#include "Common/Uart1_Buffer.h"
#include "Fold_Angle_Test.h"
#include "Two_Board.h"
#if defined(RM2027_NECK_TUNE)
#include "Neck_Tune.h"
#endif
#include <stdbool.h>
#include <stdio.h>

#define FOLD_COMMAND_ID 0x112U            /*!< CAN1 命令帧 ID，下板向上板请求停止、折叠或升起。 */
#define FOLD_RX_BUDGET 64U               /*!< 下板每个控制周期最多消费的 UART1 操作事件数。 */

enum { FOLD_STOP = NECK_PITCH_STOP, FOLD_CLOSED = NECK_PITCH_FOLD, FOLD_RAISED = NECK_PITCH_RAISE };
static CAN_HandleTypeDef *linkCAN;
static uint32_t lastSendTick;
static uint8_t action;
#if defined(RM2027_NECK_TUNE)
static bool stopLatched;
#endif

void FoldAngle_StructInit(FoldAngle_InitTypeDef *config)
{
  NeckPitch_StructInit(config);
}

static uint8_t sequence;
static uint32_t reportTick;
static TwoBoard_FoldTelemetryTypeDef telemetry;

/**
  * @brief  初始化下板测试，默认停止，配置板间 CAN1。
  * @param  link 两板连接的 CAN1。
  * @param  motorBus 保留给兼容调用，当前下板不使用。
  * @param  serial 下板用于操作和状态输出的 UART1。
  * @param  config 保留给兼容调用，上板独自维护参考角度。
  * @retval HAL_OK 初始化完成；其他值表示参数或外设配置失败。
  */
HAL_StatusTypeDef FoldAngle_Init(CAN_HandleTypeDef *link, CAN_HandleTypeDef *motorBus,
                                 UART_HandleTypeDef *serial,
                                 const FoldAngle_InitTypeDef *config)
{
  if (linkCAN != NULL || link == NULL || link->Instance != CAN1 || serial == NULL) return HAL_ERROR;
  (void)motorBus;
  (void)config;
  uint32_t rxID = TWO_BOARD_FOLD_STATUS_ID;
  CAN_FilterTypeDef linkFilter = {0};
  linkFilter.FilterBank = 0U;
  linkFilter.SlaveStartFilterBank = 14U;
  linkFilter.FilterMode = CAN_FILTERMODE_IDLIST;
  linkFilter.FilterScale = CAN_FILTERSCALE_16BIT;
  linkFilter.FilterFIFOAssignment = CAN_FILTER_FIFO1;
  linkFilter.FilterActivation = ENABLE;
  linkFilter.FilterIdHigh = linkFilter.FilterIdLow = rxID << 5;
  linkFilter.FilterMaskIdHigh = linkFilter.FilterMaskIdLow = rxID << 5;
  linkFilter.FilterIdLow = TWO_BOARD_FOLD_DIAG_ID << 5;
  linkFilter.FilterMaskIdHigh = TWO_BOARD_FOLD_MOTION_ID << 5;
  linkFilter.FilterMaskIdLow = TWO_BOARD_FOLD_CMD_ID << 5;
  if (HAL_CAN_ConfigFilter(link, &linkFilter) != HAL_OK) return HAL_ERROR;
  linkFilter.FilterBank = 2U;
  linkFilter.FilterIdHigh = TWO_BOARD_FOLD_GAINS_ID << 5;
  linkFilter.FilterIdLow = TWO_BOARD_FOLD_WAVE_ID << 5;
  linkFilter.FilterMaskIdHigh = TWO_BOARD_FOLD_HOLD_GAIN_ID << 5;
  linkFilter.FilterMaskIdLow = TWO_BOARD_FOLD_SERVO_RAW_ID << 5;
  if (HAL_CAN_ConfigFilter(link, &linkFilter) != HAL_OK || HAL_CAN_Start(link) != HAL_OK) return HAL_ERROR;
  linkCAN = link;
  return HAL_OK;
}

/** @brief 下板读取串口操作并回传上板状态。 */
void FoldAngle_ControlPoll(void)
{
  if (linkCAN == NULL) return;
  uint32_t now = HAL_GetTick();
  for (unsigned count = 0U; count < FOLD_RX_BUDGET; count++)
  {
    uint8_t key;
    bool error;
    if (!Uart1_Buffer_ReadByte(&key, &error)) break;
    if (error || key == 'x' || key == '!')
    {
      action = FOLD_STOP;
#if defined(RM2027_NECK_TUNE)
      stopLatched = error || key == '!';
      NeckTune_Cancel();
#endif
      break;
    }
#if defined(RM2027_NECK_TUNE)
    if (stopLatched && (key == 'f' || key == 'u')) continue;
#endif
    if (key == 'f') action = FOLD_CLOSED;
    else if (key == 'u') action = FOLD_RAISED;
#if defined(RM2027_NECK_TUNE)
    else NeckTune_ReadKey(key, now);
#endif
  }
  for (unsigned i = 0U; i < 3U && HAL_CAN_GetRxFifoFillLevel(linkCAN, CAN_RX_FIFO1); i++)
  {
    CAN_RxHeaderTypeDef header;
    uint8_t data[8];
    if (HAL_CAN_GetRxMessage(linkCAN, CAN_RX_FIFO1, &header, data) != HAL_OK) break;
    (void)TwoBoard_ParseFoldTelemetry(&telemetry, &header, data);
  }
  now = HAL_GetTick();
  TwoBoard_ExpireFoldTelemetry(&telemetry, now);
  if (!telemetry.StatusValid) action = FOLD_STOP;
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
#if defined(RM2027_NECK_TUNE)
  NeckTune_ControlPoll(linkCAN, now, telemetry.StatusValid && !stopLatched);
#endif
}

/** @brief 下板诊断任务读取折叠链路快照。 */
void FoldAngle_Report(void)
{
  if (linkCAN == NULL) return;
  uint32_t irq = __get_PRIMASK();
  __disable_irq();
  TwoBoard_FoldTelemetryTypeDef fold = telemetry;
  uint8_t reportAction = action;
  uint32_t now = HAL_GetTick();
  __set_PRIMASK(irq);
  TwoBoard_ExpireFoldTelemetry(&fold, now);
#if defined(RM2027_NECK_TUNE)
  if (NeckTune_Report(now, &fold)) return;
#endif
  if (now - reportTick < 200U) return;
  reportTick = now;
  static char line[640];
  int count = snprintf(line, sizeof(line),
      "FOLD_CTL link=%u action=%u phase=%u flags=0x%02X recover=%u timeout_ok=%u angle=%.3f target=%.3f velocity=%.3f "
      "bus_rx=%u last_id=0x%03X d0=%02X d1=%02X esr8=%02X fault=0x%02X motion=%u motor=%u "
      "speed_fb=%.3f torque_fb=%.3f peak_torque=%.3f gains_ok=%u kp=%.2f ki=%.2f kd=%.2f "
      "mit_ok=%u mit_gain_ok=%u mit_kp=%.2f mit_kd=%.3f raw_ok=%u raw_flags=0x%02X neck_raw=%u pitch_raw=%u pitch_rad=%.3f\r\n",
      (unsigned)fold.StatusValid, reportAction, fold.Phase, fold.Flags,
      (unsigned)((fold.Flags & 16U) != 0U), (unsigned)((fold.Flags & 32U) != 0U),
      (double)fold.MeasuredRad, (double)fold.TargetRad, (double)fold.VelocityRadps,
      fold.BusReceived, fold.BusLastID, fold.BusLastData0, fold.BusLastData1, fold.BusEsr, fold.Fault,
      (unsigned)fold.MotionValid, fold.MotorState, (double)fold.ActualSpeedRadps,
      (double)fold.ActualTorqueNm, (double)fold.PeakTorqueNm,
      (unsigned)fold.GainsValid, (double)fold.Kp, (double)fold.Ki, (double)fold.Kd,
      (unsigned)fold.CmdValid, (unsigned)fold.HoldGainValid, (double)fold.HoldKp, (double)fold.HoldKd,
      (unsigned)fold.ServoRawValid, fold.ServoRawFlags, fold.NeckRaw, fold.PitchRaw, (double)fold.PitchMeasuredRad);
  if (count > 0 && (unsigned)count < sizeof(line))
    (void)Uart1_Buffer_Write((const uint8_t *)line, (uint16_t)count);
}

/** @brief 保留原单线程测试入口。 */
void FoldAngle_Poll(void)
{
  FoldAngle_ControlPoll();
  FoldAngle_Report();
}
