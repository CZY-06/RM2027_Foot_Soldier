/**
  * @file    Pid_Tune_Diagnostics.c
  * @brief   50 ms 周期输出四轮与航向 PID 调参所需字段，仅专用环境编译。
  */
#include "Common/Uart1_Buffer.h"
#include "Pid_Tune_Diagnostics.h"
#include "Board_Config.h"

#if defined(RM2027_HEADING_TUNE) && RM2027_BOARD_ROLE == RM2027_ROLE_LOWER
#include "Classic/Chassis_Wheels.h"
#include "Remote_Control/OperatingMode.h"
#include "Remote_Control_test.h"
#include <stdio.h>

#define TUNE_PERIOD_MS 50U                /*!< 高频遥测周期，ms。 */
#define TUNE_LINE_SIZE 640U               /*!< 单行缓冲区大小。 */

static char line[TUNE_LINE_SIZE];
static uint32_t previous;

void PidTuneDiagnostics_Poll(void)
{
  uint32_t now = HAL_GetTick();
  if (now - previous < TUNE_PERIOD_MS)
  {
    return;
  }
  previous = now;
  RemoteControlTest_InputTypeDef input;
  static Classic_StatusTypeDef status;
  uint32_t irq = __get_PRIMASK();
  __disable_irq();
  (void)RemoteControlTest_Read(&input);
  status = classic_status;
  Lower_ControlTypeDef control = *LowerControl_Read();
  __set_PRIMASK(irq);
  const RC_StateTypeDef rc = input.Receiver;
  int lx = rc.Protocol == RC_ET08 ? rc.Input.ET08.LeftX : rc.Input.DT7.LeftX;
  int ly = rc.Protocol == RC_ET08 ? rc.Input.ET08.LeftY : rc.Input.DT7.LeftY;
  int rx = rc.Protocol == RC_ET08 ? rc.Input.ET08.RightX : rc.Input.DT7.RightX;
  int n = snprintf(line, sizeof(line),
      "TUNE t=%lu LX=%d LY=%d RX=%d src=%u rdy=%u stop=%u br=%u imu=%u fb=%u flt=%lu rec=%lu "
      "hdg=%.4f thdg=%.4f yaw=%.4f tyaw=%.4f cyaw=%.4f int=%.4f "
      "tgt=[%d,%d,%d,%d] rpm=[%d,%d,%d,%d] cmd=[%d,%d,%d,%d] ifb=[%d,%d,%d,%d] "
      "ilim=[%lu,%lu,%lu,%lu] sc=%.3f sat=%u\r\n",
      (unsigned long)now, lx, ly, rx,
      (unsigned)status.Source, (unsigned)control.Ready,
      (unsigned)control.Stop, (unsigned)status.HeadingBranch,
      (unsigned)status.ImuReady, (unsigned)status.ImuFallback,
      (unsigned long)status.HeadingFaults, (unsigned long)status.HeadingRecaptures,
      (double)status.ImuHeadingRad, (double)status.TargetHeadingRad,
      (double)status.YawRateRadps, (double)status.TargetYawRateRadps,
      (double)status.CommandYawRateRadps, (double)status.IntentYawRadps,
      (int)status.TargetRPM[0], (int)status.TargetRPM[1],
      (int)status.TargetRPM[2], (int)status.TargetRPM[3],
      status.Feedback[0].RotorRPM, status.Feedback[1].RotorRPM,
      status.Feedback[2].RotorRPM, status.Feedback[3].RotorRPM,
      status.QueuedCurrent[0], status.QueuedCurrent[1],
      status.QueuedCurrent[2], status.QueuedCurrent[3],
      status.Feedback[0].CurrentRaw, status.Feedback[1].CurrentRaw,
      status.Feedback[2].CurrentRaw, status.Feedback[3].CurrentRaw,
      (unsigned long)status.CurrentLimitHits[0],
      (unsigned long)status.CurrentLimitHits[1],
      (unsigned long)status.CurrentLimitHits[2],
      (unsigned long)status.CurrentLimitHits[3],
      (double)status.TargetScale, (unsigned)status.TargetSaturated);
  if (n > 0 && (size_t)n < sizeof(line))
  {
    (void)Uart1_Buffer_Write((const uint8_t *)line, (uint16_t)n);
  }
}
#else
/* 其他构建使用原串口诊断入口。 */
#endif
