/**
  * @file    Classic_Diagnostics.c
  * @brief   常规底盘固件的 UART1 文本诊断。
  */
#include "Common/Uart1_Buffer.h"
#include "Classic/Chassis_Wheels.h"
#include "Remote_Control_test.h"
#include "Remote_Control/OperatingMode.h"
#include "Gimbal/Yaw_Axis.h"
#include "Board_Config.h"
#include "Board/LowerBoard.h"
#include "Shoot/Transport_Disc.h"
#include "can.h"
#include <stdio.h>

#if RM2027_BOARD_ROLE == RM2027_ROLE_LOWER && !CLASSIC_VOFA_ENABLED
/** @brief 每 500 ms 采样底盘 状态，由诊断任务通过 UART1 输出文本。 */
void ClassicDiagnostics_Poll(void)
{
  static uint32_t previous;
  static char line[2944];

  uint32_t now = HAL_GetTick();
  if (now - previous < 500U) return;
  previous = now;
  static Classic_StatusTypeDef status;
  RemoteControlTest_InputTypeDef input;
  uint32_t irq = __get_PRIMASK();
  __disable_irq();
  bool online = RemoteControlTest_Read(&input);
  status = classic_status;
  Lower_ControlTypeDef control = *LowerControl_Read();
  Lower_ModeTypeDef mode = LowerMode_Get();
  __set_PRIMASK(irq);
  const RC_StateTypeDef rc = input.Receiver;
  int lx = rc.Protocol == RC_ET08 ? rc.Input.ET08.LeftX : rc.Input.DT7.LeftX;
  int ly = rc.Protocol == RC_ET08 ? rc.Input.ET08.LeftY : rc.Input.DT7.LeftY;
  int rx = rc.Protocol == RC_ET08 ? rc.Input.ET08.RightX : rc.Input.DT7.RightX;
  int count = snprintf(line, sizeof(line),
      "%s online=%u good=%lu bad=%lu uartErr=%lu lost=%lu fs=%u "
      "LX=%d LY=%d RX=%d CAN=0x%02X armed=%u src=%u brake=%u vx_mm_s=%d "
      "key=%u rxKey=%u keyWait=%u stop=%u keyRx=%lu keyErr=%lu "
      "age_ms=%lu disarm=%lu why=0x%02X queued=%lu txFail=%lu "
      "txOK=%lu arbLost=%lu busErr=%lu targetRPM=[%d,%d,%d,%d] "
      "cmd=[%d,%d,%d,%d] rpm=[%d,%d,%d,%d] iFb=[%d,%d,%d,%d] "
      "iLim=[%lu,%lu,%lu,%lu] dmaCircular=%u dmaIdle=%lu dmaHalf=%lu dmaFull=%lu "
      "dmaRestart=%lu dmaRetryFail=%lu dmaOverrun=%lu\r\n",
      rc.Protocol == RC_ET08 ? "ET08" : "DT7", (unsigned)online,
      (unsigned long)rc.GoodFrames, (unsigned long)rc.BadFrames,
      (unsigned long)rc.UartErrors, (unsigned long)rc.LostFrames,
      (unsigned)rc.Failsafe, lx, ly, rx, (unsigned)status.OnlineMask,
      (unsigned)status.RemoteArmed, (unsigned)status.Source, (unsigned)status.Braking,
      (int)(status.ForwardMps * 1000.0f),
      (unsigned)status.KeyboardKey, (unsigned)status.KeyboardLastRx,
      (unsigned)status.KeyboardWaitingForRelease, (unsigned)status.Stopping,
      (unsigned long)status.KeyboardRxCount, (unsigned long)status.KeyboardRxErrors,
      (unsigned long)(HAL_GetTick() - rc.LastGoodTick),
      (unsigned long)status.RemoteDisarms, (unsigned)status.LastDisarm,
      (unsigned long)status.TxQueued, (unsigned long)status.TxFailed,
      (unsigned long)status.TxOK, (unsigned long)status.TxArbitrationLost,
      (unsigned long)status.TxBusError,
      (int)status.TargetRPM[0], (int)status.TargetRPM[1],
      (int)status.TargetRPM[2], (int)status.TargetRPM[3],
      status.QueuedCurrent[0], status.QueuedCurrent[1],
      status.QueuedCurrent[2], status.QueuedCurrent[3],
      status.Feedback[0].RotorRPM, status.Feedback[1].RotorRPM,
      status.Feedback[2].RotorRPM, status.Feedback[3].RotorRPM,
      status.Feedback[0].CurrentRaw, status.Feedback[1].CurrentRaw,
      status.Feedback[2].CurrentRaw, status.Feedback[3].CurrentRaw,
      (unsigned long)status.CurrentLimitHits[0],
      (unsigned long)status.CurrentLimitHits[1],
      (unsigned long)status.CurrentLimitHits[2],
      (unsigned long)status.CurrentLimitHits[3], (unsigned)rc.DmaCircular,
      (unsigned long)rc.DmaIdleEvents, (unsigned long)rc.DmaHalfEvents, (unsigned long)rc.DmaFullEvents,
      (unsigned long)rc.DmaRestarts, (unsigned long)rc.DmaRestartFailures, (unsigned long)rc.RxOverruns);
  /* 保留单轮测试结果，避免 500 ms 动作结束后只看到零给定。 */
  if (count > 0 && (unsigned)count < sizeof(line) && status.SingleTest.Count != 0U)
  {
    int extra = snprintf(line + count, sizeof(line) - (unsigned)count,
        "SINGLE count=%lu id=%u given=%d peakRPM=%lu peakIFb=%lu queued=%lu\r\n",
        (unsigned long)status.SingleTest.Count,
        (unsigned)status.SingleTest.MotorID,
        status.SingleTest.GivenCurrent,
        (unsigned long)status.SingleTest.PeakRPM,
        (unsigned long)status.SingleTest.PeakCurrent,
        (unsigned long)status.SingleTest.QueuedFrames);
    if (extra < 0 || (unsigned)extra >= sizeof(line) - (unsigned)count) return;
    count += extra;
  }
  if (count > 0 && (size_t)count < sizeof(line))
  {
    static const char *const names[] = {"ALL", "CHASSIS", "YAW", "DISC"};
    static const char *const sources[] = {"OFF", "RADIO", "KEYBOARD"};
    int n = snprintf(line + count, sizeof(line) - (size_t)count,
                     "LOWER mode=%s source=%s ready=%u A=%u B=%u C=%u D=%u CH5=%u CH6=%u spin=%u raised=%u friction=%u fready=%u feed=%u event=%u\r\n",
                     names[mode], sources[control.Source],
                     (unsigned)control.Ready, input.SA, input.SB, input.SC, input.SD,
                     input.Receiver.Input.ET08.Raw[4], input.Receiver.Input.ET08.Raw[5],
                     (unsigned)control.Spin,
                     (unsigned)control.Raised,
                     (unsigned)control.FrictionRequested,
                     (unsigned)control.FrictionReady,
                     control.FeedCount, control.FeedSequence);
    if (n < 0 || (size_t)n >= sizeof(line) - (size_t)count) return;
    count += n;
    TwoBoard_FrictionTelemetryTypeDef frictionTelemetry;
    if (LowerBoard_ReadFrictionTelemetry(&frictionTelemetry))
    {
      n = snprintf(line + count, sizeof(line) - (size_t)count,
          "FRIC rpm=[%d,%d] cur=[%d,%d] age_ms=%lu\r\n",
          frictionTelemetry.RightRPM, frictionTelemetry.LeftRPM,
          frictionTelemetry.RightCurrent, frictionTelemetry.LeftCurrent,
          (unsigned long)(HAL_GetTick() - frictionTelemetry.LastRxTick));
      if (n < 0 || (size_t)n >= sizeof(line) - (size_t)count) return;
      count += n;
    }
    Disc_StatusTypeDef discStatus;
    Disc_GetStatus(&discStatus);
    n = snprintf(line + count, sizeof(line) - (size_t)count,
        "DISC state=%u pending=%u fault=%u pos=%ld target=%.0f rpm=%d cur=%d cmd=%d seq=%lu end=%u fb_ok=%u\r\n",
        (unsigned)discStatus.State, (unsigned)discStatus.PendingBalls,
        (unsigned)discStatus.Fault, (long)discStatus.PositionCounts,
        (double)discStatus.TargetCounts, discStatus.RotorRPM, discStatus.CurrentRaw,
        discStatus.Command, (unsigned long)discStatus.FeedSequence,
        (unsigned)discStatus.EndReason, (unsigned)discStatus.FeedbackFresh);
    if (n < 0 || (size_t)n >= sizeof(line) - (size_t)count) return;
    count += n;
#if defined(RM2027_GIMBAL_RC_BRIDGE)
    TwoBoard_FoldTelemetryTypeDef fold;
    LowerBoard_ReadFoldTelemetry(&fold);
    n = snprintf(line + count, sizeof(line) - (size_t)count,
        "FOLD status_ok=%u diag_ok=%u phase=%u flags=0x%02X angle=%.3f target=%.3f "
        "velocity=%.3f fault=0x%02X bus_rx=%u last_id=0x%03X esr8=%02X\r\n",
        fold.StatusValid, fold.DiagnosticValid, fold.Phase, fold.Flags, (double)fold.MeasuredRad,
        (double)fold.TargetRad, (double)fold.VelocityRadps, fold.Fault, fold.BusReceived,
        fold.BusLastID, fold.BusEsr);
    if (n < 0 || (size_t)n >= sizeof(line) - (size_t)count) return;
    count += n;
    n = snprintf(line + count, sizeof(line) - (size_t)count,
        "FOLD_OBS motion_ok=%u speed_fb=%.3f torque_fb=%.3f peak_torque=%.3f motor=%u "
        "gains_ok=%u kp=%.2f ki=%.2f kd=%.2f "
        "mit_ok=%u mit_pos=%.3f mit_vel=%.3f mit_torque=%.3f mit_gain_ok=%u mit_kp=%.2f mit_kd=%.3f "
        "raw_ok=%u raw_flags=0x%02X neck_raw=%u pitch_raw=%u pitch_rad=%.3f\r\n",
        (unsigned)fold.MotionValid, (double)fold.ActualSpeedRadps, (double)fold.ActualTorqueNm,
        (double)fold.PeakTorqueNm, fold.MotorState, (unsigned)fold.GainsValid,
        (double)fold.Kp, (double)fold.Ki, (double)fold.Kd, (unsigned)fold.CmdValid,
        (double)fold.CmdPositionRad, (double)fold.CmdVelocityRadps, (double)fold.CmdTorqueNm,
        (unsigned)fold.HoldGainValid, (double)fold.HoldKp, (double)fold.HoldKd,
        (unsigned)fold.ServoRawValid, fold.ServoRawFlags, fold.NeckRaw, fold.PitchRaw, (double)fold.PitchMeasuredRad);
    if (n < 0 || (size_t)n >= sizeof(line) - (size_t)count) return;
    count += n;
#endif
#if defined(RM2027_CHASSIS_HEADING)
    n = snprintf(line + count, sizeof(line) - (size_t)count,
        "HEAD branch=%u imuReady=%u cal=%u fallback=%u accId=0x%02X gyroId=0x%02X devErr=0x%lX "
        "rateHz=%lu dt_us=%lu jitter_us=%lu samples=%lu err=%lu gaps=%lu calRestart=%lu "
        "bias=[%.4f,%.4f,%.4f] gyro=[%.4f,%.4f,%.4f] accel=[%.2f,%.2f,%.2f] "
        "yawRate=%.4f targetRate=%.4f cmdRate=%.4f intentRate=%.4f "
        "heading=%.4f targetHeading=%.4f recapture=%lu fault=%lu scale=%.3f sat=%u\r\n",
        (unsigned)status.HeadingBranch, (unsigned)status.ImuReady,
        (unsigned)status.ImuCalibrated, (unsigned)status.ImuFallback,
        (unsigned)status.ImuAccelId, (unsigned)status.ImuGyroId,
        (unsigned long)status.ImuDeviceErrorMask,
        (unsigned long)status.ImuRateHz, (unsigned long)status.ImuIntervalUs,
        (unsigned long)status.ImuJitterUs, (unsigned long)status.ImuSamples,
        (unsigned long)status.ImuSampleErrors, (unsigned long)status.ImuGaps,
        (unsigned long)status.ImuCalibrationRestarts,
        (double)status.ImuGyroBiasRadps[0], (double)status.ImuGyroBiasRadps[1],
        (double)status.ImuGyroBiasRadps[2],
        (double)status.ImuGyroRadps[0], (double)status.ImuGyroRadps[1],
        (double)status.ImuGyroRadps[2],
        (double)status.ImuAccelMps2[0], (double)status.ImuAccelMps2[1],
        (double)status.ImuAccelMps2[2],
        (double)status.YawRateRadps, (double)status.TargetYawRateRadps,
        (double)status.CommandYawRateRadps, (double)status.IntentYawRadps,
        (double)status.ImuHeadingRad, (double)status.TargetHeadingRad,
        (unsigned long)status.HeadingRecaptures,
        (unsigned long)status.HeadingFaults, (double)status.TargetScale,
        (unsigned)status.TargetSaturated);
    if (n < 0 || (size_t)n >= sizeof(line) - (size_t)count) return;
    count += n;
#endif
#if defined(RM2027_GIMBAL_WORLD)
    n = snprintf(line + count, sizeof(line) - (size_t)count,
        "FRAME source=%u relative_rad=%.4f\r\n",
        (unsigned)status.TranslationHeadingSource, (double)status.GimbalRelativeHeadingRad);
    if (n < 0 || (size_t)n >= sizeof(line) - (size_t)count) return;
    count += n;
    TwoBoard_HeadingTelemetryTypeDef headingTelemetry;
    bool headingValid = LowerBoard_ReadHeadingTelemetry(&headingTelemetry);
    n = snprintf(line + count, sizeof(line) - (size_t)count,
        "ATT valid=%u cal=%u seq=%u sample_age=%u rx_age=%lu heading=%.3f yaw_rate=%.3f\r\n",
        (unsigned)headingValid, (unsigned)headingTelemetry.Calibrated,
        (unsigned)headingTelemetry.Sequence, (unsigned)headingTelemetry.AgeMs,
        (unsigned long)(HAL_GetTick() - headingTelemetry.RxTickMs),
        (double)headingTelemetry.HeadingRad, (double)headingTelemetry.YawRateRadps);
    if (n < 0 || (size_t)n >= sizeof(line) - (size_t)count) return;
    count += n;
#endif
#if defined(RM2027_DISABLE_YAW) && !defined(RM2027_GIMBAL_PREFOLD)
    n = snprintf(line + count, sizeof(line) - (size_t)count, "YAW disabled=1\r\n");
#else
    n = Gimbal_YawFormat(line + count, sizeof(line) - (size_t)count);
#endif
    if (n < 0 || (size_t)n >= sizeof(line) - (size_t)count) return;
    count += n;
  }
  if (count > 0 && (unsigned)count < sizeof(line))
    (void)Uart1_Buffer_Write((const uint8_t *)line, (uint16_t)count);
}
#endif
