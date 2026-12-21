/**
  * @file    Yaw_Diagnostics.c
  * @brief   独立 Yaw 测试的 UART1 状态报告。
  */
#include "Gimbal/Yaw_Axis.h"
#include "Board_Config.h"
#include "can.h"
#include <stdio.h>

#if RM2027_BOARD_ROLE == RM2027_ROLE_LOWER
/** @brief 向调用者的 UART1 文本缓冲区写入 Yaw 状态行。 */
int Gimbal_YawFormat(char *line, size_t size)
{
  static Gimbal_YawStatusTypeDef status;
  uint32_t irq = __get_PRIMASK();
  __disable_irq();
  status = gimbal_yaw_status;
  __set_PRIMASK(irq);
  return snprintf(line, size,
        "YAW fw=RELATIVE_VELOCITY_1 role=1 txID=0x006 rc=%u selected=%u SB=%u online=%u armed=%u state=%u phase=%u "
        "why=0x%03lX ch5=%u sw=%u rx=%d rate_mrad_s=%d mode=%lu modeRead=%u pmaxRead=%u params=%u pmax=%.3f vmax=%.3f tmax=%.3f "
        "pos_rad=%.3f target_rad=%.3f posRaw=%u velRaw=%u frames=%lu age=%lu "
        "lastCmd=0x%02X enableReq=%lu enableTimeout=%lu pending=%u txOK=%lu txFail=%lu ESR=0x%08lX "
        "world=%u heading_ok=%u world_rad=%.3f world_target=%.3f body_rate=%.3f\r\n",
        (unsigned)status.RemoteOnline,
        (unsigned)status.Selected, (unsigned)status.SBPosition,
        (unsigned)status.Online, (unsigned)status.Armed,
        (unsigned)status.State, (unsigned)status.Phase,
        (unsigned long)status.BlockMask, (unsigned)status.SwitchRaw,
        (unsigned)status.SwitchCombined,
        status.RightX, (int)(status.TargetRadps * 1000.0f),
        (unsigned long)status.MotorMode, (unsigned)status.ModeReceived,
        (unsigned)status.PositionMaxReceived, (unsigned)status.ParametersReady,
        (double)status.PositionMax, (double)status.VelocityMax,
        (double)status.TorqueMax, (double)status.PositionRad,
        (double)status.TargetRad,
        (unsigned)status.PositionRaw, (unsigned)status.VelocityRaw,
        (unsigned long)status.Frames,
        (unsigned long)(HAL_GetTick() - status.LastTick),
        (unsigned)status.LastCommand, (unsigned long)status.EnableRequests,
        (unsigned long)status.EnableTimeouts,
        (unsigned)status.TxPending,
        (unsigned long)status.TxOK, (unsigned long)status.TxFailed,
        (unsigned long)hcan2.Instance->ESR,
        (unsigned)status.WorldHold, (unsigned)status.HeadingValid,
        (double)status.WorldHeadingRad, (double)status.WorldTargetRad,
        (double)status.BodyRateRadps);
}
#endif
