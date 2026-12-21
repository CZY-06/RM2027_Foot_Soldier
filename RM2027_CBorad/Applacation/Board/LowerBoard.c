/**
  * @file    LowerBoard.c
  * @brief   下板 CAN2 资源、运行模式与应用轮询入口。
  */
#include "LowerBoard.h"
#include "Board_Config.h"
#if RM2027_BOARD_ROLE == RM2027_ROLE_LOWER
#include "Classic/Classic_App.h"
#include "Gimbal/Gimbal_App.h"
#include "Shoot/Shoot_App.h"
#include "Classic/Chassis_Wheels.h"
#include "Gimbal/Yaw_Axis.h"
#include "Shoot/Transport_Disc.h"
#include "Remote_Control/OperatingMode.h"
#include "usart.h"
#include "can.h"
#include "Two_Board.h"
#include <math.h>
#if defined(RM2027_GIMBAL_RC_BRIDGE)
#include "Gimbal/Gimbal_RC_Bridge.h"
#endif
#if defined(RM2027_SHOOT_TEST)
#include "Shoot_Lower.h"
#endif

static CAN_HandleTypeDef *bus;
static TwoBoard_HandleTypeDef lowerLink;

/** @brief 三个模块先绑定句柄并配置各自的过滤器，最后统一启动 CAN2。 */
HAL_StatusTypeDef LowerBoard_Init(CAN_HandleTypeDef *can)
{
#if defined(RM2027_SHOOT_TEST)
  if (bus != NULL || can == NULL || ShootApp_Init(can) != HAL_OK)
#else
  if (bus != NULL || can == NULL || ClassicApp_Init(can) != HAL_OK ||
#if !defined(RM2027_DISABLE_YAW) || defined(RM2027_GIMBAL_PREFOLD)
      GimbalApp_Init(can, &huart1) != HAL_OK ||
#endif
      ShootApp_Init(can) != HAL_OK)
#endif
  {
    return HAL_ERROR;
  }
  bus = can;
  if (HAL_CAN_Start(can) != HAL_OK ||
      HAL_CAN_ActivateNotification(can, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
  {
    (void)HAL_CAN_Stop(can);
    bus = NULL;
    return HAL_ERROR;
  }
  TwoBoard_InitTypeDef config;
  TwoBoard_StructInit(&config);
  config.CAN = &hcan1;
  config.Role = TWO_BOARD_LOWER;
  HAL_StatusTypeDef result = TwoBoard_Init(&lowerLink, &config);
#if defined(RM2027_GIMBAL_RC_BRIDGE)
  if (result == HAL_OK) GimbalRcBridge_Init(&hcan1);
#endif
  return result;
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *can)
{
  CAN_RxHeaderTypeDef header;
  uint8_t data[8];
  while (can == bus && HAL_CAN_GetRxFifoFillLevel(can, CAN_RX_FIFO0) != 0U)
  {
    if (HAL_CAN_GetRxMessage(can, CAN_RX_FIFO0, &header, data) != HAL_OK) break;
    if (header.IDE != CAN_ID_STD || header.RTR != CAN_RTR_DATA || header.DLC != 8U) continue;
    Disc_ParseFeedback(&header, data);
#if defined(RM2027_SHOOT_TEST)
    ShootTest_ParseFeedback(&header, data);
#endif
#if !defined(RM2027_SHOOT_TEST)
    Classic_ParseFeedback(&header, data);
#if !defined(RM2027_DISABLE_YAW) || defined(RM2027_GIMBAL_PREFOLD)
    Gimbal_YawParseFeedback(can, &header, data);
#endif
#endif
  }
}

/** @brief 读取上板摩擦轮遥测，过期时返回 false。 */
bool LowerBoard_ReadFrictionTelemetry(TwoBoard_FrictionTelemetryTypeDef *telemetry)
{
  uint32_t irq = __get_PRIMASK();
  __disable_irq();
  bool valid = TwoBoard_ReadFrictionTelemetry(&lowerLink, telemetry);
  __set_PRIMASK(irq);
  return valid;
}

/** @brief 向下板串口诊断提供最近的颈部状态，过期标志由 CAN1 模块给出。 */
void LowerBoard_ReadFoldTelemetry(TwoBoard_FoldTelemetryTypeDef *out)
{
  uint32_t irq = __get_PRIMASK();
  __disable_irq();
  TwoBoard_ReadFoldTelemetry(&lowerLink, out);
  __set_PRIMASK(irq);
}

/** @brief 下板诊断读取独立有效期的上板航向快照。 */
bool LowerBoard_ReadHeadingTelemetry(TwoBoard_HeadingTelemetryTypeDef *out)
{
  uint32_t irq = __get_PRIMASK();
  __disable_irq();
  bool valid = TwoBoard_ReadHeadingTelemetry(&lowerLink, out);
  __set_PRIMASK(irq);
  return valid;
}

void LowerBoard_Poll(void)
{
  RemoteControlTest_InputTypeDef input;
  RemoteControlTest_Poll();
  (void)RemoteControlTest_Read(&input);
  TwoBoard_StatusTypeDef status;
  bool peerOnline = TwoBoard_ReadStatus(&lowerLink, &status);
  LowerControl_SetUpperState(peerOnline, status.Raised, status.FrictionReady);
  LowerMode_Poll(&input);
  const Lower_ControlTypeDef *control = LowerControl_Read();
#if defined(RM2027_GIMBAL_RC_BRIDGE)
  GimbalRcBridge_Poll(control);
#endif
  bool enabled = control->Ready && !control->Stop;
  TwoBoard_CommandTypeDef command = {
    .Enabled = enabled,
    .PitchEnabled = enabled && control->Raised && control->RaiseRequested && LowerMode_Allows(LOWER_YAW),
    .PitchPermille = (int16_t)(control->Pitch * 1000.0f),
    .Fold = control->RaiseRequested ? TWO_BOARD_FOLD_UP : TWO_BOARD_FOLD_DOWN,
    .FrictionEnabled = control->FrictionRequested,
    .FeedCount = control->FeedCount,
    .Source = control->Source
  };
  (void)TwoBoard_SetCommand(&lowerLink, &command);
  TwoBoard_Poll(&lowerLink);
#if !defined(RM2027_SHOOT_TEST)
#if defined(RM2027_GIMBAL_TRANSLATION)
  TwoBoard_HeadingTelemetryTypeDef headingForTranslation;
  bool imuRelativeValid = TwoBoard_ReadHeadingTelemetry(&lowerLink, &headingForTranslation) &&
      classic_status.ImuReady && classic_status.ImuCalibrated;
  float imuRelativeRad = imuRelativeValid ? remainderf(headingForTranslation.HeadingRad -
      remainderf(classic_status.ImuHeadingRad, 6.28318530718f), 6.28318530718f) : 0.0f;
  float encoderRad = 0.0f, relativeRad;
  bool encoderValid = Gimbal_YawRelativeForwardAngle(&encoderRad);
  Chassis_GimbalHeadingSource translationSource = Chassis_SelectGimbalHeading(
      encoderValid, encoderRad, imuRelativeValid, imuRelativeRad, &relativeRad);
  Classic_SetGimbalRelativeHeading(translationSource, relativeRad);
#endif
  ClassicApp_Poll();
#if defined(RM2027_GIMBAL_WORLD)
  TwoBoard_HeadingTelemetryTypeDef heading;
  bool headingValid = TwoBoard_ReadHeadingTelemetry(&lowerLink, &heading);
  Gimbal_YawSetExternalHeading(headingValid && classic_status.ImuReady && classic_status.ImuCalibrated,
      heading.HeadingRad, heading.YawRateRadps, classic_status.YawRateRadps);
#endif
#if !defined(RM2027_DISABLE_YAW) || defined(RM2027_GIMBAL_PREFOLD)
  GimbalApp_Poll(!LowerMode_Allows(LOWER_YAW));
#endif
#endif
  ShootApp_Poll();
}

/** @brief 由诊断任务输出状态，控制入口只负责执行。 */
void LowerBoard_Report(void)
{
#if defined(RM2027_SHOOT_TEST)
  ShootTest_Report();
#else
  ClassicApp_Report();
#endif
}
#endif
