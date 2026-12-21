/**
  * @file    Upper_Transport.c
  * @brief   在折叠上板应用中并入摩擦轮请求、真实状态回传和观测帧。
  */
#include "Upper_Transport.h"
#include "Board_Config.h"
#if RM2027_BOARD_ROLE == RM2027_ROLE_UPPER && defined(RM2027_UPPER_TRANSPORT)
#include "Two_Board.h"
#include "Gimbal/Neck_Pitch_Control.h"
#include "Shoot/Friction_Wheels.h"
#if defined(RM2027_GIMBAL_WORLD)
#include "Gimbal/Gimbal_Attitude.h"
#include "spi.h"
#endif

#define UPPER_TRANSPORT_REPORT_MS 100U /*!< 摩擦轮遥测周期，ms。 */

static TwoBoard_HandleTypeDef transportLink;
static uint32_t telemetryTick, frictionSlotTick;
static TwoBoard_CommandTypeDef command;
static bool commandOnline;

static bool FrictionAllowed(bool raised)
{
  return commandOnline && command.Enabled && command.Source == 1U &&
      command.FrictionEnabled && command.Fold == TWO_BOARD_FOLD_UP && raised;
}
#if defined(RM2027_GIMBAL_WORLD)
static GimbalAttitude_HandleTypeDef upperAttitude;
#endif

HAL_StatusTypeDef UpperTransport_Init(CAN_HandleTypeDef *link, CAN_HandleTypeDef *motorBus)
{
  if (link == NULL || motorBus == NULL || link->Instance != CAN1 || motorBus->Instance != CAN2)
  {
    return HAL_ERROR;
  }
  if (!Friction_Init(motorBus) || Friction_ConfigureFilter(motorBus) != HAL_OK)
  {
    return HAL_ERROR;
  }
  TwoBoard_InitTypeDef config;
  TwoBoard_StructInit(&config);
  config.CAN = link;
  config.Role = TWO_BOARD_UPPER;
  telemetryTick = HAL_GetTick();
  frictionSlotTick = telemetryTick - FRICTION_SEND_PERIOD_MS;
  HAL_StatusTypeDef result = TwoBoard_Attach(&transportLink, &config);
#if defined(RM2027_GIMBAL_WORLD)
  if (result == HAL_OK)
  {
    Imu_Heading_InitTypeDef imuConfig;
    Imu_Heading_StructInit(&imuConfig);
    imuConfig.Spi = &hspi1;
    (void)GimbalAttitude_Init(&upperAttitude, &transportLink, &imuConfig);
  }
#endif
  return result;
}

bool UpperTransport_Receive(const CAN_RxHeaderTypeDef *header, const uint8_t data[8])
{
  return TwoBoard_ReceiveFrame(&transportLink, header, data);
}

/** @brief CAN1 命令分发后、执行模块轮询前提交本周期有效的俯仰杆量。 */
void UpperTransport_PreparePitch(void)
{
  commandOnline = TwoBoard_ReadCommand(&transportLink, &command);
  bool allowed = commandOnline && command.Enabled && command.PitchEnabled &&
      command.Fold == TWO_BOARD_FOLD_UP && NeckPitch_UpperRaised();
  NeckPitch_SetPitchIntent(allowed, allowed ? command.PitchPermille : 0);
}

/** @brief 给到期的摩擦轮报文留出一次 CAN2 提交机会，忙时保留双轴后续时隙。 */
bool UpperTransport_ReserveFrictionSlot(uint32_t now)
{
  if (now - frictionSlotTick < FRICTION_SEND_PERIOD_MS ||
      !Friction_SendDue(now, FrictionAllowed(NeckPitch_UpperRaised()))) return false;
  frictionSlotTick = now;
  return true;
}

static void SendTelemetry(uint32_t now)
{
  if ((uint32_t)(now - telemetryTick) < UPPER_TRANSPORT_REPORT_MS ||
      HAL_CAN_GetTxMailboxesFreeLevel(transportLink.Init.CAN) == 0U)
  {
    return;
  }
  const Friction_WheelState *right = Friction_GetWheel(FRICTION_WHEEL_RIGHT);
  const Friction_WheelState *left = Friction_GetWheel(FRICTION_WHEEL_LEFT);
  int16_t values[4] = {0, 0, 0, 0};
  uint32_t irq = __get_PRIMASK();
  __disable_irq();
  if (right != NULL)
  {
    values[0] = right->RawRPM;
    values[2] = right->CurrentRaw;
  }
  if (left != NULL)
  {
    values[1] = left->RawRPM;
    values[3] = left->CurrentRaw;
  }
  __set_PRIMASK(irq);
  uint8_t data[8] = {0};
  for (unsigned i = 0U; i < 4U; ++i)
  {
    data[2U * i] = (uint8_t)((uint16_t)values[i] & 0xFFU);
    data[2U * i + 1U] = (uint8_t)((uint16_t)values[i] >> 8);
  }
  CAN_TxHeaderTypeDef header = {
    .StdId = TWO_BOARD_FRICTION_TELEMETRY_ID,
    .IDE = CAN_ID_STD,
    .RTR = CAN_RTR_DATA,
    .DLC = 8U
  };
  uint32_t mailbox;
  if (HAL_CAN_AddTxMessage(transportLink.Init.CAN, &header, data, &mailbox) == HAL_OK)
  {
    telemetryTick = now;
  }
}

void UpperTransport_Poll(void)
{
  if (transportLink.Init.CAN == NULL)
  {
    return;
  }
  uint32_t now = HAL_GetTick();
  bool raised = NeckPitch_UpperRaised();
  bool frictionEnable = FrictionAllowed(raised);
  Friction_Poll(now, frictionEnable);
  TwoBoard_StatusTypeDef status = {
    .Raised = raised,
    .FrictionReady = frictionEnable && raised && Friction_IsReady(),
    .MotorMask = 0U
  };
  uint8_t mask = NeckPitch_FeedbackMask() & 3U;
  uint8_t frictionMask = Friction_FeedbackMask();
  if ((frictionMask & 1U) != 0U) mask |= 4U;
  if ((frictionMask & 2U) != 0U) mask |= 8U;
  status.MotorMask = mask;
  (void)TwoBoard_SetStatus(&transportLink, &status);
#if defined(RM2027_GIMBAL_WORLD)
  GimbalAttitude_Poll(&upperAttitude);
#endif
  TwoBoard_Poll(&transportLink);
  SendTelemetry(now);
}
#endif
