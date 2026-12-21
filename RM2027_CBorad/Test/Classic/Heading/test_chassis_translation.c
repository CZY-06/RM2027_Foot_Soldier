/**
  * @file    test_chassis_translation.c
  * @brief   从实际四轮控制入口验证枪口坐标平移、回退和模式门控。
  */
#include "Classic/Chassis_Wheels.h"
#include "Remote_Control/OperatingMode.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

CAN_TypeDef test_can2;
Test_USART_TypeDef test_usart1;
static CAN_HandleTypeDef bus = {.Instance = CAN2};
static uint32_t now = 1000U;
static Lower_ControlTypeDef control = {.Source = CONTROL_RADIO, .Ready = true};
static RemoteControlTest_InputTypeDef input = {.Receiver = {.Online = true, .Protocol = RC_ET08}};

uint32_t HAL_GetTick(void) { return now; }
const Lower_ControlTypeDef *LowerControl_Read(void) { return &control; }
bool LowerMode_Allows(Lower_ModeTypeDef module) { (void)module; return control.Ready && !control.Stop; }
void LowerControl_CancelKey(void) { control.Key = 0U; }
bool LowerControl_TakeWheelTest(void) { return false; }
bool RemoteControlTest_Read(RemoteControlTest_InputTypeDef *out) { *out = input; return input.Receiver.Online; }
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *can, CAN_FilterTypeDef *filter)
{
  assert(can == &bus && filter != NULL);
  return HAL_OK;
}
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *can) { assert(can == &bus); return 3U; }
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *can, const CAN_TxHeaderTypeDef *header,
                                       const uint8_t *data, uint32_t *mailbox)
{
  assert(can == &bus && header->StdId == 0x200U && data != NULL);
  *mailbox = 1U;
  can->Instance->TSR = CAN_TSR_TXOK0;
  return HAL_OK;
}
bool HAL_CAN_IsTxMessagePending(CAN_HandleTypeDef *can, uint32_t mailbox)
{ assert(can == &bus && mailbox == 1U); return false; }
HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef *can, uint32_t mailbox)
{ assert(can == &bus && mailbox == 1U); return HAL_OK; }

static void Tick(void)
{
  now += 10U;
  for (unsigned i = 0U; i < 4U; ++i)
  {
    CAN_RxHeaderTypeDef header = {.StdId = 0x201U + i, .IDE = CAN_ID_STD, .RTR = CAN_RTR_DATA, .DLC = 8U};
    const uint8_t data[8] = {0};
    Classic_ParseFeedback(&header, data);
  }
  Classic_TestPoll();
}

int main(void)
{
  assert(Classic_TestInit(&bus) == HAL_OK);
  for (unsigned i = 0U; i < 6U; ++i) Tick();
  assert(classic_status.RemoteArmed);
  control.Spin = true;
  control.Forward = input.Forward = 0.25f;
  Classic_SetGimbalRelativeHeading(CHASSIS_GIMBAL_HEADING_ENCODER, 1.57079632679f);
  Tick();
  assert(fabsf(classic_status.ForwardMps) < 0.00001f);
  assert(fabsf(classic_status.LeftMps - 0.95f) < 0.00001f);
  assert(classic_status.TranslationHeadingSource == CHASSIS_GIMBAL_HEADING_ENCODER);
  assert(classic_status.YawRadps == 3.0f);
  WheelSpeed_TypeDef wheels;
  const float reduction = 268.0f / 17.0f;
  for (unsigned i = 0U; i < 4U; ++i)
    wheels.Radps[i] = classic_status.TargetRPM[i] * 6.28318530718f / (60.0f * reduction);
  const OmniWheel_InitTypeDef geometry = {.WheelRadiusM = 0.076f, .CentreDistanceM = 0.25f};
  ChassisVelocity_TypeDef feedback;
  assert(OmniWheel_Forward(&geometry, &wheels, &feedback));
  assert(fabsf(feedback.LeftMps - 0.95f) < 0.0001f && fabsf(feedback.YawRadps - 3.0f) < 0.0001f);
  Classic_SetGimbalRelativeHeading(CHASSIS_GIMBAL_HEADING_DUAL_IMU, -1.57079632679f);
  Tick();
  assert(fabsf(classic_status.LeftMps + 0.95f) < 0.00001f);
  assert(classic_status.TranslationHeadingSource == CHASSIS_GIMBAL_HEADING_DUAL_IMU);
  control.Spin = false;
  Tick();
  assert(fabsf(classic_status.ForwardMps - 0.95f) < 0.00001f && classic_status.LeftMps == 0.0f);
  assert(classic_status.TranslationHeadingSource == CHASSIS_GIMBAL_HEADING_NONE);
  control.Spin = true;
  for (unsigned i = 0U; i < 12U; ++i) Tick();
  assert(fabsf(classic_status.ForwardMps - 0.95f) < 0.00001f);
  assert(classic_status.TranslationHeadingSource == CHASSIS_GIMBAL_HEADING_NONE);
  Classic_SetGimbalRelativeHeading(CHASSIS_GIMBAL_HEADING_ENCODER, NAN);
  Tick();
  assert(classic_status.TranslationHeadingSource == CHASSIS_GIMBAL_HEADING_NONE);
  Classic_SetGimbalRelativeHeading(CHASSIS_GIMBAL_HEADING_ENCODER, 1.57079632679f);
  control.Source = CONTROL_KEYBOARD;
  control.Key = 'w';
  Tick();
  assert(classic_status.Source == CLASSIC_KEYBOARD);
  assert(classic_status.TranslationHeadingSource == CHASSIS_GIMBAL_HEADING_NONE);
  assert(fabsf(classic_status.ForwardMps - 0.95f) < 0.00001f && classic_status.LeftMps == 0.0f);
  control.Stop = true;
  control.Ready = false;
  Tick();
  assert(classic_status.ForwardMps == 0.0f && classic_status.LeftMps == 0.0f);
  assert(classic_status.YawRadps == 0.0f && !classic_status.RemoteArmed);
  puts("Chassis entry: rotated requests, wheel targets, reference fallback, freshness, normal mode and stop PASS");
  return 0;
}
