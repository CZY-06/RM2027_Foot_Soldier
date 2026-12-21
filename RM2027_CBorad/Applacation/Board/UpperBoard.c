/**
  * @file    UpperBoard.c
  * @brief   上板通信入口，电机执行待各机构实车验证后接入。
  */
#include "Common/Uart1_Buffer.h"
#include "UpperBoard.h"
#include "Board_Config.h"
#if RM2027_BOARD_ROLE == RM2027_ROLE_UPPER
#include "Two_Board.h"
#include <stdio.h>

static TwoBoard_HandleTypeDef upperLink;
static TwoBoard_CommandTypeDef upperCommand;

/** @brief 初始化上板的 CAN1 接收与心跳。 */
HAL_StatusTypeDef UpperBoard_Init(CAN_HandleTypeDef *can)
{
  TwoBoard_InitTypeDef config;
  TwoBoard_StructInit(&config);
  config.CAN = can;
  config.Role = TWO_BOARD_UPPER;
  return TwoBoard_Init(&upperLink, &config);
}

/** @brief 控制任务轮询 CAN1 并更新下板意图。 */
void UpperBoard_Poll(void)
{
  TwoBoard_Poll(&upperLink);
  (void)TwoBoard_ReadCommand(&upperLink, &upperCommand);
}

/** @brief 低优先级任务输出上板通信快照。 */
void UpperBoard_Report(void)
{
#if !defined(RM2027_FOLD_OBSERVE_TEST) && !defined(RM2027_SHOOT_TEST)
  static char line[192];
  static uint32_t lastReport;
  uint32_t irq = __get_PRIMASK();
  __disable_irq();
  TwoBoard_CommandTypeDef command = upperCommand;
  bool online = TwoBoard_Online(&upperLink);
  uint32_t received = upperLink.ReceivedFrames, queued = upperLink.QueuedFrames;
  __set_PRIMASK(irq);

  uint32_t now = HAL_GetTick();
  if (now - lastReport < 500U) return;
  lastReport = now;
  int count = snprintf(line, sizeof(line),
      "UPPER link=%u rx=%lu tx=%lu enabled=%u source=%u pitch=%d fold=%u friction=%u\r\n",
      (unsigned)online, (unsigned long)received,
      (unsigned long)queued, (unsigned)command.Enabled,
      command.Source, command.PitchPermille, (unsigned)command.Fold,
      (unsigned)command.FrictionEnabled);
  if (count > 0 && (unsigned)count < sizeof(line))
    (void)Uart1_Buffer_Write((const uint8_t *)line, (uint16_t)count);
#endif
}
#endif
