/**
  * @file    LowerBoard.h
  * @brief   下层 C 板联动与单项测试调度。
  */
#ifndef LOWER_BOARD_H
#define LOWER_BOARD_H                     /*!< 防止重复包含 LowerBoard.h。 */

#include "stm32f4xx_hal.h"
#include "Two_Board.h"

HAL_StatusTypeDef LowerBoard_Init(CAN_HandleTypeDef *can);
void LowerBoard_Poll(void);
void LowerBoard_Report(void);
bool LowerBoard_ReadFrictionTelemetry(TwoBoard_FrictionTelemetryTypeDef *telemetry);
void LowerBoard_ReadFoldTelemetry(TwoBoard_FoldTelemetryTypeDef *out);
bool LowerBoard_ReadHeadingTelemetry(TwoBoard_HeadingTelemetryTypeDef *out);

#endif /* LOWER_BOARD_H */
