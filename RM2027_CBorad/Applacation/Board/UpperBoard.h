/**
  * @file    UpperBoard.h
  * @brief   上 C 板 CAN1 接收与通信状态观察。
  */
#ifndef UPPER_BOARD_H
#define UPPER_BOARD_H                     /*!< 防止重复包含 UpperBoard.h。 */

#include "stm32f4xx_hal.h"

HAL_StatusTypeDef UpperBoard_Init(CAN_HandleTypeDef *can);
void UpperBoard_Poll(void);
void UpperBoard_Report(void);

#endif
