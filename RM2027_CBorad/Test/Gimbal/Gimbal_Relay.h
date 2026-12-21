/**
  * @file    Gimbal_Relay.h
  * @brief   云台限位观察数据通过 CAN1 回传到下板 UART1。
  */
#ifndef GIMBAL_RELAY_H
#define GIMBAL_RELAY_H                    /*!< 防止重复包含 Gimbal_Relay.h。 */

#include "Gimbal_Observe.h"

HAL_StatusTypeDef GimbalRelay_Init(CAN_HandleTypeDef *can, UART_HandleTypeDef *uart);
void GimbalRelay_Publish(unsigned axis, const Gimbal_FoldFeedbackTypeDef *state);
void GimbalRelay_Poll(void);
void GimbalRelay_Report(void);

#endif
