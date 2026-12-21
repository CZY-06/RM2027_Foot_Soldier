/**
  * @file    Shoot_Observe.h
  * @brief   Shoot 测试的上板摩擦轮反馈观察。
  */
#ifndef SHOOT_OBSERVE_H
#define SHOOT_OBSERVE_H                   /*!< 防止重复包含 Shoot_Observe.h。 */

#include "stm32f4xx_hal.h"

HAL_StatusTypeDef ShootObserve_Init(CAN_HandleTypeDef *can, UART_HandleTypeDef *uart);
void ShootObserve_Poll(void);
void ShootObserve_Report(void);

#endif
