/**
  * @file    Shoot_Lower.h
  * @brief   Shoot 测试下板的拨盘反馈报告。
  */
#ifndef SHOOT_LOWER_H
#define SHOOT_LOWER_H                     /*!< 防止重复包含 Shoot_Lower.h。 */

#include "stm32f4xx_hal.h"

void ShootTest_ParseFeedback(const CAN_RxHeaderTypeDef *header, const uint8_t data[8]);
void ShootTest_Report(void);

#endif
