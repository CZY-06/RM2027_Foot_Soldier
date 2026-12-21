/**
  * @file    Upper_Transport.h
  * @brief   上板摩擦轮速度环与 v2 板间状态/遥测合并入口。
  */
#ifndef UPPER_TRANSPORT_H
#define UPPER_TRANSPORT_H                 /*!< 防止重复包含 Upper_Transport.h。 */

#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

HAL_StatusTypeDef UpperTransport_Init(CAN_HandleTypeDef *link, CAN_HandleTypeDef *motorBus);
bool UpperTransport_Receive(const CAN_RxHeaderTypeDef *header, const uint8_t data[8]);
void UpperTransport_PreparePitch(void);
bool UpperTransport_ReserveFrictionSlot(uint32_t now);
void UpperTransport_Poll(void);

#endif /* UPPER_TRANSPORT_H */
