/**
  * @file    Gimbal_RC_Bridge.h
  * @brief   下板遥控输入转成 颈部与俯仰应用 的 CAN1 0x112 命令。
  */
#ifndef GIMBAL_RC_BRIDGE_H
#define GIMBAL_RC_BRIDGE_H                /*!< 防止重复包含 Gimbal_RC_Bridge.h。 */

#include "stm32f4xx_hal.h"
#include "Remote_Control/OperatingMode.h"

void GimbalRcBridge_Init(CAN_HandleTypeDef *link);
void GimbalRcBridge_Poll(const Lower_ControlTypeDef *control);

#endif /* GIMBAL_RC_BRIDGE_H */
