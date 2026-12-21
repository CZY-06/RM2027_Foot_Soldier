/**
  * @file    Upper_Gimbal.h
  * @brief   上板云台应用初始化和控制轮询入口。
  */
#ifndef UPPER_GIMBAL_H
#define UPPER_GIMBAL_H                    /*!< 防止重复包含。 */

#include "Gimbal/Neck_Pitch_Control.h"

HAL_StatusTypeDef UpperGimbal_Init(CAN_HandleTypeDef *link, CAN_HandleTypeDef *motorBus,
                                  const NeckPitch_InitTypeDef *config);
void UpperGimbal_Poll(void);

#endif /* UPPER_GIMBAL_H */
