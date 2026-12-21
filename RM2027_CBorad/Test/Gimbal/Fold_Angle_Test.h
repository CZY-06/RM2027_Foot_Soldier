/**
  * @file    Fold_Angle_Test.h
  * @brief   折叠轴外层角度环测试，通过下板串口操作上板电机。
  */
#ifndef FOLD_ANGLE_TEST_H
#define FOLD_ANGLE_TEST_H                 /*!< 防止重复包含 Fold_Angle_Test.h。 */

#include "Gimbal/Neck_Pitch_Control.h"
#include <stdbool.h>

typedef NeckPitch_InitTypeDef FoldAngle_InitTypeDef; /*!< 测试入口沿用颈部执行配置。 */

void FoldAngle_StructInit(FoldAngle_InitTypeDef *config);
HAL_StatusTypeDef FoldAngle_Init(CAN_HandleTypeDef *link, CAN_HandleTypeDef *motorBus,
                                 UART_HandleTypeDef *serial,
                                 const FoldAngle_InitTypeDef *config);
void FoldAngle_Poll(void);
void FoldAngle_ControlPoll(void);
void FoldAngle_Report(void);

#endif
