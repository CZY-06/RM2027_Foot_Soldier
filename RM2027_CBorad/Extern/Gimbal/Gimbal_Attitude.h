/**
  * @file    Gimbal_Attitude.h
  * @brief   上板 BMI088 航向采样与独立 CAN1 姿态快照适配。
  */
#ifndef GIMBAL_ATTITUDE_H
#define GIMBAL_ATTITUDE_H                /*!< 防止重复包含上板姿态接口。 */

#include "Imu_Heading.h"
#include "Two_Board.h"

typedef struct
{
  Imu_Heading_Handle Heading;            /*!< 本实例 BMI088 采样与航向估计状态。 */
  TwoBoard_HandleTypeDef *Link;          /*!< 调用者持有的上板 CAN1 通信实例。 */
  bool Initialized;                      /*!< 传感器初始化成功，失败时持续发布无效姿态。 */
} GimbalAttitude_HandleTypeDef;

bool GimbalAttitude_Init(GimbalAttitude_HandleTypeDef *handle, TwoBoard_HandleTypeDef *link,
                         const Imu_Heading_InitTypeDef *config);
void GimbalAttitude_Poll(GimbalAttitude_HandleTypeDef *handle);

#endif /* GIMBAL_ATTITUDE_H */
