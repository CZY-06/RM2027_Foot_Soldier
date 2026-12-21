/**
  * @file    Upper_Motor_Config.h
  * @brief   上板云台组与 Shoot 组的独立测试配置。
  */
#ifndef UPPER_MOTOR_CONFIG_H
#define UPPER_MOTOR_CONFIG_H              /*!< 防止重复包含 Upper_Motor_Config.h。 */

#include "DM_J4310_2EC_Driver.h"
#include "3508_Driver.h"
#include "Gimbal/Neck_Pitch_Control.h"

#define UPPER_FRICTION_RIGHT_ID 3U        /*!< 上板右侧摩擦轮电调的设备 ID。 */
#define UPPER_FRICTION_LEFT_ID  4U        /*!< 上板左侧摩擦轮电调的设备 ID。 */
#define UPPER_FRICTION_REDUCTION 1.0f     /*!< 摩擦轮电机转速与轮体转速之比，直驱时为 1。 */

typedef struct
{
  DMJ4310_HandleTypeDef Fold;
  DMJ4310_HandleTypeDef Pitch;
} UpperGimbal_HandleTypeDef;

typedef struct
{
  M3508_HandleTypeDef FrictionRight;
  M3508_HandleTypeDef FrictionLeft;
} UpperShoot_HandleTypeDef;

HAL_StatusTypeDef UpperGimbal_Init(UpperGimbal_HandleTypeDef *motors, CAN_HandleTypeDef *can);
HAL_StatusTypeDef UpperShoot_Init(UpperShoot_HandleTypeDef *motors, CAN_HandleTypeDef *can);

#endif
