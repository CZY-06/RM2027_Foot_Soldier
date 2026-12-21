/**
  * @file    Upper_Motor_Config.c
  * @brief   按测试分组配置电机句柄，不发送运动给定。
  */
#include "Upper_Motor_Config.h"

/**
  * @brief  配置云台的折叠与俯仰轴。
  * @param  motors 接收两个 MIT 实例。
  * @param  can 上板 CAN2。
  * @retval HAL_OK 成功；HAL_ERROR 参数无效，保留原实例。
  */
HAL_StatusTypeDef UpperGimbal_Init(UpperGimbal_HandleTypeDef *motors, CAN_HandleTypeDef *can)
{
  if (motors == NULL || can == NULL || can->Instance != CAN2) return HAL_ERROR;
  UpperGimbal_HandleTypeDef result = {0};
  DMJ4310_InitTypeDef config;
  DMJ4310_StructInit(&config);
  config.CAN = can;
  config.MotorID = UPPER_FOLD_CAN_ID;
  config.MasterID = UPPER_FOLD_MASTER_ID;
  if (DMJ4310_Init(&result.Fold, &config) != HAL_OK) return HAL_ERROR;
  config.MotorID = UPPER_PITCH_CAN_ID;
  config.MasterID = UPPER_PITCH_MASTER_ID;
  if (DMJ4310_Init(&result.Pitch, &config) != HAL_OK) return HAL_ERROR;
  *motors = result;
  return HAL_OK;
}

/**
  * @brief  配置 Shoot 的左右无减速箱摩擦轮。
  * @param  motors 接收两个 M3508 实例。
  * @param  can 上板 CAN2。
  * @retval HAL_OK 成功；HAL_ERROR 参数无效，保留原实例。
  */
HAL_StatusTypeDef UpperShoot_Init(UpperShoot_HandleTypeDef *motors, CAN_HandleTypeDef *can)
{
  if (motors == NULL || can == NULL || can->Instance != CAN2) return HAL_ERROR;
  UpperShoot_HandleTypeDef result = {0};
  M3508_InitTypeDef config = {.CAN = can, .MotorID = UPPER_FRICTION_RIGHT_ID};
  if (M3508_Init(&result.FrictionRight, &config) != HAL_OK) return HAL_ERROR;
  config.MotorID = UPPER_FRICTION_LEFT_ID;
  if (M3508_Init(&result.FrictionLeft, &config) != HAL_OK) return HAL_ERROR;
  *motors = result;
  return HAL_OK;
}
