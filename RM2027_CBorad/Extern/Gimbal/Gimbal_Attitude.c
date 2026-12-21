/**
  * @file    Gimbal_Attitude.c
  * @brief   独立上板 IMU 实例采样并发布带年龄的航向快照。
  */
#if defined(RM2027_GIMBAL_WORLD)
#include "Gimbal/Gimbal_Attitude.h"

/** @brief 使用调用者配置初始化上板 IMU，失败时发布明确无效状态。 */
bool GimbalAttitude_Init(GimbalAttitude_HandleTypeDef *handle, TwoBoard_HandleTypeDef *link,
                         const Imu_Heading_InitTypeDef *config)
{
  if (handle == NULL || link == NULL || config == NULL || link->Init.CAN == NULL ||
      link->Init.Role != TWO_BOARD_UPPER)
    return false;
  *handle = (GimbalAttitude_HandleTypeDef){.Link = link};
  handle->Initialized = Imu_Heading_InitConfigured(&handle->Heading, config);
  (void)TwoBoard_SetHeadingTelemetry(link, false, false, 0.0f, 0.0f, 255U);
  return handle->Initialized;
}

/** @brief 电机轮询后调用，由控制任务每 1 ms 驱动采样并更新姿态快照。 */
void GimbalAttitude_Poll(GimbalAttitude_HandleTypeDef *handle)
{
  if (handle == NULL || handle->Link == NULL) return;
  if (!handle->Initialized)
  {
    (void)TwoBoard_SetHeadingTelemetry(handle->Link, false, false, 0.0f, 0.0f, 255U);
    return;
  }
  Imu_Heading_PollPeriodic(&handle->Heading);
  bool healthy = Imu_Heading_IsHealthy(&handle->Heading);
  const Imu_Heading_Status *status = &handle->Heading.Status;
  uint32_t age = status->Samples != 0U ? HAL_GetTick() - status->LastSampleTickMs : 255U;
  (void)TwoBoard_SetHeadingTelemetry(handle->Link, healthy, status->Calibrated,
      status->HeadingRad, status->YawRateRadps, age < 255U ? (uint8_t)age : 255U);
}
#endif /* RM2027_GIMBAL_WORLD */
