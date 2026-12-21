/**
  * @file    Imu_Heading.c
  * @brief   BMI088 轮询采样、静态零偏估计和相对航向积分。
  */
#include "Imu_Heading.h"
#include <math.h>
#include <string.h>

#if defined(RM2027_HOST_TEST)
extern uint64_t Imu_HostNowUs(void);
#endif

/** @brief 返回单调递增的微秒时间戳；目标板扩展 32 位 DWT 周期计数器，避免约 25 s 回绕。 */
static uint64_t NowUs(void)
{
#if defined(RM2027_HOST_TEST)
  return Imu_HostNowUs();
#else
  static bool enabled;
  static uint32_t previousCycles;
  static uint64_t totalCycles;
  if (!enabled)
  {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    previousCycles = DWT->CYCCNT;
    totalCycles = 0U;
    enabled = true;
  }
  uint32_t cycles = DWT->CYCCNT;
  totalCycles += (uint32_t)(cycles - previousCycles);
  previousCycles = cycles;
  return totalCycles / (SystemCoreClock / 1000000U);
#endif
}

float Imu_Heading_WrapRad(float angleRad)
{
  if (!isfinite(angleRad))
  {
    return 0.0f;
  }
  return remainderf(angleRad, 6.28318530717958647692f);
}

/** @brief 填写 C 板 BMI088 默认接线与轮询配置，SPI 由调用者绑定。 */
void Imu_Heading_StructInit(Imu_Heading_InitTypeDef *init)
{
  if (init == NULL) return;
  *init = (Imu_Heading_InitTypeDef){.AccelCsPort = GPIOA, .AccelCsPin = GPIO_PIN_4,
      .GyroCsPort = GPIOB, .GyroCsPin = GPIO_PIN_0, .SamplePeriodUs = IMU_SAMPLE_PERIOD_US,
      .FreshTimeoutMs = IMU_FRESH_TIMEOUT_MS, .AccelDivider = 16U};
  IMU_StructInit(&init->Estimate);
  init->Estimate.Axis = RM2027_IMU_YAW_AXIS;
  init->Estimate.Sign = RM2027_IMU_YAW_SIGN;
}

/** @brief 保留原两参数入口，使用 C 板默认配置。 */
bool Imu_Heading_Init(Imu_Heading_Handle *handle, SPI_HandleTypeDef *spi)
{
  Imu_Heading_InitTypeDef init;
  Imu_Heading_StructInit(&init);
  init.Spi = spi;
  return Imu_Heading_InitConfigured(handle, &init);
}

/** @brief 配置本实例的芯片、采样节拍和估计器并启动静止标定。 */
bool Imu_Heading_InitConfigured(Imu_Heading_Handle *handle, const Imu_Heading_InitTypeDef *init)
{
  IMU_HandleTypeDef estimate;
  if (handle == NULL || init == NULL || init->Spi == NULL ||
      init->AccelCsPort == NULL || init->GyroCsPort == NULL || init->AccelCsPin == 0U ||
      init->GyroCsPin == 0U || init->SamplePeriodUs == 0U || init->FreshTimeoutMs == 0U ||
      init->AccelDivider == 0U || init->Estimate.MaxIntervalUs < init->SamplePeriodUs ||
      !IMU_Init(&estimate, &init->Estimate)) return false;

  *handle = (Imu_Heading_Handle){.Init = *init, .Estimate = estimate};
  (void)NowUs();
  Imu_Heading_Status *status = &handle->Status;
  bool ready = BMI088_Init(&status->Device, handle->Init.Spi, handle->Init.AccelCsPort,
      handle->Init.AccelCsPin, handle->Init.GyroCsPort, handle->Init.GyroCsPin);
  status->AccelId = status->Device.AccelId;
  status->GyroId = status->Device.GyroId;
  status->ErrorMask = status->Device.ErrorMask;
  status->State = ready ? IMU_HEADING_CALIBRATING : IMU_HEADING_INIT_ERROR;
  return ready;
}

static void ReadAccelSample(Imu_Heading_Handle *handle)
{
  int16_t raw[3];
  if (!BMI088_ReadAccel(&handle->Status.Device, raw))
  {
    handle->Status.SampleErrors++;
    return;
  }
  for (unsigned axis = 0U; axis < 3U; ++axis)
  {
    handle->Status.AccelMps2[axis] = (float)raw[axis] * BMI088_ACCEL_MPS2_PER_LSB;
  }
  handle->Status.AccelSamples++;
}

/**
  * @brief  主循环高频调用；每 1 ms 读取一帧陀螺仪，按实际采样间隔积分航向。
  */
static void PollInternal(Imu_Heading_Handle *handle, bool periodic)
{
  if (handle == NULL)
  {
    return;
  }
  Imu_Heading_Status *status = &handle->Status;
  if (status->State == IMU_HEADING_NOT_INIT || status->State == IMU_HEADING_INIT_ERROR)
  {
    status->Healthy = false;
    return;
  }

  uint64_t nowUs = NowUs();
  uint32_t tick = HAL_GetTick();
  if (handle->Attempted &&
      ((periodic && !status->SampleValid && nowUs - handle->LastFailureUs < 10000U) ||
       (!periodic && nowUs - handle->LastAttemptUs < handle->Init.SamplePeriodUs)))
  {
    status->Healthy = status->SampleValid && status->Calibrated &&
        (tick - status->LastSampleTickMs <= handle->Init.FreshTimeoutMs);
    return;
  }
  handle->LastAttemptUs = nowUs;
  handle->Attempted = true;

  uint8_t block[8] = {0};
  if (!BMI088_ReadGyroBlock(&status->Device, block) ||
      block[0] != BMI088_GYRO_CHIP_ID_VALUE)
  {
    handle->LastFailureUs = NowUs();
    status->SampleErrors++;
    status->SampleValid = false;
    status->Healthy = false;
    IMU_InvalidateSample(&handle->Estimate);
    status->CalibrationRestarts = handle->Estimate.CalibrationRestarts;
    return;
  }

  uint64_t previousSampleUs = status->LastSampleUs;
  bool hadPrevious = status->Samples != 0U;
  uint64_t elapsedUs = hadPrevious ? nowUs - previousSampleUs : 0U;
  uint32_t intervalUs = elapsedUs > UINT32_MAX ? UINT32_MAX : (uint32_t)elapsedUs;
  if (hadPrevious && elapsedUs > handle->Init.Estimate.MaxIntervalUs)
  {
    status->Gaps++;
  }
  status->SampleValid = true;
  status->Samples++;
  status->LastSampleUs = nowUs;
  status->LastSampleTickMs = tick;

  int16_t raw[3];
  for (unsigned axis = 0U; axis < 3U; ++axis)
  {
    raw[axis] = (int16_t)(((uint16_t)block[2U + axis * 2U + 1U] << 8) |
                          block[2U + axis * 2U]);
    status->GyroRawRadps[axis] = (float)raw[axis] * BMI088_GYRO_RADPS_PER_LSB;
  }

  bool wasCalibrated = status->Calibrated;
  (void)IMU_Update(&handle->Estimate, status->GyroRawRadps, nowUs);
  status->Calibrated = handle->Estimate.Calibrated;
  status->State = status->Calibrated ? IMU_HEADING_READY : IMU_HEADING_CALIBRATING;
  status->CalibrationRestarts = handle->Estimate.CalibrationRestarts;
  memcpy(status->GyroRadps, handle->Estimate.GyroRadps, sizeof(status->GyroRadps));
  memcpy(status->GyroBiasRadps, handle->Estimate.BiasRadps, sizeof(status->GyroBiasRadps));
  status->YawRateRadps = handle->Estimate.RateRadps;
  status->HeadingRad = handle->Estimate.AngleRad;

  if (wasCalibrated)
  {
    if (hadPrevious && elapsedUs <= handle->Init.Estimate.MaxIntervalUs)
    {
      status->IntervalUs = intervalUs;
      if (!handle->StatWindowStarted)
      {
        handle->StatWindowStarted = true;
        handle->StatWindowStartUs = nowUs;
        status->MinIntervalUs = intervalUs;
        status->MaxIntervalUs = intervalUs;
        status->JitterUs = 0U;
      }
      else
      {
        if (intervalUs < status->MinIntervalUs)
        {
          status->MinIntervalUs = intervalUs;
        }
        if (intervalUs > status->MaxIntervalUs)
        {
          status->MaxIntervalUs = intervalUs;
        }
        uint32_t deviation = intervalUs > handle->Init.SamplePeriodUs
            ? intervalUs - handle->Init.SamplePeriodUs
            : handle->Init.SamplePeriodUs - intervalUs;
        if (deviation > status->JitterUs)
        {
          status->JitterUs = deviation;
        }
      }
    }
    if (!handle->StatWindowStarted)
    {
      handle->StatWindowStarted = true;
      handle->StatWindowStartUs = nowUs;
    }
    if (nowUs - handle->StatWindowStartUs >= 1000000U)
    {
      status->MinIntervalUs = 0xFFFFFFFFU;
      status->MaxIntervalUs = 0U;
      status->JitterUs = 0U;
      handle->StatWindowStartUs = nowUs;
    }
    if (handle->RateWindowStartUs == 0U)
    {
      handle->RateWindowStartUs = nowUs;
      handle->RateWindowCount = 0U;
    }
    handle->RateWindowCount++;
    uint64_t rateElapsed = nowUs - handle->RateWindowStartUs;
    if (rateElapsed >= 1000000U)
    {
      status->RateHz = (uint32_t)((uint64_t)handle->RateWindowCount * 1000000U / rateElapsed);
      handle->RateWindowStartUs = nowUs;
      handle->RateWindowCount = 0U;
    }
  }
  if (++handle->AccelCount >= handle->Init.AccelDivider)
  {
    handle->AccelCount = 0U;
    ReadAccelSample(handle);
  }

  status->Healthy = status->SampleValid && status->Calibrated &&
      (tick - status->LastSampleTickMs <= handle->Init.FreshTimeoutMs);
}

/** @brief 高频轮询入口，使用实例配置的内部采样间隔。 */
void Imu_Heading_Poll(Imu_Heading_Handle *handle)
{
  PollInternal(handle, false);
}

/** @brief 由控制任务每 1 ms 调用，按实际间隔积分，失败后等待 10 ms 重试。 */
void Imu_Heading_PollPeriodic(Imu_Heading_Handle *handle)
{
  PollInternal(handle, true);
}

bool Imu_Heading_IsHealthy(Imu_Heading_Handle *handle)
{
  if (handle == NULL)
  {
    return false;
  }
  Imu_Heading_Status *status = &handle->Status;
  status->Healthy = status->State == IMU_HEADING_READY && status->SampleValid && status->Calibrated &&
      status->Samples != 0U &&
      (uint32_t)(HAL_GetTick() - status->LastSampleTickMs) <= handle->Init.FreshTimeoutMs;
  return status->Healthy;
}
