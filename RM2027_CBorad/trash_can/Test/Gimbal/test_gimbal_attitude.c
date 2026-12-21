/**
  * @file    test_gimbal_attitude.c
  * @brief   验证上板 IMU 独立实例、状态发布、样本年龄和初始化失败处理。
  */
#include "Gimbal/Gimbal_Attitude.h"
#include <assert.h>
#include <stdio.h>

static uint32_t now, polls, writes;
static bool initResult = true;
static Imu_Heading_InitTypeDef lastConfig;
static TwoBoard_HeadingTelemetryTypeDef published;
static TwoBoard_HandleTypeDef *publishedLink;

uint32_t HAL_GetTick(void) { return now; }
bool Imu_Heading_InitConfigured(Imu_Heading_Handle *handle, const Imu_Heading_InitTypeDef *config)
{
  *handle = (Imu_Heading_Handle){.Init = *config};
  lastConfig = *config;
  return initResult;
}
void Imu_Heading_PollPeriodic(Imu_Heading_Handle *handle)
{
  assert(handle != NULL);
  polls++;
}
bool Imu_Heading_IsHealthy(Imu_Heading_Handle *handle) { return handle->Status.Healthy; }
HAL_StatusTypeDef TwoBoard_SetHeadingTelemetry(TwoBoard_HandleTypeDef *link,
    bool valid, bool calibrated, float headingRad, float yawRateRadps, uint8_t ageMs)
{
  published = (TwoBoard_HeadingTelemetryTypeDef){
    .Valid = valid, .Calibrated = calibrated, .HeadingRad = headingRad,
    .YawRateRadps = yawRateRadps, .AgeMs = ageMs
  };
  publishedLink = link;
  writes++;
  return HAL_OK;
}

int main(void)
{
  CAN_TypeDef peripheral;
  CAN_HandleTypeDef bus = {.Instance = &peripheral};
  SPI_HandleTypeDef spi;
  Imu_Heading_InitTypeDef config = {.Spi = &spi, .SamplePeriodUs = 1000U};
  config.Estimate.Axis = 2U;
  config.Estimate.Sign = -1.0f;
  TwoBoard_HandleTypeDef link = {.Init = {.CAN = &bus, .Role = TWO_BOARD_UPPER}};
  GimbalAttitude_HandleTypeDef first, second;
  assert(!GimbalAttitude_Init(NULL, &link, &config));
  assert(!GimbalAttitude_Init(&first, NULL, &config));
  assert(GimbalAttitude_Init(&first, &link, &config));
  assert(lastConfig.Spi == &spi && lastConfig.Estimate.Sign == -1.0f);
  assert(writes == 1U && !published.Valid && published.AgeMs == 255U);
  first.Heading.Status = (Imu_Heading_Status){
    .Samples = 1U, .Calibrated = true, .Healthy = true, .HeadingRad = 1.25f,
    .YawRateRadps = -0.75f, .LastSampleTickMs = 5U
  };
  now = 12U;
  GimbalAttitude_Poll(&first);
  assert(polls == 1U && published.Valid && published.Calibrated && published.AgeMs == 7U);
  assert(published.HeadingRad == 1.25f && published.YawRateRadps == -0.75f && publishedLink == &link);
  now = 1000U;
  first.Heading.Status.Healthy = false;
  GimbalAttitude_Poll(&first);
  assert(!published.Valid && published.AgeMs == 255U);
  assert(GimbalAttitude_Init(&second, &link, &config));
  GimbalAttitude_Poll(&second);
  assert(!published.Valid && !published.Calibrated && published.AgeMs == 255U);
  assert(first.Heading.Status.HeadingRad == 1.25f);
  initResult = false;
  assert(!GimbalAttitude_Init(&second, &link, &config));
  uint32_t before = polls;
  GimbalAttitude_Poll(&second);
  assert(polls == before && !published.Valid && !published.Calibrated);
  GimbalAttitude_Poll(NULL);
  puts("Upper attitude: per-instance configuration, sample age, status publication and init failure PASS");
  return 0;
}
