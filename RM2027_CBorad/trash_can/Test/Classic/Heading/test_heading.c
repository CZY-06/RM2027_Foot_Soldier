#include "BMI088.h"
#include "Imu_Heading.h"
#include "Classic/Chassis_Heading.h"
#include "Classic/Chassis_Brake.h"
#include "Rate_Step_Test.h"

#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

GPIO_TypeDef test_gpioa;
GPIO_TypeDef test_gpiob;
SPI_HandleTypeDef test_spi;

static uint8_t accelRegisters[128];
static uint8_t gyroRegisters[128];
static int16_t gyroRaw[3];
static int16_t accelRaw[3];
static uint8_t accelChipId = BMI088_ACCEL_CHIP_ID_VALUE;
static uint8_t gyroChipId = BMI088_GYRO_CHIP_ID_VALUE;
static bool accelSelected, gyroSelected;
static uint64_t hostUs = 1000U;
static uint32_t hostTickMs;
static unsigned csWrites;

uint64_t Imu_HostNowUs(void) { return hostUs; }
uint32_t HAL_GetTick(void) { return hostTickMs; }
void HAL_Delay(uint32_t ms) { (void)ms; }

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state)
{
    if (port == GPIOA && pin == GPIO_PIN_4) accelSelected = state == GPIO_PIN_RESET;
    if (port == GPIOB && pin == GPIO_PIN_0) gyroSelected = state == GPIO_PIN_RESET;
    csWrites++;
}

static uint8_t AccelRegister(uint8_t reg)
{
    if (reg == 0x00U) return accelChipId;
    if (reg >= 0x12U && reg <= 0x17U)
    {
        unsigned axis = (reg - 0x12U) / 2U;
        uint16_t raw = (uint16_t)accelRaw[axis];
        return (reg & 1U) ? (uint8_t)(raw >> 8) : (uint8_t)raw;
    }
    return accelRegisters[reg];
}

static uint8_t GyroRegister(uint8_t reg)
{
    if (reg == 0x00U) return gyroChipId;
    if (reg >= 0x02U && reg <= 0x07U)
    {
        unsigned axis = (reg - 0x02U) / 2U;
        uint16_t raw = (uint16_t)gyroRaw[axis];
        return (reg & 1U) ? (uint8_t)(raw >> 8) : (uint8_t)raw;
    }
    return gyroRegisters[reg];
}

HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *spi, uint8_t *tx, uint8_t *rx,
                                          uint16_t length, uint32_t timeout)
{
    assert(spi == &test_spi && tx != NULL && rx != NULL && length > 0U && timeout > 0U);
    memset(rx, 0xFF, length);
    if (accelSelected && !gyroSelected)
    {
        uint8_t address = tx[0];
        uint8_t reg = address & 0x7FU;
        if ((address & 0x80U) == 0U)
        {
            assert(length == 2U);
            accelRegisters[reg] = tx[1];
        }
        else
        {
            /* 加速度计：地址后一个哑字节，再输出数据。 */
            for (uint16_t i = 2U; i < length; ++i)
            {
                rx[i] = AccelRegister((uint8_t)(reg + i - 2U));
            }
        }
        return HAL_OK;
    }
    if (gyroSelected && !accelSelected)
    {
        uint8_t address = tx[0];
        uint8_t reg = address & 0x7FU;
        if ((address & 0x80U) == 0U)
        {
            assert(length == 2U);
            gyroRegisters[reg] = tx[1];
        }
        else
        {
            /* 陀螺仪：地址后立即输出数据。 */
            for (uint16_t i = 1U; i < length; ++i)
            {
                rx[i] = GyroRegister((uint8_t)(reg + i - 1U));
            }
        }
        return HAL_OK;
    }
    return HAL_ERROR;
}

static void TestDriver(void)
{
    BMI088_HandleTypeDef device;
    assert(!BMI088_Init(NULL, &test_spi, GPIOA, GPIO_PIN_4, GPIOB, GPIO_PIN_0));
    assert(BMI088_Init(&device, &test_spi, GPIOA, GPIO_PIN_4, GPIOB, GPIO_PIN_0));
    assert(device.Ready && device.AccelId == BMI088_ACCEL_CHIP_ID_VALUE);
    assert(device.GyroId == BMI088_GYRO_CHIP_ID_VALUE);
    assert(device.ErrorMask == 0U);
    assert(accelRegisters[0x40U] == 0xABU && accelRegisters[0x41U] == 0x01U);
    assert(gyroRegisters[0x0FU] == 0x00U && gyroRegisters[0x10U] == 0x81U);
    gyroRaw[0] = 100; gyroRaw[1] = -200; gyroRaw[2] = 300;
    accelRaw[0] = 1000; accelRaw[1] = -2000; accelRaw[2] = 3000;
    int16_t gyro[3], accel[3];
    assert(BMI088_ReadGyro(&device, gyro));
    assert(gyro[0] == 100 && gyro[1] == -200 && gyro[2] == 300);
    assert(BMI088_ReadAccel(&device, accel));
    assert(accel[0] == 1000 && accel[1] == -2000 && accel[2] == 3000);
    assert(csWrites > 10U);

    gyroChipId = 0x55U;
    assert(!BMI088_ReadGyro(&device, gyro));
    gyroChipId = BMI088_GYRO_CHIP_ID_VALUE;
    assert(BMI088_ReadGyro(&device, gyro));
    puts("BMI088 driver: IDs, accel dummy byte, gyro burst, register write/readback PASS");
}

static void TestImu(void)
{
    Imu_Heading_Handle imu;
    gyroRaw[0] = 100; gyroRaw[1] = -50; gyroRaw[2] = 300;
    accelRaw[0] = 0; accelRaw[1] = 0; accelRaw[2] = 5500;
    assert(Imu_Heading_Init(&imu, &test_spi));
    assert(imu.Status.State == IMU_HEADING_CALIBRATING);
    assert(!Imu_Heading_IsHealthy(&imu));
    hostUs += 1000U;
    Imu_Heading_Poll(&imu);
    for (unsigned i = 1U; i < IMU_CALIBRATION_SAMPLES; ++i)
    {
        hostUs += 1000U;
        Imu_Heading_Poll(&imu);
    }
    assert(imu.Status.Calibrated && imu.Status.State == IMU_HEADING_READY);
    float scale = BMI088_GYRO_RADPS_PER_LSB;
    assert(fabsf(imu.Status.GyroBiasRadps[0] - 100.0f * scale) < 1e-5f);
    assert(fabsf(imu.Status.GyroBiasRadps[1] + 50.0f * scale) < 1e-5f);
    assert(fabsf(imu.Status.GyroBiasRadps[2] - 300.0f * scale) < 1e-5f);
    assert(fabsf(imu.Status.AccelMps2[2] - 5500.0f * BMI088_ACCEL_MPS2_PER_LSB) < 1e-3f);
    assert(Imu_Heading_IsHealthy(&imu));
    assert(imu.Status.Samples >= IMU_CALIBRATION_SAMPLES);

    /* 陀螺仪 Z 轴在零偏上增加 940 LSB，约 1.0013 rad/s；以真实 1 ms 间隔积分。 */
    gyroRaw[2] = 300 + 940;
    float headingBefore = imu.Status.HeadingRad;
    uint32_t samplesBefore = imu.Status.Samples;
    const unsigned integrationSamples = 100U;
    for (unsigned i = 0U; i < integrationSamples; ++i)
    {
        hostUs += 1000U;
        Imu_Heading_Poll(&imu);
    }
    float expectedRate = 940.0f * scale;
    assert(fabsf(imu.Status.YawRateRadps - expectedRate) < 1e-4f);
    /* 首帧只更新基准样本，后续积分帧数可能少 1 帧。 */
    uint32_t advanced = imu.Status.Samples - samplesBefore;
    assert(advanced == integrationSamples);
    float expected = expectedRate * 0.001f * (float)(advanced - 1U);
    assert(fabsf((imu.Status.HeadingRad - headingBefore) - expected) < 2e-3f);
    assert(imu.Status.JitterUs == 0U);
    for (unsigned i = 0U; i < 1000U; ++i)
    {
        hostUs += 1000U;
        Imu_Heading_Poll(&imu);
    }
    assert(imu.Status.RateHz >= 999U && imu.Status.RateHz <= 1001U);
    assert(imu.Status.JitterUs == 0U);

    /* 超时判定与恢复。 */
    hostTickMs += 25U;
    assert(!Imu_Heading_IsHealthy(&imu));
    hostUs += 1000U;
    Imu_Heading_Poll(&imu);
    assert(Imu_Heading_IsHealthy(&imu));

    /* 30 ms 采样间隔不把缺失时间段错误积分进航向。 */
    float headingGapBefore = imu.Status.HeadingRad;
    uint32_t gapsBefore = imu.Status.Gaps;
    hostUs += 30000U;
    hostTickMs += 30U;
    Imu_Heading_Poll(&imu);
    assert(imu.Status.Gaps == gapsBefore + 1U);
    assert(fabsf(imu.Status.HeadingRad - headingGapBefore) < 1e-6f);

    /* 芯片 ID 异常样本计数并置为无效，恢复后继续。 */
    uint32_t errorsBefore = imu.Status.SampleErrors;
    gyroChipId = 0x00U;
    hostUs += 1000U;
    Imu_Heading_Poll(&imu);
    assert(imu.Status.SampleErrors == errorsBefore + 1U && !imu.Status.SampleValid);
    gyroChipId = BMI088_GYRO_CHIP_ID_VALUE;
    hostUs += 1000U;
    Imu_Heading_Poll(&imu);
    assert(imu.Status.SampleValid);
    puts("IMU heading: calibration, bias, scale, 1 kHz integration, timeout and gaps PASS");
}

/* 同一输入流供两个模块使用，轴向、零偏、积分与复位互不串扰。 */
static void TestPeriodicImu(void)
{
    Imu_Heading_Handle imu;
    gyroChipId = BMI088_GYRO_CHIP_ID_VALUE;
    gyroRaw[0] = gyroRaw[1] = gyroRaw[2] = 0;
    assert(Imu_Heading_Init(&imu, &test_spi));
    for (unsigned i = 0U; i < 1000U; ++i)
    {
        /* RTOS 唤醒的微小抖动不会因再次检查 1000 us 而变成半频。 */
        hostUs += (i & 1U) ? 1001U : 999U;
        Imu_Heading_PollPeriodic(&imu);
    }
    assert(imu.Status.Samples == 1000U && imu.Status.Calibrated);
    gyroChipId = 0U;
    hostUs += 1000U;
    Imu_Heading_PollPeriodic(&imu);
    uint32_t errors = imu.Status.SampleErrors;
    unsigned writes = csWrites;
    gyroChipId = BMI088_GYRO_CHIP_ID_VALUE;
    for (unsigned i = 0U; i < 9U; ++i)
    {
        hostUs += 1000U;
        Imu_Heading_PollPeriodic(&imu);
    }
    assert(csWrites == writes && imu.Status.SampleErrors == errors);
    assert(!imu.Status.Healthy);
    hostUs += 1000U;
    Imu_Heading_PollPeriodic(&imu);
    assert(imu.Status.SampleValid && imu.Status.Samples == 1001U);
    puts("Periodic IMU: 999/1001 us scheduler jitter, no half-rate and 10 ms failure backoff PASS");
}

static void TestIndependentIMU(void)
{
    IMU_InitTypeDef config;
    IMU_StructInit(&config);
    config.CalibrationSamples = 2U;
    IMU_HandleTypeDef chassis, pitch;
    assert(IMU_Init(&chassis, &config));
    config.Axis = 1U;
    config.Sign = -1;
    config.CalibrationSamples = 3U;
    assert(IMU_Init(&pitch, &config));
    const float stationary[3] = {0.25f, 0.5f, 1.0f};
    const float rotating[3] = {0.25f, 2.5f, 4.0f};
    for (uint64_t t = 0; t <= 2000U; t += 1000U)
    {
        assert(IMU_Update(&chassis, stationary, t));
        assert(IMU_Update(&pitch, stationary, t));
        if (t == 1000U) assert(chassis.Calibrated && !pitch.Calibrated);
    }
    assert(IMU_Update(&chassis, rotating, 3000U) && IMU_Update(&pitch, rotating, 3000U));
    assert(chassis.RateRadps == 3.0f && pitch.RateRadps == -2.0f);
    assert(fabsf(chassis.AngleRad - 0.003f) < 1e-6f && fabsf(pitch.AngleRad + 0.002f) < 1e-6f);
    assert(!IMU_Update(&pitch, rotating, 3000U));
    config.Axis = 3U;
    assert(!IMU_Init(&pitch, &config) && pitch.Init.Axis == 1U);
    IMU_Reset(&chassis);
    assert(!chassis.Calibrated && pitch.Calibrated);
    IMU_InvalidateSample(&pitch);
    float before = pitch.AngleRad;
    assert(IMU_Update(&pitch, rotating, 4000U) && pitch.AngleRad == before);
    assert(IMU_Update(&pitch, rotating, 100000U) && pitch.AngleRad == before);
    puts("Independent module instances: axis/sign, calibration, timestamp, invalidation and reset PASS");
}

static void TestIndependentPoll(void)
{
    Imu_Heading_InitTypeDef cfg;
    Imu_Heading_StructInit(&cfg);
    cfg.Spi = &test_spi;
    cfg.Estimate.CalibrationSamples = 2U;
    Imu_Heading_Handle first, second;
    assert(Imu_Heading_InitConfigured(&first, &cfg));
    hostUs += 1000U;
    Imu_Heading_Poll(&first);
    cfg.SamplePeriodUs = 2000U;
    cfg.Estimate.Axis = 0U;
    cfg.Estimate.Sign = -1;
    assert(Imu_Heading_InitConfigured(&second, &cfg));
    for (unsigned i = 0; i < 3U; i++)
    {
        hostUs += 1000U;
        Imu_Heading_Poll(&first);
        Imu_Heading_Poll(&second);
    }
    assert(first.Status.Samples == 4U && second.Status.Samples == 2U);
    assert(first.Status.Calibrated && second.Status.Calibrated);
    puts("BMI088 adapter: per-instance calibration and polling cadence PASS");
}

static void TestHeadingController(void)
{
    Chassis_Heading_Handle heading;
    Chassis_Heading_Config config;
    Chassis_Heading_StructInit(&config);
    assert(Chassis_Heading_Init(&heading, &config));
    assert(Chassis_Heading_Update(&heading, false, false, 0.0f, 2.0f, true, 1.0f, 0.0f, 0.01f) == 0.0f);
    assert(heading.Branch == CHASSIS_HEADING_DISABLED);

    /* IMU 不可用时退回开环转向，并限幅。 */
    assert(fabsf(Chassis_Heading_Update(&heading, true, false, 0.0f, 0.5f, false, 1.0f, 0.0f, 0.01f) - 0.5f) < 1e-5f);
    assert(heading.Branch == CHASSIS_HEADING_FALLBACK && heading.Faults == 1U);
    assert(fabsf(Chassis_Heading_Update(&heading, true, false, 0.0f, 10.0f, false, 1.0f, 0.0f, 0.01f) - 6.0f) < 1e-5f);
    assert((heading.Saturated & 2U) != 0U);

    /* 首次进入保持：捕获当前航向。 */
    float command = Chassis_Heading_Update(&heading, true, false, 0.0f, 0.0f, true, 1.0f, 0.0f, 0.01f);
    assert(heading.Branch == CHASSIS_HEADING_HOLD);
    assert(heading.Recaptures == 1U); /* 回退->保持时重新捕获；禁用->回退不捕获。 */
    assert(fabsf(heading.TargetHeadingRad - 1.0f) < 1e-6f);
    assert(fabsf(command) < 1e-4f);

    /* 手动转向：中环按目标角速度闭环，正误差产生正指令。 */
    command = Chassis_Heading_Update(&heading, true, false, 0.5f, 2.0f, true, 1.2f, 1.0f, 0.01f);
    assert(heading.Branch == CHASSIS_HEADING_MANUAL);
    assert(fabsf(heading.TargetHeadingRad - 1.2f) < 1e-6f);
    assert(fabsf(heading.TargetRateRadps - 2.0f) < 1e-6f);
    assert(fabsf(command - 3.0f) < 0.03f); /* 2.0 前馈 + 1.0 × (2.0 - 1.0)。 */

    /* 松杆：以当前位置为新保持目标，不跳回旧航向。 */
    uint32_t recaptures = heading.Recaptures;
    command = Chassis_Heading_Update(&heading, true, false, 0.0f, 0.0f, true, 1.4f, 2.0f, 0.01f);
    assert(heading.Branch == CHASSIS_HEADING_HOLD);
    assert(heading.Recaptures == recaptures + 1U);
    assert(fabsf(heading.TargetHeadingRad - 1.4f) < 1e-6f);
    assert(command < -1.0f); /* 反馈 2 rad/s 高于目标 0，中环反向制动。 */

    /* 保持阶段外部转动：正角差产生正向回位指令，反馈扰动被中环抑制。 */
    command = Chassis_Heading_Update(&heading, true, false, 0.0f, 0.0f, true, 1.6f, 0.0f, 0.01f);
    assert(heading.HeadingErrorRad < -0.19f && heading.HeadingErrorRad > -0.21f);
    assert(heading.TargetRateRadps < -0.3f && command < 0.0f);
    /* 目标 1.4，反馈 1.4 但陀螺仪测量 +1 rad/s：中环给出负校正。 */
    command = Chassis_Heading_Update(&heading, true, false, 0.0f, 0.0f, true, 1.4f, 1.0f, 0.01f);
    assert(command < -0.5f);

    /* 跨 ±π 采用最短角差。 */
    assert(fabsf(Chassis_Heading_Update(&heading, false, false, 0.0f, 0.0f, true, 0.0f, 0.0f, 0.01f)) < 1e-6f);
    (void)Chassis_Heading_Update(&heading, true, false, 0.0f, 0.0f, true, 3.1f, 0.0f, 0.01f);
    assert(fabsf(heading.TargetHeadingRad - 3.1f) < 1e-5f);
    (void)Chassis_Heading_Update(&heading, true, false, 0.0f, 0.0f, true, -3.1f, 0.0f, 0.01f);
    assert(heading.HeadingErrorRad > -0.09f && heading.HeadingErrorRad < -0.08f);
    assert(heading.TargetRateRadps < 0.0f && heading.TargetRateRadps > -0.5f);

    /* 小陀螺：退出航向保持，使用独立自转给定，不进入外环饱和。 */
    command = Chassis_Heading_Update(&heading, true, true, 1.0f, 3.0f, true, 2.0f, 3.0f, 0.01f);
    assert(heading.Branch == CHASSIS_HEADING_SPIN);
    assert(fabsf(heading.TargetRateRadps - 3.0f) < 1e-6f);
    assert(fabsf(command - 3.0f) < 1e-3f);
    /* 从小陀螺返回：重新捕获当前位置。 */
    recaptures = heading.Recaptures;
    command = Chassis_Heading_Update(&heading, true, false, 0.0f, 0.0f, true, 2.5f, 0.0f, 0.01f);
    assert(heading.Branch == CHASSIS_HEADING_HOLD);
    assert(heading.Recaptures == recaptures + 1U);
    assert(fabsf(heading.TargetHeadingRad - 2.5f) < 1e-6f);
    assert(fabsf(command) < 1e-4f);

    /* IMU 中途失效退出回退并清状态，恢复后重新捕获。 */
    command = Chassis_Heading_Update(&heading, true, false, 0.0f, 0.0f, false, 2.5f, 0.0f, 0.01f);
    assert(heading.Branch == CHASSIS_HEADING_FALLBACK && command == 0.0f);
    command = Chassis_Heading_Update(&heading, true, false, 0.0f, 0.0f, true, 2.8f, 0.0f, 0.01f);
    assert(heading.Branch == CHASSIS_HEADING_HOLD);
    assert(fabsf(heading.TargetHeadingRad - 2.8f) < 1e-6f);
    assert(fabsf(command) < 1e-4f);

    /* 中环输出限幅与饱和位。 */
    command = Chassis_Heading_Update(&heading, true, false, 1.0f, 4.0f, true, 2.8f, 0.0f, 0.01f);
    assert(fabsf(command - 6.0f) < 1e-4f && (heading.Saturated & 2U) != 0U);

    /* 参数校验。 */
    config.RateOutputLimit = 0.1f;
    config.RateIntegralLimit = 1.0f;
    assert(!Chassis_Heading_Init(&heading, &config));
    puts("Chassis heading: capture/hold, shortest wrap, manual/spin, fallback, rate loop, limits PASS");
}

/** @brief 校验松杆制动的方向、限流、连续低速窗口、超时和失权撤销。 */
static void TestReleaseBrake(void)
{
    Chassis_BrakeTypeDef brake = {0};
    int16_t rpm[4] = {1600, -1600, 80, -81};
    assert(!Chassis_BrakeUpdate(&brake, false, rpm, 0U));
    assert(Chassis_BrakeUpdate(&brake, true, rpm, 5U));
    assert(Chassis_BrakeCurrent(rpm[0]) == -6000.0f && Chassis_BrakeCurrent(rpm[1]) == 6000.0f);
    assert(Chassis_BrakeCurrent(80) == -320.0f && Chassis_BrakeCurrent(0) == 0.0f);
    rpm[0] = rpm[1] = rpm[3] = 80;
    assert(Chassis_BrakeUpdate(&brake, true, rpm, 10U));
    assert(Chassis_BrakeUpdate(&brake, true, rpm, 89U));
    rpm[1] = -81;
    assert(Chassis_BrakeUpdate(&brake, true, rpm, 90U));
    rpm[1] = -80;
    assert(Chassis_BrakeUpdate(&brake, true, rpm, 91U));
    assert(!Chassis_BrakeUpdate(&brake, true, rpm, 171U));
    rpm[0] = 100;
    assert(Chassis_BrakeUpdate(&brake, true, rpm, 180U));
    assert(!Chassis_BrakeUpdate(&brake, false, rpm, 181U));
    assert(Chassis_BrakeUpdate(&brake, true, rpm, 200U));
    assert(!Chassis_BrakeUpdate(&brake, true, rpm, 2200U));
    puts("Chassis brake: polarity, limit, low-speed dwell, cancellation and timeout PASS");
}

static void TestRateStep(void)
{
    float turn;
    assert(!RateStepTest_Poll(0U, true, false, &turn));
    assert(RateStepTest_Poll(0U, true, true, &turn) && turn == 0.0f);
    const float steps[] = {0.15f, -0.15f, 0.375f, -0.375f, 0.75f, -0.75f};
    for (unsigned i = 0; i < 6U; ++i)
    {
      uint32_t start = 500U + 2000U * i;
      assert(RateStepTest_Poll(start, false, true, &turn) && turn == steps[i]);
      assert(RateStepTest_Poll(start + 1000U, false, true, &turn) && turn == 0.0f);
    }
    assert(!RateStepTest_Poll(12500U, false, true, &turn) && turn == 0.0f);
    assert(RateStepTest_Poll(13000U, true, true, &turn));
    assert(!RateStepTest_Poll(13100U, false, false, &turn));
}

static void TestFullHeadingTune(void)
{
    HeadingTune_OutputTypeDef out;
    assert(!HeadingTune_Poll(0U, 'T', false, false, &out));
    assert(HeadingTune_Poll(0U, 'T', true, false, &out) && out.Forward == 0.0f);
    assert(HeadingTune_Poll(500U, 'H', true, false, &out) && out.Forward == 0.35f);
    assert(HeadingTune_Poll(4000U, 0U, true, false, &out) && out.Forward == -0.35f);
    assert(HeadingTune_Poll(7500U, 0U, true, false, &out) && out.Forward == 0.75f);
    assert(!HeadingTune_Poll(17000U, 0U, true, false, &out));
    assert(HeadingTune_Poll(20000U, 'H', true, false, &out));
    assert(HeadingTune_Poll(23500U, 0U, true, false, &out) && out.Turn == 0.15f);
    assert(HeadingTune_Poll(26100U, 0U, true, false, &out) && out.Turn == -0.15f);
    assert(HeadingTune_Poll(29100U, 0U, true, true, &out) && out.HeadingStepRad == 0.15f);
    assert(HeadingTune_Poll(29110U, 0U, true, true, &out) && out.HeadingStepRad == 0.0f);
    assert(HeadingTune_Poll(31400U, 0U, true, true, &out) && out.HeadingStepRad == -0.30f);
    assert(!HeadingTune_Poll(31410U, 0U, false, true, &out));
    assert(out.Forward == 0.0f && out.Turn == 0.0f && out.HeadingStepRad == 0.0f);
    puts("Chassis tuning: wheel/heading sequence, mutual exclusion, cancellation PASS");
}

int main(void)
{
    TestDriver();
    TestImu();
    TestPeriodicImu();
    TestIndependentIMU();
    TestIndependentPoll();
    TestHeadingController();
    TestReleaseBrake();
    TestRateStep();
    TestFullHeadingTune();
    return 0;
}
