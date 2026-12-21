/**
  * @file    Imu_Heading.h
  * @brief   BMI088 1 kHz 采样、静止零偏标定和相对航向积分。
  */
#ifndef RM2027_IMU_HEADING_H
#define RM2027_IMU_HEADING_H             /*!< 防止重复包含 Imu_Heading.h。 */

#include "BMI088.h"
#include "IMU.h"
#include <stdbool.h>
#include <stdint.h>

/* C 板 BMI088 安装方向配置：板载 Z 轴朝上时默认轴 2、符号 +1。 */
#ifndef RM2027_IMU_YAW_AXIS
#define RM2027_IMU_YAW_AXIS 2U          /*!< 用作车体竖直轴角速度的陀螺仪轴号：0=X，1=Y，2=Z。 */
#endif
#ifndef RM2027_IMU_YAW_SIGN
#define RM2027_IMU_YAW_SIGN 1.0f        /*!< 陀螺仪轴到车体逆时针正方向的符号，实车确认后填 1 或 -1。 */
#endif

#define IMU_SAMPLE_PERIOD_US 1000U      /*!< 目标采样间隔，1 kHz。 */
#define IMU_FRESH_TIMEOUT_MS 20U        /*!< 无有效样本超过此值判定 IMU 超时，ms。 */

typedef enum
{
  IMU_HEADING_NOT_INIT = 0,             /*!< 未初始化。 */
  IMU_HEADING_INIT_ERROR,               /*!< 芯片识别或配置失败。 */
  IMU_HEADING_CALIBRATING,              /*!< 静止零偏采样中。 */
  IMU_HEADING_READY                     /*!< 已完成零偏标定。 */
} Imu_Heading_State;

typedef struct
{
  BMI088_HandleTypeDef Device;          /*!< SPI 设备句柄。 */
  Imu_Heading_State State;              /*!< 当前状态。 */
  bool Calibrated;                      /*!< 零偏已完成标定。 */
  bool Healthy;                         /*!< 已标定且最近 20 ms 内取得有效样本。 */
  bool SampleValid;                     /*!< 最近一次采样通过芯片 ID 检查。 */
  uint16_t AccelId;                     /*!< 读回的加速度计芯片 ID。 */
  uint16_t GyroId;                      /*!< 读回的陀螺仪芯片 ID。 */
  uint32_t ErrorMask;                   /*!< 设备错误位。 */
  float GyroRawRadps[3];                /*!< 最近一帧三轴原始角速度，rad/s。 */
  float GyroRadps[3];                   /*!< 减零偏后的三轴角速度，rad/s。 */
  float GyroBiasRadps[3];               /*!< 静止零偏，rad/s。 */
  float YawRateRadps;                   /*!< 映射到车体竖直轴并带符号的角速度，rad/s。 */
  float HeadingRad;                     /*!< 连续累计的相对航向，rad，逆时针为正。 */
  float AccelMps2[3];                   /*!< 最近一帧三轴加速度，m/s²。 */
  uint32_t Samples;                     /*!< 有效采样总数。 */
  uint32_t SampleErrors;                /*!< SPI 或芯片 ID 检查失败次数。 */
  uint32_t Gaps;                        /*!< 超过 20 ms 的采样间隔次数。 */
  uint32_t CalibrationRestarts;         /*!< 静止窗口因抖动或异常重开的次数。 */
  uint32_t LastSampleTickMs;            /*!< 最近有效样本的 HAL tick。 */
  uint64_t LastSampleUs;                /*!< 最近有效样本的采样时间戳，µs。 */
  uint32_t IntervalUs;                  /*!< 最近两次有效采样的实际间隔，µs。 */
  uint32_t MinIntervalUs;               /*!< 最近统计窗口内最小间隔，µs。 */
  uint32_t MaxIntervalUs;               /*!< 最近统计窗口内最大间隔，µs。 */
  uint32_t JitterUs;                    /*!< 最近统计窗口内相对 1000 µs 的最大绝对偏差，µs。 */
  uint32_t RateHz;                      /*!< 最近 1 s 窗口的实测采样率，Hz。 */
  uint32_t AccelSamples;                /*!< 有效加速度采样数。 */
} Imu_Heading_Status;

typedef struct
{
  IMU_InitTypeDef Estimate;               /*!< 模块的轴、方向和估计器参数。 */
  SPI_HandleTypeDef *Spi;
  GPIO_TypeDef *AccelCsPort, *GyroCsPort;
  uint16_t AccelCsPin, GyroCsPin;
  uint32_t SamplePeriodUs, FreshTimeoutMs;
  uint32_t AccelDivider;                  /*!< 每多少个有效陀螺样本读取一次加速度。 */
} Imu_Heading_InitTypeDef;

typedef struct
{
  Imu_Heading_Status Status;
  Imu_Heading_InitTypeDef Init;
  IMU_HandleTypeDef Estimate;
  uint64_t LastAttemptUs, RateWindowStartUs, StatWindowStartUs;
  uint64_t LastFailureUs;                 /*!< 周期采样失败后的重试时间基准，µs。 */
  uint32_t RateWindowCount, AccelCount;
  bool Attempted, StatWindowStarted;
} Imu_Heading_Handle;

void Imu_Heading_StructInit(Imu_Heading_InitTypeDef *init);
bool Imu_Heading_InitConfigured(Imu_Heading_Handle *handle, const Imu_Heading_InitTypeDef *init);
bool Imu_Heading_Init(Imu_Heading_Handle *handle, SPI_HandleTypeDef *spi);
void Imu_Heading_Poll(Imu_Heading_Handle *handle);
void Imu_Heading_PollPeriodic(Imu_Heading_Handle *handle);
bool Imu_Heading_IsHealthy(Imu_Heading_Handle *handle);
float Imu_Heading_WrapRad(float angleRad);
#endif
