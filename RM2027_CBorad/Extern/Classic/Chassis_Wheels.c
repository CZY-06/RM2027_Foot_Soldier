/**
  * @file    Chassis_Wheels.c
  * @brief   CAN2 四轮速度闭环与遥控、键盘控制仲裁。
  */
#include "Common/Uart1_Buffer.h"
#include "Classic/Chassis_Wheels.h"
#include "Board_Config.h"
#include "Remote_Control/OperatingMode.h"
#include "3508_Driver.h"
#include "OmniWheel.h"
#include "Remote_Control_test.h"
#include "Chassis_SpeedControl.h"
#include "Chassis_Brake.h"
#include "Classic/Chassis_Math.h"
#if defined(RM2027_PID_TUNE_DIAG)
#include "Rate_Step_Test.h"
#endif
#include "Common/CAN_Tx.h"
#if defined(RM2027_CHASSIS_HEADING)
#include "Imu_Heading.h"
#include "Classic/Chassis_Heading.h"
#include "spi.h"
#endif
#include <math.h>
#include <string.h>

#define CONTROL_MS      10U               /*!< 底盘轮速控制的最短更新间隔（ms）。 */
#define MAX_AGE_MS      50U               /*!< 轮速反馈及控制更新间隔的有效时限（ms）。 */
#define GIMBAL_HEADING_AGE_MS 100U        /*!< 调用者提交平移夹角快照的本地有效期，ms。 */
#define RUN_MS         500U     /* 单轮诊断持续时间，四轮驾驶按持续输入运行。 */
#define TARGET_MPS       3.80f  /*!< 键盘平移速度及遥控器满杆平移速度，m/s。 */
#define TARGET_MANUAL_YAW_RADPS 4.00f /* 键盘/遥控手动满杆旋转速度，rad/s。 */
#define TARGET_SPIN_RADPS 3.00f /* B 上位小陀螺固定自转给定，rad/s。 */
#define CLASSIC_MAX_TARGET_RPM 6500.0f /*!< 四轮目标转子 rpm 上限，小陀螺优先分配旋转，其余组合同比缩放。 */
#define SINGLE_WHEEL_CURRENT 900.0f  /* 保留的单轮诊断给定，正式驾驶使用独立速度 PI。 */

#define VOFA_CHANNEL_COUNT 14U            /*!< VOFA 波形输出每组采样包含的通道数。 */
#define VOFA_SAMPLE_MS     10U            /*!< VOFA 波形采样的最短间隔（ms）。 */
#define VOFA_MOTOR_INDEX    0U  /* 0 右前，1 左前，2 左后，3 右后。 */

_Static_assert(sizeof(float) == 4U, "JustFloat requires 32-bit float");
_Static_assert(VOFA_MOTOR_INDEX < 4U, "Invalid wheel index");

volatile Classic_StatusTypeDef classic_status;
volatile uint8_t classic_request;

static CAN_HandleTypeDef *testCAN;
static M3508_HandleTypeDef wheels[4];
static Chassis_SpeedControl_HandleTypeDef speedControllers[4];
static uint32_t lastPoll;
static uint32_t startTick;
static TestCAN_TxTypeDef wheelTx;
static uint8_t txTracked;
static uint8_t stopPending;
static Chassis_BrakeTypeDef brake;
static Chassis_GimbalHeadingSource gimbalHeadingSource;
static float gimbalRelativeHeadingRad;
static uint32_t gimbalHeadingTick;
#if defined(RM2027_CHASSIS_HEADING)
static Imu_Heading_Handle imuHeading;
static Chassis_Heading_Handle headingControl;
static uint8_t imuInitialized;
static uint8_t headingInitialized;
#endif

/** @brief 控制入口每轮提交已校验的新鲜夹角及来源。 */
void Classic_SetGimbalRelativeHeading(Chassis_GimbalHeadingSource source, float relativeHeadingRad)
{
  bool valid = (source == CHASSIS_GIMBAL_HEADING_ENCODER || source == CHASSIS_GIMBAL_HEADING_DUAL_IMU) &&
      isfinite(relativeHeadingRad);
  gimbalHeadingSource = valid ? source : CHASSIS_GIMBAL_HEADING_NONE;
  gimbalRelativeHeadingRad = valid ? remainderf(relativeHeadingRad, 6.28318530718f) : 0.0f;
  gimbalHeadingTick = HAL_GetTick();
}

/* ID 顺序：右前、左前、左后、右后。正转对应逆时针切向为 +1。 */
static const int8_t wheelDirection[4] = {1, 1, 1, 1};
bool Classic_TestKeyboardOverride(void)
{
  return LowerControl_Read()->Source != CONTROL_RADIO || classic_status.ActiveID != 0U;
}

/* 遥控和键盘共用同一份车体请求，平移保持原有合成限幅。 */
static ChassisVelocity_TypeDef RemoteVelocity(const Lower_ControlTypeDef *control)
{
  float forward = control->Forward;
  float left = control->Left;
  float norm = sqrtf(forward * forward + left * left);
  if (norm > 1.0f)
  {
    forward /= norm;
    left /= norm;
  }
  if (control->Spin && control->Source == CONTROL_RADIO &&
      gimbalHeadingSource != CHASSIS_GIMBAL_HEADING_NONE &&
      HAL_GetTick() - gimbalHeadingTick < GIMBAL_HEADING_AGE_MS)
  {
    Chassis_RotateTranslation(gimbalRelativeHeadingRad, &forward, &left);
    classic_status.TranslationHeadingSource = gimbalHeadingSource;
    classic_status.GimbalRelativeHeadingRad = gimbalRelativeHeadingRad;
  }
  float yawRadps = control->Spin ? TARGET_SPIN_RADPS : control->Turn * TARGET_MANUAL_YAW_RADPS;
  return (ChassisVelocity_TypeDef){forward * TARGET_MPS, left * TARGET_MPS, yawRadps};
}

#if defined(RM2027_CHASSIS_HEADING)
static void UpdateHeadingStatus(const Chassis_Heading_Handle *heading,
                                const Imu_Heading_Status *status, bool healthy)
{
  classic_status.ImuReady = healthy ? 1U : 0U;
  classic_status.ImuCalibrated = status->Calibrated ? 1U : 0U;
  classic_status.ImuFallback = heading->Branch == CHASSIS_HEADING_FALLBACK ? 1U : 0U;
  classic_status.HeadingBranch = (uint8_t)heading->Branch;
  classic_status.ImuAccelId = status->AccelId;
  classic_status.ImuGyroId = status->GyroId;
  classic_status.ImuDeviceErrorMask = status->ErrorMask;
  classic_status.ImuSamples = status->Samples;
  classic_status.ImuSampleErrors = status->SampleErrors;
  classic_status.ImuGaps = status->Gaps;
  classic_status.ImuCalibrationRestarts = status->CalibrationRestarts;
  classic_status.ImuIntervalUs = status->IntervalUs;
  classic_status.ImuJitterUs = status->JitterUs;
  classic_status.ImuRateHz = status->RateHz;
  classic_status.HeadingRecaptures = heading->Recaptures;
  classic_status.HeadingFaults = heading->Faults;
  classic_status.ImuHeadingRad = status->HeadingRad;
  classic_status.TargetHeadingRad = heading->TargetHeadingRad;
  classic_status.YawRateRadps = heading->MeasuredRateRadps;
  classic_status.TargetYawRateRadps = heading->TargetRateRadps;
  classic_status.CommandYawRateRadps = heading->CommandRateRadps;
  for (unsigned axis = 0U; axis < 3U; ++axis)
  {
    classic_status.ImuGyroRadps[axis] = status->GyroRadps[axis];
    classic_status.ImuGyroRawRadps[axis] = status->GyroRawRadps[axis];
    classic_status.ImuGyroBiasRadps[axis] = status->GyroBiasRadps[axis];
    classic_status.ImuAccelMps2[axis] = status->AccelMps2[axis];
  }
}
#endif

/**
  * @brief  建立 ID 1 至 4 的底盘实例并监听标准数据帧 0x201 至 0x204。
  * @param  can 已执行 MX_CAN2_Init 的 CAN2 句柄。
  * @retval HAL_OK 初始化完成，其他值表示配置失败。
  */
HAL_StatusTypeDef Classic_TestInit(CAN_HandleTypeDef *can)
{
  if (can == NULL || testCAN != NULL)
  {
    return HAL_ERROR;
  }
  Chassis_SpeedControl_InitTypeDef Chassis_SpeedControl_InitStructure;
  Chassis_SpeedControl_StructInit(&Chassis_SpeedControl_InitStructure);
  for (uint8_t i = 0; i < 4U; i++)
  {
    M3508_InitTypeDef M3508_InitStructure = {.CAN = can, .MotorID = i + 1U};
    if (M3508_Init(&wheels[i], &M3508_InitStructure) != HAL_OK ||
        !Chassis_SpeedControl_Init(&speedControllers[i], &Chassis_SpeedControl_InitStructure))
    {
      return HAL_ERROR;
    }
  }

  /* 16 位列表过滤，每个 bank 可放四个标准数据帧 ID。 */
  CAN_FilterTypeDef f = {0};
  f.FilterScale = CAN_FILTERSCALE_16BIT;
  f.FilterMode = CAN_FILTERMODE_IDLIST;
  f.FilterFIFOAssignment = CAN_FILTER_FIFO0;
  f.FilterActivation = ENABLE;
  f.FilterBank = 14U;
  f.SlaveStartFilterBank = 14U;
  f.FilterIdHigh = wheels[0].FeedbackID << 5;
  f.FilterIdLow = wheels[1].FeedbackID << 5;
  f.FilterMaskIdHigh = wheels[2].FeedbackID << 5;
  f.FilterMaskIdLow = wheels[3].FeedbackID << 5;
  if (HAL_CAN_ConfigFilter(can, &f) != HAL_OK)
  {
    return HAL_ERROR;
  }
#if defined(RM2027_CHASSIS_HEADING)
  Imu_Heading_InitTypeDef imuConfig;
  Imu_Heading_StructInit(&imuConfig);
  imuConfig.Spi = &hspi1;
  imuInitialized = Imu_Heading_InitConfigured(&imuHeading, &imuConfig) ? 1U : 0U;
  Chassis_Heading_Config headingConfig;
  Chassis_Heading_StructInit(&headingConfig);
  headingInitialized = Chassis_Heading_Init(&headingControl, &headingConfig) ? 1U : 0U;
#endif
  testCAN = can;
  return HAL_OK;
}

/** @brief 保存四轮反馈，调用前已确认帧类型与长度。 */
void Classic_ParseFeedback(const CAN_RxHeaderTypeDef *header, const uint8_t data[8])
{
  if (header->IDE == CAN_ID_STD && header->RTR == CAN_RTR_DATA && header->DLC == 8U &&
      header->StdId >= 0x201U && header->StdId <= 0x204U)
  {
    volatile Classic_FeedbackTypeDef *fb = &classic_status.Feedback[header->StdId - 0x201U];
    fb->RotorAngle = ((uint16_t)data[0] << 8) | data[1];
    fb->RotorRPM = (int16_t)(((uint16_t)data[2] << 8) | data[3]);
    fb->CurrentRaw = (int16_t)(((uint16_t)data[4] << 8) | data[5]);
    fb->LastTick = HAL_GetTick();
    fb->Frames++;
  }
}

/* 发送层保存底盘邮箱的完成结果，用于确认停车。 */
static void ObserveTxResults(void)
{
  TestCAN_TxPoll();
  if (txTracked && !wheelTx.Pending)
  {
    uint32_t flags = wheelTx.Flags;
    if (flags & CAN_TSR_TXOK0) classic_status.TxOK++;
    if (flags & CAN_TSR_ALST0) classic_status.TxArbitrationLost++;
    if (flags & CAN_TSR_TERR0) classic_status.TxBusError++;
    txTracked = 0U;
  }
}

/** @brief 按电调 ID 顺序写入四轮电流给定。 */
static HAL_StatusTypeDef SendGroup(const int16_t current[4])
{
  CAN_TxHeaderTypeDef header = {.StdId = wheels[0].CommandID, .IDE = CAN_ID_STD,
                                 .RTR = CAN_RTR_DATA, .DLC = 8U};
  uint8_t data[8] = {0};
  for (uint8_t i = 0U; i < 4U; i++)
  {
    uint8_t offset = wheels[i].CommandOffset;
    data[offset] = (uint16_t)current[i] >> 8;
    data[offset + 1U] = (uint8_t)current[i];
  }
  HAL_StatusTypeDef status = TestCAN_Send(testCAN, &header, data, &wheelTx);
  if (status == HAL_OK)
  {
    for (uint8_t i = 0U; i < 4U; i++) classic_status.QueuedCurrent[i] = current[i];
    txTracked = 1U;
    classic_status.TxQueued++;
  }
  else if (status != HAL_BUSY)
  {
    classic_status.TxFailed++;
  }
  return status;
}

/** @brief 控制任务运行四轮速度闭环，断反馈后发送零电流。 */
void Classic_TestPoll(void)
{
  if (testCAN == NULL) return;
#if defined(RM2027_CHASSIS_HEADING)
  /* 1 ms 控制任务每次采样，四轮速度环继续按内部 10 ms 周期更新。 */
  if (imuInitialized)
  {
    Imu_Heading_PollPeriodic(&imuHeading);
  }
#endif
  ObserveTxResults();
  const Lower_ControlTypeDef *control = LowerControl_Read();
  if (!LowerMode_Allows(LOWER_CHASSIS) && wheelTx.Pending && !stopPending) TestCAN_Abort(&wheelTx);
  if (HAL_GetTick() - lastPoll < CONTROL_MS)
  {
    return;
  }
  int16_t rpm[4];
  classic_status.TranslationHeadingSource = CHASSIS_GIMBAL_HEADING_NONE;
  classic_status.GimbalRelativeHeadingRad = 0.0f;
  int16_t feedbackCurrent[4];
  uint8_t online = 0U;
  uint32_t mask = __get_PRIMASK();
  __disable_irq();
  uint32_t now = HAL_GetTick();
  uint8_t request = classic_request;
  classic_request = 0U;
  for (uint8_t i = 0; i < 4U; i++)
  {
    rpm[i] = classic_status.Feedback[i].RotorRPM;
    feedbackCurrent[i] = classic_status.Feedback[i].CurrentRaw;
    if (classic_status.Feedback[i].Frames != 0U &&
        now - classic_status.Feedback[i].LastTick <= MAX_AGE_MS)
    {
      online |= 1U << i;
    }
  }
  __set_PRIMASK(mask);

  uint32_t elapsed = now - lastPoll;
  lastPoll = now;
  classic_status.OnlineMask = online;
  classic_status.CanESR = testCAN->Instance->ESR;
  const float metresPerRotorRPM = 6.28318531f * CLASSIC_WHEEL_RADIUS_M / (60.0f * CLASSIC_REDUCTION);
  for (uint8_t i = 0; i < 4U; i++)
  {
    classic_status.WheelMps[i] = rpm[i] * metresPerRotorRPM;
  }

  Classic_ControlSource previous = classic_status.Source;
  /* 连同结束时的最后一份采样保存峰值，测试结束后仍可从网页读取。 */
  if (previous == CLASSIC_SINGLE_WHEEL)
  {
    uint8_t index = classic_status.SingleTest.MotorID - 1U;
    int speed = rpm[index];
    int current = feedbackCurrent[index];
    uint32_t absoluteSpeed = speed < 0 ? (uint32_t)-speed : (uint32_t)speed;
    uint32_t absoluteCurrent = current < 0 ? (uint32_t)-current : (uint32_t)current;
    if (absoluteSpeed > classic_status.SingleTest.PeakRPM)
    {
      classic_status.SingleTest.PeakRPM = absoluteSpeed;
    }
    if (absoluteCurrent > classic_status.SingleTest.PeakCurrent)
    {
      classic_status.SingleTest.PeakCurrent = absoluteCurrent;
    }
  }
  bool unhealthy = elapsed > MAX_AGE_MS || (online & 0x0FU) != 0x0FU;
  if (LowerControl_TakeWheelTest() && request == 0U) request = 1U;
  bool halt = !LowerMode_Allows(LOWER_CHASSIS) || unhealthy || request == 255U;
  if (halt && control->Key) LowerControl_CancelKey();
  uint8_t serialKey = control->Key;
  classic_status.KeyboardKey = serialKey;
  classic_status.KeyboardWaitingForRelease = control->WaitKey;
  classic_status.KeyboardLastRx = control->LastKey;
  classic_status.KeyboardRxCount = control->KeyCount;
  classic_status.KeyboardRxErrors = control->KeyErrors;
  if (halt || control->Source != CONTROL_KEYBOARD || serialKey || now - startTick >= RUN_MS)
  {
    classic_status.ActiveID = 0U;
  }
  if (request >= 1U && request <= 4U && control->Source == CONTROL_KEYBOARD && !halt && !serialKey &&
      previous == CLASSIC_IDLE && !classic_status.Stopping)
  {
    classic_status.ActiveID = request;
    startTick = now;
    classic_status.SingleTest.Count++;
    classic_status.SingleTest.MotorID = request;
    classic_status.SingleTest.GivenCurrent = 0;
    classic_status.SingleTest.PeakRPM = 0U;
    classic_status.SingleTest.PeakCurrent = 0U;
    classic_status.SingleTest.QueuedFrames = 0U;
  }
  else if (request != 0U && request != 255U)
  {
    classic_status.Rejected++;
  }

  RemoteControlTest_InputTypeDef rc;
  bool rcOnline = RemoteControlTest_Read(&rc);
  classic_status.RemoteOnline = rcOnline;
  ChassisVelocity_TypeDef velocity = {0};
  Classic_ControlSource source = CLASSIC_IDLE;
  /* 正常回中停车保留遥控资格，允许快速跨过中位后继续响应。 */
  if (halt || !rcOnline || control->Source != CONTROL_RADIO || serialKey ||
      classic_status.ActiveID || previous == CLASSIC_KEYBOARD || previous == CLASSIC_SINGLE_WHEEL)
  {
    if (classic_status.RemoteArmed)
    {
      classic_status.RemoteDisarms++;
      classic_status.LastDisarm = (!rcOnline ? 1U : 0U) |
          ((online & 0x0FU) != 0x0FU ? 2U : 0U) |
          (elapsed > MAX_AGE_MS ? 4U : 0U) |
          ((control->Stop || serialKey || previous == CLASSIC_KEYBOARD) ? 8U : 0U) |
          (request == 255U ? 16U : 0U) |
          ((classic_status.ActiveID || previous == CLASSIC_SINGLE_WHEEL) ? 32U : 0U);
    }
    classic_status.RemoteArmed = 0U;
  }
  if (!halt && !classic_status.Stopping)
  {
    if (serialKey)
    {
      source = CLASSIC_KEYBOARD;
      velocity = RemoteVelocity(control);
    }
    else if (classic_status.ActiveID)
    {
      source = CLASSIC_SINGLE_WHEEL;
    }
    else if (control->Source == CONTROL_RADIO && rcOnline && previous != CLASSIC_KEYBOARD && previous != CLASSIC_SINGLE_WHEEL)
    {
      ChassisVelocity_TypeDef remote = RemoteVelocity(control);
      if (rc.Forward == 0.0f && rc.Left == 0.0f && rc.Turn == 0.0f)
      {
        classic_status.RemoteArmed = 1U;
      }
      if (classic_status.RemoteArmed && (remote.ForwardMps != 0.0f ||
          remote.LeftMps != 0.0f || remote.YawRadps != 0.0f))
      {
        source = CLASSIC_REMOTE;
        velocity = remote;
      }
    }
  }
#if defined(RM2027_PID_TUNE_DIAG)
  bool centred = !control->Spin && control->Forward == 0.0f && control->Left == 0.0f &&
      control->Turn == 0.0f && rc.Pitch == 0.0f;
  bool canTest = !halt && !classic_status.Stopping && !brake.Active && rcOnline &&
      control->Source == CONTROL_RADIO && classic_status.RemoteArmed && centred &&
      headingInitialized && imuInitialized && Imu_Heading_IsHealthy(&imuHeading);
  HeadingTune_OutputTypeDef tune;
  bool rateTest = HeadingTune_Poll(now, LowerControl_TakeTuneKey(), canTest,
      headingControl.Branch == CHASSIS_HEADING_HOLD, &tune);
  if (rateTest)
  {
    source = CLASSIC_REMOTE;
    velocity = (ChassisVelocity_TypeDef){tune.Forward * TARGET_MPS, 0.0f, tune.Turn * TARGET_MANUAL_YAW_RADPS};
  }
#endif
  /* 松杆时保留遥控来源用来发送制动帧，失权或失联直接进入零电流路径。 */
  bool allowBrake = previous == CLASSIC_REMOTE && source == CLASSIC_IDLE &&
      classic_status.RemoteArmed && rcOnline && !halt && !classic_status.Stopping;
  if (Chassis_BrakeUpdate(&brake, allowBrake, rpm, now)) source = CLASSIC_REMOTE;
  classic_status.Braking = brake.Active;
  if (previous != CLASSIC_IDLE && source == CLASSIC_IDLE)
  {
    classic_status.Stopping = 1U;
  }
  float intentYaw = velocity.YawRadps;
#if defined(RM2027_CHASSIS_HEADING)
  if (source != previous && headingInitialized)
  {
    Chassis_Heading_Reset(&headingControl);
  }
  if (headingInitialized)
  {
    bool imuHealthy = imuInitialized != 0U && Imu_Heading_IsHealthy(&imuHeading);
#if defined(RM2027_CHASSIS_HEADING_DIAG_ONLY)
    /* 只记录 IMU 与诊断，保持原有开环遥控底盘控制，不进入航向闭环。 */
    bool headingActive = false;
#else
    bool headingActive = !halt && !classic_status.Stopping && !brake.Active &&
        (source == CLASSIC_REMOTE || source == CLASSIC_KEYBOARD);
#endif
    if (headingActive)
    {
      float manualTurn = control->Turn;
#if defined(RM2027_PID_TUNE_DIAG)
      if (rateTest)
      {
        manualTurn = tune.Turn;
        headingControl.TargetHeadingRad += tune.HeadingStepRad;
      }
#endif
      velocity.YawRadps = Chassis_Heading_Update(&headingControl, true, control->Spin,
          manualTurn, intentYaw, imuHealthy, imuHeading.Status.HeadingRad,
          imuHeading.Status.YawRateRadps, elapsed * 0.001f);
    }
    else
    {
      (void)Chassis_Heading_Update(&headingControl, false, false, 0.0f, 0.0f,
          imuHealthy, imuHeading.Status.HeadingRad, imuHeading.Status.YawRateRadps,
          elapsed * 0.001f);
    }
    UpdateHeadingStatus(&headingControl, &imuHeading.Status, imuHealthy);
  }
#endif
  classic_status.IntentYawRadps = intentYaw;
  classic_status.Source = source;
  classic_status.ForwardMps = velocity.ForwardMps;
  classic_status.LeftMps = velocity.LeftMps;
  classic_status.YawRadps = velocity.YawRadps;
  classic_status.TargetScale = 1.0f;
  classic_status.TargetSaturated = 0U;

  for (uint8_t i = 0U; i < 4U; i++)
  {
    classic_status.TargetRPM[i] = 0.0f;
    if (source != previous || classic_status.Stopping ||
        source == CLASSIC_IDLE || source == CLASSIC_SINGLE_WHEEL)
    {
      Chassis_SpeedControl_Reset(&speedControllers[i]);
    }
  }
  int16_t current[4] = {0};
  if (classic_status.Stopping)
  {
    /* HAL 自动重发已关闭。三份独立的零给定降低单帧丢失影响。 */
    static uint8_t zeroCount;
    if (stopPending && wheelTx.Pending)
    {
      return;
    }
    if (stopPending)
    {
      stopPending = 0U;
      if (wheelTx.Flags & CAN_TSR_TXOK0)
      {
        zeroCount++;
      }
    }
    if (zeroCount >= 3U)
    {
      zeroCount = 0U;
      classic_status.Stopping = 0U;
    }
    else if (SendGroup(current) == HAL_OK)
    {
      stopPending = 1U;
    }
  }
  else if (source != CLASSIC_IDLE)
  {
    WheelSpeed_TypeDef speeds;
    static const OmniWheel_InitTypeDef geometry = {
      .WheelRadiusM = CLASSIC_WHEEL_RADIUS_M, .CentreDistanceM = CLASSIC_CENTRE_RADIUS_M
    };
    bool group = source != CLASSIC_SINGLE_WHEEL;
    if (group && !OmniWheel_Inverse(&geometry, &velocity, &speeds))
    {
      classic_status.Stopping = 1U;
      LowerControl_CancelKey();
      for (uint8_t i = 0U; i < 4U; i++)
      {
        Chassis_SpeedControl_Reset(&speedControllers[i]);
      }
      return;
    }
    float targetRPM[4] = {0};
    if (group)
    {
      if (control->Spin && source == CLASSIC_REMOTE)
      {
        float translationScale = 1.0f;
        uint8_t saturated = 0U;
        if (!Chassis_MixOmniTargets(&geometry, velocity.ForwardMps, velocity.LeftMps,
                                    velocity.YawRadps, CLASSIC_REDUCTION, CLASSIC_MAX_TARGET_RPM,
                                    targetRPM, &translationScale, &saturated))
        {
          classic_status.Stopping = 1U;
          LowerControl_CancelKey();
          for (uint8_t i = 0U; i < 4U; i++) Chassis_SpeedControl_Reset(&speedControllers[i]);
          return;
        }
        classic_status.TargetScale = translationScale;
        classic_status.TargetSaturated = saturated != 0U;
        for (uint8_t i = 0U; i < 4U; i++) targetRPM[i] *= wheelDirection[i];
      }
      else
      {
        float peakRPM = 0.0f;
        for (uint8_t i = 0U; i < 4U; i++)
        {
          /* 轮缘速度经减速比换算为转子 rpm。 */
          float mps = wheelDirection[i] * speeds.Radps[i] * CLASSIC_WHEEL_RADIUS_M;
          targetRPM[i] = mps / metresPerRotorRPM;
          float magnitude = fabsf(targetRPM[i]);
          if (magnitude > peakRPM)
          {
            peakRPM = magnitude;
          }
        }
        if (peakRPM > CLASSIC_MAX_TARGET_RPM)
        {
          float scale = CLASSIC_MAX_TARGET_RPM / peakRPM;
          classic_status.TargetScale = scale;
          classic_status.TargetSaturated = 1U;
          for (uint8_t i = 0U; i < 4U; i++)
          {
            targetRPM[i] *= scale;
          }
        }
      }
      for (uint8_t i = 0U; i < 4U; i++)
      {
        classic_status.TargetRPM[i] = targetRPM[i];
      }
    }
    for (uint8_t i = 0U; i < 4U; i++)
    {
      if (!group && classic_status.ActiveID != i + 1U) continue;
      float given;
      if (brake.Active)
      {
        Chassis_SpeedControl_Reset(&speedControllers[i]);
        given = Chassis_BrakeCurrent(rpm[i]);
      }
      else if (group)
      {
        /* 每个轮子使用独立 PI 状态。 */
        given = Chassis_SpeedControl_Update(&speedControllers[i], targetRPM[i], rpm[i], elapsed * 0.001f);
      }
      else
      {
        /* 固定电流用于记录从静止起转的最小给定，不依赖当前转速。 */
        given = SINGLE_WHEEL_CURRENT;
      }
      float limit = speedControllers[i].Init.CurrentLimit;
      if (given >= limit || given <= -limit)
      {
        classic_status.CurrentLimitHits[i]++;
      }
      if (given > limit) given = limit;
      if (given < -limit) given = -limit;
      current[i] = (int16_t)given;
    }
    HAL_StatusTypeDef transmitResult = SendGroup(current);
    if (transmitResult != HAL_OK)
    {
      if (transmitResult == HAL_BUSY) return;
      classic_status.ActiveID = 0U;
      classic_status.KeyboardKey = 0U;
      LowerControl_CancelKey();
      classic_status.Stopping = 1U;
      for (uint8_t i = 0U; i < 4U; i++)
      {
        Chassis_SpeedControl_Reset(&speedControllers[i]);
      }
    }
    else if (group)
    {
      /* 回传最终提交的整数给定，后续功率分配也在此处接入外部抗饱和。 */
      for (uint8_t i = 0U; i < 4U; i++)
      {
        (void)Chassis_SpeedControl_ApplyOutputFeedback(&speedControllers[i], current[i],
                                                     elapsed * 0.001f);
      }
    }
    else
    {
      classic_status.SingleTest.GivenCurrent = current[classic_status.ActiveID - 1U];
      classic_status.SingleTest.QueuedFrames++;
    }
  }
}

/**
  * @brief  诊断任务采样所选轮位的 JustFloat 波形并整帧入队。
  * @note   USART1 TX 由公共缓冲 IRQ 负责，采样间隔为 10 ms。
  */
void Classic_VofaPoll(void)
{
  static uint8_t frame[VOFA_CHANNEL_COUNT * sizeof(float) + 4U];
  static uint32_t lastSampleTick;
  static uint32_t sampleNumber;

  if (testCAN == NULL)
  {
    return;
  }


  uint32_t now = HAL_GetTick();
  if (now - lastSampleTick < VOFA_SAMPLE_MS)
  {
    return;
  }
  lastSampleTick = now;

  const unsigned index = VOFA_MOTOR_INDEX;
  float channel[VOFA_CHANNEL_COUNT];
  uint32_t mask = __get_PRIMASK();
  __disable_irq();
  channel[0] = (float)now * 0.001f;
  channel[1] = classic_status.TargetRPM[index];
  channel[2] = classic_status.Feedback[index].RotorRPM;
  channel[3] = channel[1] - channel[2];
  channel[4] = speedControllers[index].PID.Proportional;
  channel[5] = speedControllers[index].PID.Integral;
  channel[6] = speedControllers[index].PID.Derivative;
  channel[7] = speedControllers[index].PID.Output;
  channel[8] = classic_status.QueuedCurrent[index];
  channel[9] = classic_status.Feedback[index].CurrentRaw;
  channel[10] = (float)classic_status.Source;
  channel[11] = (float)classic_status.OnlineMask;
  channel[12] = (float)classic_status.Stopping;
  channel[13] = (float)sampleNumber++;
  __set_PRIMASK(mask);

  memcpy(frame, channel, sizeof(channel));
  const uint8_t tail[4] = {0x00U, 0x00U, 0x80U, 0x7FU};
  memcpy(frame + sizeof(channel), tail, sizeof(tail));
  (void)Uart1_Buffer_Write(frame, sizeof(frame));
}
