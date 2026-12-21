/**
  * @file    Yaw_Axis.c
  * @brief   Yaw 软件相对角外环与 MIT 速度控制，管理回中接管和反馈失效。
  */
#include "Gimbal/Yaw_Axis.h"
#include "DM_J4310_2EC_Driver.h"
#include "Common/CAN_Tx.h"
#include "Remote_Control_test.h"
#include "Board_Config.h"
#include "Remote_Control/OperatingMode.h"
#include <math.h>
#include <string.h>

#define YAW_MAX_RADPS         4.80f       /*!< 同事整车版的输出轴相对角速度上限，rad/s。 */
#define YAW_REL_POSITION_KP  10.0f        /*!< 相对位置误差 rad 到修正角速度 rad/s 的比例增益。 */
#define YAW_JOINT_FORWARD_RAD 8.413252f   /*!< 同事机械正前方编码标定，raw=54822、PMAX=12.5，rad。 */
#define YAW_FORWARD_TOLERANCE_RAD 0.0025f /*!< 机械回正到位容差，rad。 */
#define YAW_FORWARD_KI 20.0f             /*!< 机械回正积分增益，将 rad·s 积分转换为 rad/s。 */
#define YAW_FORWARD_INTEGRAL_LIMIT 0.25f /*!< 回正积分速度贡献绝对值上限，rad/s。 */
#define YAW_SPIN_HEADING_KP 8.0f         /*!< 世界航向误差到修正角速度的比例，1/s。 */
#define YAW_SPIN_HEADING_KD 0.5f         /*!< 上板实测世界角速度的阻尼系数。 */
#define YAW_SPIN_MAX_WORLD_RATE 3.0f     /*!< 世界航向修正速度绝对值上限，rad/s。 */
#define YAW_SPIN_TAIL_MS 1500U          /*!< 退出小陀螺后保持世界航向的最长延续时间，ms。 */
#define YAW_SPIN_TAIL_RATE 0.12f        /*!< 退出后实测底盘角速度低于此值时结束延续，rad/s。 */
#define YAW_HEADING_FRESH_MS 200U        /*!< 外部姿态快照的本地有效期，ms。 */
#define YAW_VELOCITY_TORQUE_FF 0.25f      /*!< 目标速度到前馈转矩的比例，N·m/(rad/s)。 */
#define YAW_VELOCITY_TORQUE_MAX 3.0f      /*!< 速度前馈转矩绝对值上限，N·m，同时受 TMAX 限制。 */
#define YAW_DIRECTION        1.0f        /*!< 右杆输入到电机相对角正方向，反向时取 -1。 */
#define YAW_SEND_MS           10U         /*!< Yaw 控制帧的最短发送间隔（ms）。 */
#define YAW_FEEDBACK_MS      100U         /*!< Yaw 反馈和控制更新的有效时限（ms）。 */
#define YAW_ENABLE_MS        200U         /*!< 发出使能命令后等待 Yaw 电机确认的时限（ms）。 */
#define YAW_PARAMETER_MS     100U         /*!< 读取 Yaw 电机参数的最短请求间隔（ms）。 */
#define YAW_MIT_KD           5.0f        /*!< MIT 速度反馈增益，位置项 Kp 固定为零。 */
#define YAW_MODE_REGISTER   0x0AU         /*!< 达妙电机控制模式寄存器地址。 */
#define YAW_PMAX_REGISTER   0x15U         /*!< MIT 位置映射量程 PMAX 的寄存器地址。 */
#define YAW_VMAX_REGISTER   0x16U         /*!< MIT 速度映射量程 VMAX 的寄存器地址。 */
#define YAW_TMAX_REGISTER   0x17U         /*!< MIT 转矩映射量程 TMAX 的寄存器地址。 */

volatile Gimbal_YawStatusTypeDef gimbal_yaw_status;

static DMJ4310_HandleTypeDef yawMotor;
static TestCAN_TxTypeDef yawTx;
static uint32_t lastSendTick;
static uint32_t lastPollTick;
static uint32_t enableTick;
static uint8_t txTracked;
static uint8_t lastSpecial;
static Gimbal_YawPhase sentPhase;
static uint32_t lastParameterTick;
static uint32_t lastSetpointTick;
static float relativePositionRad, relativeTargetRad, lastRawAngleRad;
static float relativePositionMax;
static float absolutePositionRad;
static bool relativeValid;
static bool forwardRequest;
static float forwardIntegralRadps;
static bool externalHeadingValid, spinHoldActive, spinTailActive;
static uint32_t externalHeadingTick, spinTailTick;
static float externalHeadingRad, externalYawRateRadps, externalBodyRateRadps;
static float spinTargetHeadingRad;
static const uint8_t parameterRegisters[] = {
  YAW_MODE_REGISTER, YAW_PMAX_REGISTER, YAW_VMAX_REGISTER, YAW_TMAX_REGISTER
};
static uint8_t nextParameter;

/** @brief 由下板控制入口提交同周期上板姿态和下板实测角速度。 */
void Gimbal_YawSetExternalHeading(bool valid, float headingRad, float yawRateRadps,
                                 float bodyYawRateRadps)
{
  externalHeadingValid = valid && isfinite(headingRad) && isfinite(yawRateRadps) &&
      isfinite(bodyYawRateRadps);
  externalHeadingRad = externalHeadingValid ? remainderf(headingRad, 6.28318530718f) : 0.0f;
  externalYawRateRadps = externalHeadingValid ? yawRateRadps : 0.0f;
  externalBodyRateRadps = externalHeadingValid ? bodyYawRateRadps : 0.0f;
  externalHeadingTick = HAL_GetTick();
}

/** @brief 由协调模块请求机械回正，撤销时重新捕获当前相对角。 */
void Gimbal_YawSetForwardRequest(bool enabled)
{
  if (forwardRequest != enabled)
  {
    forwardIntegralRadps = 0.0f;
    if (!enabled) relativeTargetRad = relativePositionRad;
  }
  forwardRequest = enabled;
}

/** @brief 采用新鲜编码器反馈确认机械回正，失能或反馈失效时撤销到位。 */
bool Gimbal_YawForwardReached(void)
{
  return forwardRequest && relativeValid && gimbal_yaw_status.Online &&
      HAL_GetTick() - gimbal_yaw_status.LastTick <= YAW_FEEDBACK_MS &&
      gimbal_yaw_status.Phase == YAW_TEST_RUNNING && gimbal_yaw_status.State == 1U &&
      fabsf(remainderf(YAW_JOINT_FORWARD_RAD - lastRawAngleRad, 6.28318530718f)) <=
          YAW_FORWARD_TOLERANCE_RAD;
}

/** @brief 返回连续编码器位置相对机械正前方的等效夹角，rad，逆时针为正。 */
bool Gimbal_YawRelativeForwardAngle(float *angleRad)
{
  if (angleRad == NULL || !relativeValid || !gimbal_yaw_status.Online ||
      HAL_GetTick() - gimbal_yaw_status.LastTick > YAW_FEEDBACK_MS ||
      !gimbal_yaw_status.ParametersReady || gimbal_yaw_status.State > 1U ||
      relativePositionMax != gimbal_yaw_status.PositionMax || !isfinite(absolutePositionRad))
    return false;
  *angleRad = remainderf(absolutePositionRad - YAW_JOINT_FORWARD_RAD, 6.28318530718f);
  return true;
}


/** @brief 达妙浮点参数应答使用小端 32 位编码。 */
static float ReadFloat(const uint8_t data[4])
{
  uint32_t bits = (uint32_t)data[0] | ((uint32_t)data[1] << 8) |
      ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
  float value;
  _Static_assert(sizeof(value) == sizeof(bits), "Expected 32-bit float");
  memcpy(&value, &bits, sizeof(value));
  return value;
}

/** @brief 独立初始化 Yaw 测试的 CAN2、接收过滤器与 FIFO0 中断。 */
HAL_StatusTypeDef Gimbal_YawTestInit(CAN_HandleTypeDef *can)
{
  if (can == NULL || yawMotor.CAN != NULL)
  {
    return HAL_ERROR;
  }
  DMJ4310_InitTypeDef DMJ4310_InitStructure;
  DMJ4310_StructInit(&DMJ4310_InitStructure);
  DMJ4310_InitStructure.CAN = can;
  DMJ4310_InitStructure.MotorID = GIMBAL_YAW_MOTOR_ID;
  DMJ4310_InitStructure.MasterID = GIMBAL_YAW_MASTER_ID;

  CAN_FilterTypeDef filter = {0};
  filter.FilterBank = 16U;
  filter.SlaveStartFilterBank = 14U;
  filter.FilterScale = CAN_FILTERSCALE_16BIT;
  filter.FilterMode = CAN_FILTERMODE_IDLIST;
  filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
  filter.FilterActivation = ENABLE;
  filter.FilterIdHigh = GIMBAL_YAW_MASTER_ID << 5;
  filter.FilterIdLow = GIMBAL_YAW_MASTER_ID << 5;
  filter.FilterMaskIdHigh = GIMBAL_YAW_MASTER_ID << 5;
  filter.FilterMaskIdLow = GIMBAL_YAW_MASTER_ID << 5;
  if (HAL_CAN_ConfigFilter(can, &filter) != HAL_OK ||
      DMJ4310_Init(&yawMotor, &DMJ4310_InitStructure) != HAL_OK)
  {
    return HAL_ERROR;
  }
  gimbal_yaw_status.SBPosition = ET08_SWITCH_UNKNOWN;
  lastPollTick = HAL_GetTick();
  return HAL_OK;
}

/** @brief 由底盘板唯一的 CAN2 FIFO0 回调分发达妙反馈。 */
void Gimbal_YawParseFeedback(CAN_HandleTypeDef *can, const CAN_RxHeaderTypeDef *header,
                             const uint8_t data[8])
{
  if (can == NULL || header == NULL || data == NULL || can != yawMotor.CAN || header->IDE != CAN_ID_STD ||
      header->RTR != CAN_RTR_DATA || header->DLC != 8U ||
      header->StdId != yawMotor.FeedbackID)
  {
    return;
  }
  /* 参数应答与运动反馈共用 Master ID，先按参数帧格式分发。 */
  if (data[0] == GIMBAL_YAW_MOTOR_ID && data[1] == 0U && data[2] == 0x33U)
  {
    if (data[3] == YAW_MODE_REGISTER)
    {
      gimbal_yaw_status.MotorMode = (uint32_t)data[4] | ((uint32_t)data[5] << 8) |
          ((uint32_t)data[6] << 16) | ((uint32_t)data[7] << 24);
      gimbal_yaw_status.ModeReceived = 1U;
    }
    else if (data[3] >= YAW_PMAX_REGISTER && data[3] <= YAW_TMAX_REGISTER)
    {
      float maximum = ReadFloat(data + 4);
      bool valid = isfinite(maximum) && maximum > 0.0f;
      if (!valid)
      {
        maximum = 0.0f;
      }
      if (data[3] == YAW_PMAX_REGISTER)
      {
        gimbal_yaw_status.PositionMax = maximum;
        gimbal_yaw_status.PositionMaxReceived = valid;
      }
      else if (data[3] == YAW_VMAX_REGISTER)
      {
        gimbal_yaw_status.VelocityMax = maximum;
      }
      else
      {
        gimbal_yaw_status.TorqueMax = maximum;
      }
    }
    return;
  }
  if ((data[0] & 0x0FU) != GIMBAL_YAW_MOTOR_ID)
  {
    return;
  }
  gimbal_yaw_status.State = data[0] >> 4;
  gimbal_yaw_status.PositionRaw = ((uint16_t)data[1] << 8) | data[2];
  gimbal_yaw_status.VelocityRaw = ((uint16_t)data[3] << 4) | (data[4] >> 4);
  gimbal_yaw_status.LastTick = HAL_GetTick();
  gimbal_yaw_status.Frames++;
}

static void Disarm(void)
{
  gimbal_yaw_status.Armed = 0U;
  gimbal_yaw_status.Phase = YAW_TEST_DISABLED;
  gimbal_yaw_status.TargetRadps = 0.0f;
  relativeTargetRad = relativePositionRad;
  forwardRequest = false;
  forwardIntegralRadps = 0.0f;
  spinHoldActive = spinTailActive = false;
  gimbal_yaw_status.WorldHold = 0U;
  if (lastSpecial == 0U || lastSpecial == 0xFCU)
  {
    TestCAN_Abort(&yawTx);
  }
}

/** @brief 发送 MIT 给定或特殊指令，保留共用邮箱的完成跟踪。 */
static HAL_StatusTypeDef SendCommand(uint8_t special, float position, float rate,
                                     const DM_MITRangeTypeDef *range)
{
  CAN_TxHeaderTypeDef header = {0};
  uint8_t data[8] = {0};
  header.StdId = yawMotor.CommandID;
  header.IDE = CAN_ID_STD;
  header.RTR = CAN_RTR_DATA;
  header.DLC = 8U;
  if (special != 0U)
  {
    memset(data, 0xFF, sizeof(data));
    data[7] = special;
  }
  else
  {
    float torqueLimit = fminf(YAW_VELOCITY_TORQUE_MAX, range->TorqueMaxNm);
    float torque = rate * YAW_VELOCITY_TORQUE_FF;
    DM_MITCommandTypeDef command = {
      .PositionRad = 0.0f, .VelocityRadps = rate,
      .Kp = 0.0f, .Kd = YAW_MIT_KD,
      .TorqueNm = fminf(torqueLimit, fmaxf(-torqueLimit, torque))
    };
    if (!DM_EncodeMIT(range, &command, data))
    {
      return HAL_ERROR;
    }
  }
  HAL_StatusTypeDef result = TestCAN_Send(yawMotor.CAN, &header, data, &yawTx);
  if (result == HAL_OK)
  {
    txTracked = 1U;
    lastSpecial = special;
    gimbal_yaw_status.LastCommand = special;
    if (special == 0xFCU)
    {
      gimbal_yaw_status.EnableRequests++;
    }
    sentPhase = gimbal_yaw_status.Phase;
    lastSendTick = HAL_GetTick();
    gimbal_yaw_status.TargetRadps = rate;
    if (special == 0U)
    {
      relativeTargetRad = position;
      gimbal_yaw_status.TargetRad = position;
      lastSetpointTick = lastSendTick;
    }
  }
  return result;
}

/** @brief 只读轮询 CTRL_MODE、PMAX、VMAX、TMAX，参数帧应答不作为运动反馈计数。 */
static HAL_StatusTypeDef ReadParameter(void)
{
  CAN_TxHeaderTypeDef header = {.StdId = 0x7FFU, .IDE = CAN_ID_STD,
      .RTR = CAN_RTR_DATA, .DLC = 4U};
  uint8_t data[8] = {GIMBAL_YAW_MOTOR_ID, 0U, 0x33U, parameterRegisters[nextParameter], 0U, 0U, 0U, 0U};
  HAL_StatusTypeDef result = TestCAN_Send(yawMotor.CAN, &header, data, &yawTx);
  if (result == HAL_OK)
  {
    txTracked = 1U;
    lastSpecial = 0x33U;
    gimbal_yaw_status.LastCommand = 0x33U;
    sentPhase = YAW_TEST_DISABLED;
    lastParameterTick = lastSendTick = HAL_GetTick();
    nextParameter = (nextParameter + 1U) % sizeof(parameterRegisters);
  }
  return result;
}

/** @brief 接收完成结果，将当前位置写入驱动器后才允许发送使能。 */
static void ObserveTx(void)
{
  TestCAN_TxPoll();
  if (!txTracked || yawTx.Pending)
  {
    return;
  }
  txTracked = 0U;
  if ((yawTx.Flags & CAN_TSR_TXOK0) == 0U)
  {
    gimbal_yaw_status.TxFailed++;
    Disarm();
    return;
  }
  gimbal_yaw_status.TxOK++;
  if (sentPhase == YAW_TEST_ALIGN_POSITION &&
      gimbal_yaw_status.Phase == YAW_TEST_ALIGN_POSITION)
  {
    gimbal_yaw_status.Phase = YAW_TEST_ENABLE;
  }
}

/** @brief 右杆积分形成相对目标，外环将角度误差换为速度，超时或急停时失能。 */
void Gimbal_YawTestPoll(bool keyboardOverride)
{
  if (yawMotor.CAN == NULL)
  {
    return;
  }
  ObserveTx();
  uint32_t now = HAL_GetTick();
  uint32_t elapsed = now - lastPollTick;
  lastPollTick = now;
  RemoteControlTest_InputTypeDef input;
  bool remoteOnline = RemoteControlTest_Read(&input);
  uint32_t mask = __get_PRIMASK();
  __disable_irq();
  uint32_t frames = gimbal_yaw_status.Frames;
  uint32_t feedbackTick = gimbal_yaw_status.LastTick;
  bool online = frames != 0U && now - feedbackTick <= YAW_FEEDBACK_MS;
  if (gimbal_yaw_status.Online && !online)
  {
    /* 驱动器重新上电后，按新读回的模式和量程重新接管。 */
    gimbal_yaw_status.ModeReceived = 0U;
    gimbal_yaw_status.PositionMaxReceived = 0U;
    gimbal_yaw_status.PositionMax = 0.0f;
    gimbal_yaw_status.VelocityMax = 0.0f;
    gimbal_yaw_status.TorqueMax = 0.0f;
    nextParameter = 0U;
  }
  uint8_t state = gimbal_yaw_status.State;
  uint16_t positionRaw = gimbal_yaw_status.PositionRaw;
  DM_MITRangeTypeDef range = {
    .PositionMaxRad = gimbal_yaw_status.PositionMax,
    .VelocityMaxRadps = gimbal_yaw_status.VelocityMax,
    .TorqueMaxNm = gimbal_yaw_status.TorqueMax
  };
  bool modeReceived = gimbal_yaw_status.ModeReceived;
  uint32_t motorMode = gimbal_yaw_status.MotorMode;
  bool parametersReady = modeReceived && motorMode == DM_MODE_MIT &&
      range.PositionMaxRad > 0.0f && range.VelocityMaxRadps > 0.0f && range.TorqueMaxNm > 0.0f;
  __set_PRIMASK(mask);

  uint8_t combined = input.Receiver.Input.ET08.SaSb;
  const Lower_ControlTypeDef *control = LowerControl_Read();
  bool selected = LowerMode_Allows(LOWER_YAW);
#if defined(RM2027_YAW_AXIS_TEST)
  selected = selected && control->Source == CONTROL_RADIO && input.SB == 1U;
#endif
  int raw = input.Receiver.Input.ET08.RightX;
  bool centred = control->Yaw == 0.0f;
  bool headingValid = externalHeadingValid && now - externalHeadingTick < YAW_HEADING_FRESH_MS;
  gimbal_yaw_status.HeadingValid = headingValid;
  gimbal_yaw_status.WorldHeadingRad = externalHeadingRad;
  gimbal_yaw_status.BodyRateRadps = externalBodyRateRadps;
  float measuredPosition = ((float)positionRaw / 65535.0f * 2.0f - 1.0f) * range.PositionMaxRad;
  if (online && range.PositionMaxRad > 0.0f)
  {
    if (!relativeValid || relativePositionMax != range.PositionMaxRad)
    {
      relativePositionRad = relativeTargetRad = 0.0f;
      lastRawAngleRad = measuredPosition;
      absolutePositionRad = measuredPosition;
      relativePositionMax = range.PositionMaxRad;
      relativeValid = true;
    }
    else
    {
      float delta = measuredPosition - lastRawAngleRad;
      float span = 2.0f * range.PositionMaxRad;
      if (delta > range.PositionMaxRad) delta -= span;
      else if (delta < -range.PositionMaxRad) delta += span;
      relativePositionRad += delta;
      absolutePositionRad += delta;
      lastRawAngleRad = measuredPosition;
    }
  }
  else
  {
    relativeValid = false;
  }
  gimbal_yaw_status.PositionRad = relativeValid ? relativePositionRad : 0.0f;
  if ((!headingValid || forwardRequest) && spinHoldActive)
  {
    spinHoldActive = spinTailActive = false;
    relativeTargetRad = relativePositionRad;
    gimbal_yaw_status.WorldHold = 0U;
  }
  gimbal_yaw_status.ParametersReady = parametersReady;
  gimbal_yaw_status.Selected = selected;
  gimbal_yaw_status.Online = online;
  gimbal_yaw_status.RemoteOnline = remoteOnline;
  gimbal_yaw_status.SwitchCombined = combined;
  gimbal_yaw_status.SwitchRaw = input.Receiver.Input.ET08.Raw[4];
  gimbal_yaw_status.TxPending = yawTx.Pending;
  gimbal_yaw_status.RightX = raw;
  gimbal_yaw_status.SBPosition = input.SB;

  uint32_t blocked = 0U;
  if (!remoteOnline) blocked |= 0x001U;
  if (!selected) blocked |= 0x002U;
  if (!online) blocked |= 0x004U;
  if (!modeReceived) blocked |= 0x008U;
  else if (motorMode != DM_MODE_MIT) blocked |= 0x010U;
  if (range.PositionMaxRad <= 0.0f) blocked |= 0x020U;
  if (range.VelocityMaxRadps <= 0.0f) blocked |= 0x400U;
  if (range.TorqueMaxNm <= 0.0f) blocked |= 0x800U;
  if (state > 1U) blocked |= 0x040U;
  if (keyboardOverride) blocked |= 0x080U;
  if (elapsed > YAW_FEEDBACK_MS) blocked |= 0x100U;
  if (!isfinite(control->Yaw) || !isfinite(relativePositionRad) ||
      !isfinite(relativeTargetRad)) blocked |= 0x1000U;
  gimbal_yaw_status.BlockMask = blocked;

  if (blocked != 0U)
  {
    Disarm();
  }
  else if (gimbal_yaw_status.Phase == YAW_TEST_DISABLED)
  {
    if (centred && state == 0U)
    {
      gimbal_yaw_status.Armed = 1U;
    }
    bool autoHold = false;
#if defined(RM2027_GIMBAL_WORLD) && !defined(RM2027_YAW_AXIS_TEST)
    autoHold = true;
#endif
    if (gimbal_yaw_status.Armed && (autoHold || !centred || forwardRequest ||
        (control->Spin && headingValid)) && state == 0U)
    {
      relativeTargetRad = relativePositionRad;
      gimbal_yaw_status.TargetRad = relativeTargetRad;
      gimbal_yaw_status.Phase = YAW_TEST_ALIGN_POSITION;
    }
  }
  else if (gimbal_yaw_status.Phase == YAW_TEST_WAIT_ENABLE)
  {
    if (state == 1U)
    {
      gimbal_yaw_status.Phase = YAW_TEST_RUNNING;
      relativeTargetRad = relativePositionRad;
      gimbal_yaw_status.TargetRad = relativeTargetRad;
      lastSetpointTick = now;
    }
    else if (now - enableTick >= YAW_ENABLE_MS)
    {
      gimbal_yaw_status.EnableTimeouts++;
      Disarm();
    }
  }
  else if (gimbal_yaw_status.Phase == YAW_TEST_RUNNING && state != 1U)
  {
    Disarm();
  }

  if (gimbal_yaw_status.Phase == YAW_TEST_DISABLED && !gimbal_yaw_status.Armed)
  {
    gimbal_yaw_status.BlockMask |= 0x200U;
  }

  if (yawTx.Pending || now - lastSendTick < YAW_SEND_MS)
  {
    return;
  }

  if (!parametersReady && now - lastParameterTick >= YAW_PARAMETER_MS && !txTracked)
  {
    HAL_StatusTypeDef parameterResult = ReadParameter();
    if (parameterResult != HAL_OK && parameterResult != HAL_BUSY)
    {
      gimbal_yaw_status.TxFailed++;
    }
    return;
  }

  float position = relativeTargetRad;
  float rate = 0.0f;
  float nextForwardIntegral = forwardIntegralRadps;
  float nextWorldTarget = spinTargetHeadingRad;
  uint8_t command = 0U;
  if (gimbal_yaw_status.Phase == YAW_TEST_DISABLED)
  {
    command = 0xFDU;
  }
  else if (gimbal_yaw_status.Phase == YAW_TEST_ENABLE)
  {
    command = 0xFCU;
  }
  else if (gimbal_yaw_status.Phase == YAW_TEST_RUNNING)
  {
    float rateLimit = fminf(YAW_MAX_RADPS, range.VelocityMaxRadps);
    float stick = fminf(1.0f, fmaxf(-1.0f, control->Yaw));
    float stickRate = stick * rateLimit * YAW_DIRECTION;
    uint32_t stepMs = now - lastSetpointTick;
    if (stepMs > YAW_SEND_MS)
    {
      stepMs = YAW_SEND_MS;
    }
    bool worldHold = !forwardRequest && control->Spin && headingValid;
    if (worldHold) spinTailActive = false;
    if (worldHold && !spinHoldActive)
    {
      spinTargetHeadingRad = externalHeadingRad;
      spinHoldActive = true;
      spinTailActive = false;
    }
    else if (!forwardRequest && spinHoldActive && !control->Spin && headingValid)
    {
      if (!spinTailActive)
      {
        spinTailActive = true;
        spinTailTick = now;
      }
      uint32_t tailMs = now - spinTailTick;
      worldHold = tailMs < YAW_SPIN_TAIL_MS &&
          (tailMs < 100U || fabsf(externalBodyRateRadps) > YAW_SPIN_TAIL_RATE);
    }
    if (!worldHold && spinHoldActive)
    {
      spinHoldActive = spinTailActive = false;
      relativeTargetRad = relativePositionRad;
      position = relativeTargetRad;
    }
    if (forwardRequest)
    {
      float error = remainderf(YAW_JOINT_FORWARD_RAD - lastRawAngleRad, 6.28318530718f);
      nextForwardIntegral += error * YAW_FORWARD_KI * (float)stepMs * 0.001f;
      nextForwardIntegral = fminf(YAW_FORWARD_INTEGRAL_LIMIT,
          fmaxf(-YAW_FORWARD_INTEGRAL_LIMIT, nextForwardIntegral));
      position = relativePositionRad + error;
      rate = YAW_REL_POSITION_KP * error + nextForwardIntegral;
    }
    else if (worldHold)
    {
      nextWorldTarget = remainderf(spinTargetHeadingRad + stickRate * (float)stepMs * 0.001f,
                                       6.28318530718f);
      float error = remainderf(nextWorldTarget - externalHeadingRad, 6.28318530718f);
      float worldRate = YAW_SPIN_HEADING_KP * error - YAW_SPIN_HEADING_KD * externalYawRateRadps;
      worldRate = fminf(YAW_SPIN_MAX_WORLD_RATE, fmaxf(-YAW_SPIN_MAX_WORLD_RATE, worldRate));
      rate = worldRate - externalBodyRateRadps;
      position = relativePositionRad;
    }
    else
    {
      position += stickRate * (float)stepMs * 0.001f;
      rate = stickRate + YAW_REL_POSITION_KP * (position - relativePositionRad);
    }
    rate = fminf(rateLimit, fmaxf(-rateLimit, rate));
  }
  HAL_StatusTypeDef result = SendCommand(command, position, rate, &range);
  if (result == HAL_OK && command == 0U)
  {
    if (spinHoldActive) spinTargetHeadingRad = nextWorldTarget;
    gimbal_yaw_status.WorldHold = spinHoldActive ? (spinTailActive ? 2U : 1U) : 0U;
    gimbal_yaw_status.WorldTargetRad = spinTargetHeadingRad;
  }
  if (result == HAL_OK && command == 0U) forwardIntegralRadps = nextForwardIntegral;
  if (result == HAL_OK && command == 0xFCU)
  {
    gimbal_yaw_status.Phase = YAW_TEST_WAIT_ENABLE;
    enableTick = now;
  }
  else if (result != HAL_OK && result != HAL_BUSY)
  {
    gimbal_yaw_status.TxFailed++;
    Disarm();
  }
}
