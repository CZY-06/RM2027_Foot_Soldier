/**
  * @file    Neck_Pitch_Control.h
  * @brief   颈部升降、到位保持与俯仰水平随动的执行接口和标定参数。
  */
#ifndef NECK_PITCH_CONTROL_H
#define NECK_PITCH_CONTROL_H              /*!< 防止重复包含颈部与俯仰执行接口。 */

#include "stm32f4xx_hal.h"
#include <stdbool.h>

#define UPPER_FOLD_CAN_ID 1U              /*!< 上板 CAN2 颈部电机设备 ID。 */
#define UPPER_FOLD_MASTER_ID 1U           /*!< 颈部反馈的标准 CAN ID。 */
#define UPPER_PITCH_CAN_ID 2U             /*!< 上板 CAN2 俯仰电机设备 ID。 */
#define UPPER_PITCH_MASTER_ID 2U          /*!< 俯仰反馈的标准 CAN ID。 */
#define UPPER_PITCH_HORIZONTAL_RAW 22921U /*!< 历史升起水平标定的俯仰原始编码值。 */
#define UPPER_PITCH_HORIZONTAL_RAD (-3.756f) /*!< 升起时俯仰水平角，rad。 */
#define UPPER_PITCH_FOLD_HORIZONTAL_RAD (-2.780385f) /*!< 同事 1219 交接的折叠水平角，rad。 */
#define UPPER_NECK_FOLD_CALIBRATION_RAD (-1.064508f) /*!< 同事 1219 交接的颈部折叠角，rad。 */
#define UPPER_NECK_RAISED_RAD (-2.040f)    /*!< 颈部升起标定角，rad。 */
#define UPPER_PITCH_HOLD_KP 100.0f        /*!< 俯仰水平随动的 MIT 位置增益。 */
#define UPPER_PITCH_HOLD_KD 5.0f          /*!< 俯仰水平随动的 MIT 速度阻尼。 */

typedef enum
{
  NECK_PITCH_STOP = 0U,                  /*!< 撤销动作并清除故障锁存。 */
  NECK_PITCH_FOLD = 1U,                  /*!< 请求颈部折叠并使俯仰随动。 */
  NECK_PITCH_RAISE = 2U                  /*!< 请求颈部升起并使俯仰随动。 */
} NeckPitch_ActionTypeDef;

typedef struct
{
  float FoldRad;                         /*!< 折叠目标，rad，须大于升起目标。 */
  float RaisedRad;                       /*!< 升起目标，rad。 */
  float Kp;                              /*!< 行程角度外环 P 增益，1/s。 */
  float VelocityLimit;                   /*!< 行程目标速度上限，rad/s。 */
  float MotorKd;                         /*!< 行程 MIT 速度反馈增益，范围 (0, 5]。 */
  float PositionTolerance;               /*!< 首次到位的误差窗口，rad。 */
  float Ki;                              /*!< 行程角度外环 I 增益，1/s²。 */
  float Kd;                              /*!< 行程角度外环 D 增益，默认 0。 */
  float IntegralLimit;                   /*!< 积分速度贡献上限，rad/s。 */
  float NeckHoldKp;                      /*!< 到位 MIT 位置增益，范围 [0, 500]，默认 30。 */
  float NeckHoldKd;                      /*!< 到位 MIT 速度阻尼，范围 (0, 5]，默认 3。 */
  float PitchOffsetLimitRad;             /*!< 手动俯仰相对水平基准的偏置绝对值上限，rad，默认 0.35。 */
  float PitchRateRadps;                   /*!< 手动俯仰满杆时的目标变化率，rad/s，默认 1.35。 */
  float PitchInputDirection;             /*!< 手动俯仰输入方向，+1 或 -1，默认 +1。 */
  bool RequireFoldPermit;                /*!< 升起转折叠时先等俯仰水平和下板回正许可，协调配置启用。 */
} NeckPitch_InitTypeDef;

typedef struct
{
  bool Valid;                            /*!< 已提交一条颈部 MIT 行程或保持给定。 */
  bool TargetReached;                    /*!< 提交时处于到位保持。 */
  uint8_t Phase;                         /*!< 成功提交给定时的执行阶段。 */
  float PositionRad, VelocityRadps;      /*!< 已提交的 MIT 位置与速度目标。 */
  float TorqueNm, Kp, Kd;                 /*!< 已提交的前馈转矩与 MIT 增益。 */
} NeckPitch_CommandObservation;

typedef struct
{
  uint8_t Phase;                         /*!< 0 停止、1 等待、2 对齐、3 使能、4 运行、5 故障。 */
  uint8_t Flags;                         /*!< 位 0～7 依次为反馈、模式、使能、参数、区间外、超时配置、到位、预折叠俯仰水平。 */
  uint8_t FaultReason;                   /*!< 首次故障位图，0xFF 表示首次到位超时。 */
  uint8_t MotorState;                    /*!< 颈部驱动器状态，0 失能、1 使能。 */
  float MeasuredRad;                     /*!< 颈部实测角，rad。 */
  float TargetRad;                       /*!< 颈部目标角，rad。 */
  float CommandRadps;                    /*!< 行程目标速度，rad/s，到位 MIT 保持时为零。 */
  float ActualRadps;                     /*!< 颈部实测速度，rad/s。 */
  float ActualTorqueNm;                  /*!< 颈部实测转矩，N·m。 */
  float PeakTorqueNm;                    /*!< 本次动作的实测转矩绝对值峰值，N·m。 */
  uint16_t ReceivedFrames;               /*!< CAN2 标准数据帧计数，16 位回绕。 */
  uint16_t LastCANID;                    /*!< 最近 CAN2 标准数据帧 ID。 */
  uint8_t LastData0, LastData1;           /*!< 最近帧的前两个数据字节。 */
  float TravelKp, TravelKi, TravelKd;    /*!< 当前颈部行程外环增益。 */
  uint16_t NeckRaw, PitchRaw;             /*!< 双轴最近一帧的原始编码。 */
  uint16_t FeedbackSequence;             /*!< 颈部反馈计数的低 16 位。 */
  bool PitchFeedbackFresh, PitchEnabled; /*!< 俯仰反馈新鲜性与电机使能状态。 */
  NeckPitch_CommandObservation LastMIT;  /*!< 本次运行最新成功提交的颈部 MIT 给定。 */
  uint8_t CANError;                      /*!< CAN2 ESR 寄存器的低 8 位。 */
  bool PitchOperating;                   /*!< 双轴升起到位后进入手动俯仰保持阶段。 */
  bool PitchIntentEnabled;               /*!< 调用者本周期允许手动俯仰输入。 */
  float PitchMeasuredRad;                /*!< 俯仰实测位置，rad。 */
  float PitchTargetRad;                  /*!< 最近成功提交的俯仰目标位置，rad。 */
  float PitchBaseRad;                    /*!< 进入手动阶段时冻结的水平基准，rad。 */
  float PitchOffsetRad;                  /*!< 最近成功提交的目标相对水平基准的偏置，rad。 */
  bool PreFoldPending;                   /*!< 颈部保持升起并等待折叠许可。 */
  bool PreFoldPitchReady;                /*!< 预折叠阶段两轴在线使能且俯仰已回水平。 */
} NeckPitch_StatusTypeDef;

void NeckPitch_StructInit(NeckPitch_InitTypeDef *config);
HAL_StatusTypeDef NeckPitch_Init(CAN_HandleTypeDef *motorBus, const NeckPitch_InitTypeDef *config);
void NeckPitch_SetAction(NeckPitch_ActionTypeDef requestedAction);
void NeckPitch_SetPitchIntent(bool enabled, int16_t pitchPermille);
void NeckPitch_PermitFold(void);
void NeckPitch_ParseFeedback(CAN_HandleTypeDef *can, const CAN_RxHeaderTypeDef *header,
                             const uint8_t data[8]);
void NeckPitch_Poll(void);
void NeckPitch_PollWithTxSlot(bool allowSend);
#if defined(RM2027_NECK_TUNE)
bool NeckPitch_AdjustTravelGain(uint8_t gain, float delta);
#endif
bool NeckPitch_ReadStatus(NeckPitch_StatusTypeDef *out);
bool NeckPitch_UpperRaised(void);
uint8_t NeckPitch_FeedbackMask(void);

#endif /* NECK_PITCH_CONTROL_H */
