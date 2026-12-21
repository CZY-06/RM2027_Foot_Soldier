/**
  * @file    Chassis_Wheels.h
  * @brief   C 板 CAN2 四轮底盘台架测试。
  */
#ifndef CLASSIC_TEST_H
#define CLASSIC_TEST_H                    /*!< 防止重复包含 Chassis_Wheels.h。 */
#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include "Classic/Chassis_Math.h"

#define CLASSIC_REDUCTION       (268.0f / 17.0f)  /*!< 底盘减速比，电机转子转速除以此值即为车轮转速。 */
#define CLASSIC_WHEEL_RADIUS_M  0.076f    /*!< 全向轮半径（m），用于换算轮缘线速度。 */
#define CLASSIC_CENTRE_RADIUS_M 0.250f    /*!< 车轮中心到底盘中心的距离（m），用于旋转速度换算。 */

#ifndef CLASSIC_VOFA_ENABLED
#define CLASSIC_VOFA_ENABLED 0U  /* 底盘测试输出文本诊断。1 输出 JustFloat 波形。 */
#endif

typedef struct
{
  uint32_t Frames;          /*!< 收到的有效反馈数。 */
  uint32_t LastTick;        /*!< 最近反馈时间，毫秒。 */
  uint16_t RotorAngle;      /*!< 转子单圈角度，0 至 8191。 */
  int16_t RotorRPM;         /*!< 转子转速。 */
  int16_t CurrentRaw;       /*!< 实际转矩电流原始值。 */
} Classic_FeedbackTypeDef;

typedef enum
{
  CLASSIC_IDLE, CLASSIC_REMOTE, CLASSIC_KEYBOARD, CLASSIC_SINGLE_WHEEL
} Classic_ControlSource;

typedef struct
{
  uint32_t Count;             /*!< 已接受的单轮测试次数，启动下一次时更新结果。 */
  uint8_t MotorID;            /*!< 最近一次测试的电调 ID。 */
  int16_t GivenCurrent;       /*!< 最近成功入队的单轮电流给定，C620 原始单位。 */
  uint32_t PeakRPM;           /*!< 测试期间转子转速的最大绝对值，rpm。 */
  uint32_t PeakCurrent;       /*!< 测试期间反馈电流的最大绝对值，C620 原始单位。 */
  uint32_t QueuedFrames;      /*!< 本次成功提交到 CAN 邮箱的电流给定帧数。 */
} Classic_SingleWheelResultTypeDef;

typedef struct
{
  Classic_ControlSource Source;        /*!< 当前输出来源。 */
  uint8_t RemoteOnline, RemoteArmed;   /*!< 接收状态、是否已回中取得控制资格。 */
  float ForwardMps, LeftMps, YawRadps; /*!< 当前选中的车体系请求，YawRadps 为航向环处理后的最终值。 */
  float IntentYawRadps;                /*!< 遥控/键鼠给出的开环转向意图，rad/s。 */
  uint8_t TranslationHeadingSource;    /*!< 本轮小陀螺平移角来源，0 车体系、1 编码器、2 双 IMU。 */
  float GimbalRelativeHeadingRad;      /*!< 平移转换采用的枪口相对底盘夹角，rad。 */
  float TargetScale;                   /*!< 四轮目标超过软件上限时的等比例缩放系数。 */
  uint8_t TargetSaturated;             /*!< 1 表示四轮目标曾按上限缩放。 */
  Classic_FeedbackTypeDef Feedback[4]; /*!< 右前、左前、左后、右后。 */
  float WheelMps[4];                   /*!< 按电机正方向计算的轮缘速度。 */
  float TargetRPM[4];                  /*!< 四轮速度 PI 的目标转子转速，rpm。 */
  uint8_t OnlineMask;                  /*!< 位 0 至 3 分别对应 ID 1 至 4。 */
  uint8_t ActiveID;                    /*!< 0 待机，1 至 4 单轮测试。 */
  uint8_t KeyboardKey;                 /*!< 当前键控指令 ASCII，0 表示空闲。 */
  uint8_t KeyboardLastRx;              /*!< 最近读取的串口字节 ASCII，包括释放和急停。 */
  uint8_t KeyboardWaitingForRelease;   /*!< 1 表示需要先收到释放字节 x。 */
  uint32_t KeyboardRxCount;            /*!< 键盘串口累计读取字节数，包括错误字节。 */
  uint32_t KeyboardRxErrors;           /*!< 键盘串口溢出、帧格式或噪声错误次数。 */
  uint8_t Stopping;                    /*!< 正在发送停止帧。 */
  int16_t QueuedCurrent[4];            /*!< 最近入队帧的四轮给定，C620 原始单位。 */
  uint32_t RemoteDisarms;              /*!< 已取得资格后被撤销的次数。 */
  uint8_t LastDisarm;                  /*!< 位图：1 遥控离线，2 轮反馈，4 周期延迟，8 键盘，16 停止请求，32 单轮。 */
  uint32_t TxOK, TxArbitrationLost, TxBusError; /*!< bxCAN 邮箱完成状态累计值。 */
  uint8_t Braking;                     /*!< 遥控松杆后四轮处于主动制动。 */
  uint32_t TxQueued;                   /*!< 成功交给 bxCAN 发送邮箱的帧数。 */
  uint32_t TxFailed;                   /*!< 邮箱忙或提交失败次数。 */
  uint32_t Rejected;                   /*!< 无效或未满足启动条件的请求数。 */
  uint32_t CurrentLimitHits[4];        /*!< 各轮速度环输出触及 CurrentLimit 的周期数。 */
  uint32_t CanESR;                     /*!< bxCAN 错误状态寄存器快照。 */
  Classic_SingleWheelResultTypeDef SingleTest; /*!< 最近一次单轮测试结果，结束后保留。 */
  uint8_t HeadingBranch;               /*!< Chassis_Heading_Branch，0 待机、1 保持、2 手动、3 小陀螺、4 回退。 */
  uint8_t ImuReady;                    /*!< IMU 已标定且采样新鲜。 */
  uint8_t ImuCalibrated;               /*!< IMU 已完成静止零偏标定。 */
  uint8_t ImuFallback;                 /*!< 当前因 IMU 未就绪退回开环转向。 */
  uint16_t ImuAccelId, ImuGyroId;      /*!< 读回的 BMI088 芯片 ID。 */
  uint32_t ImuDeviceErrorMask;         /*!< BMI088 初始化错误位。 */
  uint32_t ImuSamples, ImuSampleErrors; /*!< 有效采样和错误次数。 */
  uint32_t ImuGaps, ImuCalibrationRestarts; /*!< 采样间隔过大和零偏重标次数。 */
  uint32_t ImuIntervalUs, ImuJitterUs, ImuRateHz; /*!< 最近间隔、最大抖动和实测采样率。 */
  uint32_t HeadingRecaptures, HeadingFaults; /*!< 航向重新捕获和 IMU 回退次数。 */
  float ImuHeadingRad;                 /*!< 相对航向，rad。 */
  float TargetHeadingRad;              /*!< 航向保持目标，rad。 */
  float YawRateRadps, TargetYawRateRadps, CommandYawRateRadps; /*!< 实测、目标及最终旋转角速度。 */
  float ImuGyroRadps[3];               /*!< 减零偏后三轴角速度，rad/s。 */
  float ImuGyroRawRadps[3];            /*!< 原始三轴角速度，rad/s。 */
  float ImuGyroBiasRadps[3];           /*!< 静止零偏，rad/s。 */
  float ImuAccelMps2[3];               /*!< 三轴加速度，m/s²。 */
} Classic_StatusTypeDef;

extern volatile Classic_StatusTypeDef classic_status;
extern volatile uint8_t classic_request; /*!< 写 1 至 4 启动一次 500 ms 固定电流测试；255 停止。 */

HAL_StatusTypeDef Classic_TestInit(CAN_HandleTypeDef *can);
void Classic_TestPoll(void);
void Classic_ParseFeedback(const CAN_RxHeaderTypeDef *header, const uint8_t data[8]);
void Classic_VofaPoll(void);
void ClassicDiagnostics_Poll(void);
bool Classic_TestKeyboardOverride(void);
/** @brief 每轮提交已校验的枪口相对底盘角 rad 及来源，输入本地有效期 100 ms。 */
void Classic_SetGimbalRelativeHeading(Chassis_GimbalHeadingSource source, float relativeHeadingRad);
#endif
