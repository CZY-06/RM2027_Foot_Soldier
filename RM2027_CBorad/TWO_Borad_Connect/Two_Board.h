/**
  * @file    Two_Board.h
  * @brief   上下 C 板 CAN1 控制意图与通信状态。
  */
#ifndef TWO_BOARD_H
#define TWO_BOARD_H                       /*!< 防止重复包含 Two_Board.h。 */

#include "stm32f4xx_hal.h"
#include <stdbool.h>

#define TWO_BOARD_CONTROL_ID 0x100U       /*!< 下板控制意图标准帧 ID。 */
#define TWO_BOARD_FRICTION_TELEMETRY_ID 0x102U /*!< 上板摩擦轮转速、电流遥测帧 ID。 */
#define TWO_BOARD_HEADING_TELEMETRY_ID 0x103U /*!< 上板独立姿态快照标准帧 ID。 */
#define TWO_BOARD_FOLD_STATUS_ID 0x113U  /*!< 颈部执行状态。 */
#define TWO_BOARD_FOLD_DIAG_ID 0x114U    /*!< 颈部诊断与首次故障。 */
#define TWO_BOARD_FOLD_MOTION_ID 0x115U  /*!< 实测速度、转矩及电机状态。 */
#define TWO_BOARD_FOLD_GAINS_ID 0x116U   /*!< 颈部行程外环 P/I/D。 */
#define TWO_BOARD_FOLD_WAVE_ID 0x117U    /*!< 颈部高分辨率波形。 */
#define TWO_BOARD_FOLD_CMD_ID 0x118U     /*!< 颈部最近提交的 MIT 给定。 */
#define TWO_BOARD_FOLD_HOLD_GAIN_ID 0x119U /*!< 最近提交的 MIT Kp/Kd。 */
#define TWO_BOARD_FOLD_SERVO_RAW_ID 0x11AU /*!< 颈部与俯仰编码器读数。 */
#define TWO_BOARD_HEADING_VERSION 1U      /*!< 姿态帧版本，独立于控制协议。 */

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
  TWO_BOARD_LOWER = 1,
  TWO_BOARD_UPPER = 2
} TwoBoard_RoleTypeDef;

typedef enum
{
  TWO_BOARD_FOLD_NONE,
  TWO_BOARD_FOLD_DOWN,
  TWO_BOARD_FOLD_UP
} TwoBoard_FoldTypeDef;

typedef struct
{
  CAN_HandleTypeDef *CAN;      /*!< 两块板互连的 CAN1。 */
  TwoBoard_RoleTypeDef Role;   /*!< 本板角色。 */
  uint32_t TimeoutMs;          /*!< 对端报文有效时间，默认 100 ms。 */
} TwoBoard_InitTypeDef;

typedef struct
{
  bool Enabled;               /*!< 下板输入来源已就绪且无急停。 */
  bool PitchEnabled;          /*!< 上板已升起且允许俯仰控制。 */
  bool FrictionEnabled;       /*!< B 中位且实际已升起时的摩擦轮请求。 */
  int16_t PitchPermille;       /*!< 右杆纵向比例，-1000 至 1000。 */
  TwoBoard_FoldTypeDef Fold;   /*!< D 下位折叠、上位升起，无请求为 NONE。 */
  uint8_t FeedCount;           /*!< 1 球或 4 球请求，动作执行待标定。 */
  uint8_t Source;              /*!< 0 禁控、1 遥控、2 键盘。 */
} TwoBoard_CommandTypeDef;

typedef struct
{
  bool Raised;             /*!< 已根据实测限位确认升起完成。 */
  bool FrictionReady;      /*!< 已根据实测转速确认摩擦轮就绪。 */
  uint8_t MotorMask;       /*!< 折叠、俯仰、右轮、左轮分别对应位 0 至 3。 */
} TwoBoard_StatusTypeDef;

/** 下板保存的颈部只读遥测，状态和诊断来自不同周期的 CAN 帧。 */
typedef struct
{
  bool StatusValid, DiagnosticValid;                       /*!< 对应报文已收到且读取时仍新鲜。 */
  uint32_t StatusTick, DiagnosticTick;                     /*!< 对应报文接收时刻，ms。 */
  uint8_t Phase, Flags, Fault;                             /*!< 颈部阶段、状态位、首次故障码。 */
  float MeasuredRad, TargetRad, VelocityRadps;              /*!< 实测位置、目标位置和目标速度。 */
  uint16_t BusReceived, BusLastID;                          /*!< 上板 CAN2 接收计数与最近帧 ID。 */
  uint8_t BusLastData0, BusLastData1, BusEsr;               /*!< 最近帧前两字节和错误寄存器低字节。 */
  bool MotionValid, GainsValid, WaveValid; /*!< 运动、增益和波形各自独立有效。 */
  bool CmdValid, HoldGainValid, ServoRawValid; /*!< MIT 给定、增益和编码各自独立有效。 */
  uint32_t MotionTick, GainsTick, WaveTick; /*!< 最后接收时刻，ms。 */
  uint32_t CmdTick, HoldGainTick, ServoRawTick; /*!< 最后接收时刻，ms。 */
  float ActualSpeedRadps, ActualTorqueNm, PeakTorqueNm; /*!< 实测速度、转矩与动作峰值。 */
  uint8_t MotorState;                      /*!< 颈部电机状态。 */
  float Kp, Ki, Kd;                        /*!< 颈部行程外环增益。 */
  float WaveMeasuredRad, WaveTargetRad;    /*!< 波形实测角与目标角，rad。 */
  float WaveVelocityCmdRadps, WaveActualSpeedRadps; /*!< 波形目标与实测速度，rad/s。 */
  uint8_t CmdFlags, HoldGainFlags, ServoRawFlags; /*!< 给定、MIT 增益与原始编码标志。 */
  float CmdPositionRad, CmdVelocityRadps, CmdTorqueNm; /*!< 最近提交的 MIT 给定。 */
  float HoldKp, HoldKd;                    /*!< 最近提交的 MIT 位置增益与速度阻尼。 */
  uint16_t HoldFeedbackCount;              /*!< MIT 增益观测帧中的反馈计数低 16 位。 */
  uint16_t NeckRaw, PitchRaw;               /*!< 双轴原始编码。 */
  float PitchMeasuredRad;                  /*!< 俯仰实测角，rad。 */
} TwoBoard_FoldTelemetryTypeDef;

typedef struct
{
  bool Valid;               /*!< 收到过摩擦轮观测帧。 */
  uint32_t LastRxTick;      /*!< 最近观测帧接收时刻，ms。 */
  int16_t RightRPM;         /*!< 右摩擦轮反馈 rpm。 */
  int16_t LeftRPM;          /*!< 左摩擦轮反馈 rpm。 */
  int16_t RightCurrent;     /*!< 右摩擦轮反馈电流原始值。 */
  int16_t LeftCurrent;      /*!< 左摩擦轮反馈电流原始值。 */
} TwoBoard_FrictionTelemetryTypeDef;

typedef struct
{
  bool Valid;                            /*!< 样本有效且读取时仍新鲜。 */
  bool Calibrated;                       /*!< 上板 IMU 静止标定完成。 */
  uint8_t Sequence;                      /*!< 独立姿态序号，uint8 回绕。 */
  uint8_t AgeMs;                         /*!< 上板快照创建时样本年龄，ms，255 饱和。 */
  uint32_t RxTickMs;                     /*!< 下板接收时刻，ms。 */
  float HeadingRad;                      /*!< 上板相对航向，rad，按 2π 取等效角。 */
  float YawRateRadps;                    /*!< 上板竖直轴实测角速度，rad/s。 */
} TwoBoard_HeadingTelemetryTypeDef;

typedef struct
{
  TwoBoard_FoldTelemetryTypeDef FoldTelemetry;
  TwoBoard_FrictionTelemetryTypeDef FrictionTelemetry;
  bool SharedRx;                         /*!< 由上板共用 FIFO 分发器提交帧。 */
  TwoBoard_InitTypeDef Init;
  TwoBoard_CommandTypeDef Command; /*!< 本地下发或接收到的意图。 */
  uint32_t LastRxTick;
  uint32_t LastTxTick;
  uint32_t ReceivedFrames;
  uint32_t QueuedFrames;
  uint32_t TxErrors;
  TwoBoard_StatusTypeDef LocalStatus; /*!< 本板实际状态，初始均为 false/0。 */
  TwoBoard_StatusTypeDef PeerStatus;  /*!< 对端实际状态，使用前应检查在线。 */
  uint8_t PeerMotorMask;        /*!< 上板报告的在线位图。当前上板未采样时为 0。 */
  uint8_t Sequence;
  TwoBoard_HeadingTelemetryTypeDef HeadingTelemetry; /*!< 本实例收到的独立姿态。 */
  uint32_t HeadingSequenceGaps;           /*!< 姿态序号不连续的次数，包括对端重启。 */
  bool HeadingSeen;                      /*!< 已接收至少一条格式正确的姿态帧。 */
  uint8_t HeadingLastSequence;           /*!< 最近接收序号，用于排除重复帧续期。 */
  bool LocalHeadingSeen;                 /*!< 上板已提交姿态快照，包括无效状态。 */
  TwoBoard_HeadingTelemetryTypeDef LocalHeading; /*!< 上板等待发送的姿态快照。 */
  uint32_t HeadingSetTick;               /*!< 上板提交快照的时刻，ms。 */
  uint32_t HeadingTxTick;                /*!< 上板最近成功发送姿态的时刻，ms。 */
  uint8_t HeadingSequence;               /*!< 上板姿态发送序号。 */
} TwoBoard_HandleTypeDef;

void TwoBoard_StructInit(TwoBoard_InitTypeDef *config);
HAL_StatusTypeDef TwoBoard_Init(TwoBoard_HandleTypeDef *handle,
                                const TwoBoard_InitTypeDef *config);
HAL_StatusTypeDef TwoBoard_SetCommand(TwoBoard_HandleTypeDef *handle,
                                      const TwoBoard_CommandTypeDef *command);
void TwoBoard_Poll(TwoBoard_HandleTypeDef *handle);
HAL_StatusTypeDef TwoBoard_Attach(TwoBoard_HandleTypeDef *handle, const TwoBoard_InitTypeDef *config);
bool TwoBoard_ReceiveFrame(TwoBoard_HandleTypeDef *handle, const CAN_RxHeaderTypeDef *header,
                           const uint8_t data[8]);
bool TwoBoard_ReadFrictionTelemetry(const TwoBoard_HandleTypeDef *handle,
                                    TwoBoard_FrictionTelemetryTypeDef *telemetry);
HAL_StatusTypeDef TwoBoard_SetStatus(TwoBoard_HandleTypeDef *handle,
                                     const TwoBoard_StatusTypeDef *status);
bool TwoBoard_ReadStatus(const TwoBoard_HandleTypeDef *handle, TwoBoard_StatusTypeDef *status);
bool TwoBoard_ParseFoldTelemetry(TwoBoard_FoldTelemetryTypeDef *fold,
    const CAN_RxHeaderTypeDef *header, const uint8_t data[8]);
void TwoBoard_ExpireFoldTelemetry(TwoBoard_FoldTelemetryTypeDef *fold, uint32_t now);
void TwoBoard_ReadFoldTelemetry(const TwoBoard_HandleTypeDef *handle, TwoBoard_FoldTelemetryTypeDef *out);
bool TwoBoard_Online(const TwoBoard_HandleTypeDef *handle);
bool TwoBoard_ReadCommand(const TwoBoard_HandleTypeDef *handle,
                           TwoBoard_CommandTypeDef *command);
HAL_StatusTypeDef TwoBoard_SetHeadingTelemetry(TwoBoard_HandleTypeDef *handle,
    bool valid, bool calibrated, float headingRad, float yawRateRadps, uint8_t ageMs);
bool TwoBoard_ReadHeadingTelemetry(const TwoBoard_HandleTypeDef *handle,
                                   TwoBoard_HeadingTelemetryTypeDef *out);

#ifdef __cplusplus
}
#endif
#endif /* TWO_BOARD_H */
