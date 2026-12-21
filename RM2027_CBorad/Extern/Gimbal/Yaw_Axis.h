/**
  * @file    Yaw_Axis.h
  * @brief   底盘 C 板 Yaw 轴遥控与反馈接口。
  */
#ifndef YAW_AXIS_H
#define YAW_AXIS_H                        /*!< 防止重复包含 Yaw_Axis.h。 */

#include "RC_Control.h"

#define GIMBAL_YAW_MOTOR_ID 6U            /*!< 下板 CAN2 上 Yaw 电机的设备 ID。 */
#define GIMBAL_YAW_MASTER_ID 6U           /*!< Yaw 运动和参数应答的 CAN 标准 ID。 */

typedef enum
{
  YAW_TEST_DISABLED,
  YAW_TEST_ALIGN_POSITION,
  YAW_TEST_ENABLE,
  YAW_TEST_WAIT_ENABLE,
  YAW_TEST_RUNNING
} Gimbal_YawPhase;

typedef struct
{
  uint8_t Selected;          /*!< 本轮输入已就绪且允许 Yaw 时为 1。 */
  uint8_t Online;            /*!< Yaw 反馈在 100 ms 内有效。 */
  uint8_t RemoteOnline;      /*!< 遥控器输入有效。 */
  uint8_t Armed;             /*!< 选中 Yaw 后右杆已经回中。 */
  uint8_t State;             /*!< 达妙状态码，0 失能，1 使能。 */
  uint8_t SBPosition;        /*!< 0 上，1 中，2 下，0xFF 无效。 */
  Gimbal_YawPhase Phase;     /*!< 使能与运行阶段。 */
  int16_t RightX;            /*!< 遥控器右杆横向中心化原始值。 */
  float TargetRadps;         /*!< 最近入队的 MIT 相对角速度给定，rad/s，包含位置误差修正。 */
  float TargetRad;           /*!< 最近成功提交控制帧对应的软件相对角目标，rad。 */
  float PositionRad;         /*!< 有效反馈建立基准后累计的相对角，rad，失联后重新建立基准。 */
  float PositionMax;         /*!< 通过 CAN 读取的 PMAX。 */
  float VelocityMax;         /*!< 实物 VMAX，rad/s，零表示尚无有效应答。 */
  float TorqueMax;           /*!< 实物 TMAX，N·m，零表示尚无有效应答。 */
  uint32_t MotorMode;        /*!< 驱动器 CTRL_MODE，1 表示 MIT 模式。 */
  uint8_t ModeReceived;      /*!< 已读取 CTRL_MODE。 */
  uint8_t PositionMaxReceived; /*!< 已读取有效 PMAX。 */
  uint8_t ParametersReady;   /*!< 模式为 MIT 且三个量程均有效。 */
  uint16_t PositionRaw;      /*!< 位置原始反馈，换算需按驱动器 PMAX。 */
  uint16_t VelocityRaw;      /*!< 速度原始反馈，换算需按驱动器 VMAX。 */
  uint32_t Frames, LastTick; /*!< 反馈计数与最近到达时间。 */
  uint32_t TxOK, TxFailed;   /*!< CAN 发送完成与发送错误次数。 */
  uint16_t SwitchRaw;        /*!< ET08 CH5 原始值，用于核对物理拨杆映射。 */
  uint8_t SwitchCombined;    /*!< SA/SB 六档索引，0 至 5。 */
  uint8_t TxPending;         /*!< Yaw 帧当前是否在硬件邮箱等待完成。 */
  uint8_t LastCommand;       /*!< 0 相对角速度给定，0x33 参数读取，0xFC 使能，0xFD 失能。 */
  uint32_t EnableRequests;   /*!< 已成功入队的使能指令次数。 */
  uint32_t EnableTimeouts;   /*!< 发出使能后 200 ms 内未确认成功的次数。 */
  uint32_t BlockMask;        /*!< 阻止运行的条件位图，定义见 Yaw 测试说明。 */
  uint8_t WorldHold;         /*!< 1 为世界航向保持，2 为退出小陀螺的延续阶段，0 为相对角控制。 */
  uint8_t HeadingValid;      /*!< 上板姿态与下板角速度快照仍有效。 */
  float WorldHeadingRad;     /*!< 当前上板航向，rad。 */
  float WorldTargetRad;      /*!< 世界航向目标，rad。 */
  float BodyRateRadps;       /*!< 补偿采用的下板实测角速度，rad/s。 */
} Gimbal_YawStatusTypeDef;

extern volatile Gimbal_YawStatusTypeDef gimbal_yaw_status;

int Gimbal_YawFormat(char *line, size_t size);
HAL_StatusTypeDef Gimbal_YawTestInit(CAN_HandleTypeDef *can);
void Gimbal_YawTestPoll(bool keyboardOverride);
void Gimbal_YawParseFeedback(CAN_HandleTypeDef *can, const CAN_RxHeaderTypeDef *header,
                             const uint8_t data[8]);
void Gimbal_YawSetForwardRequest(bool enabled);
bool Gimbal_YawForwardReached(void);
bool Gimbal_YawRelativeForwardAngle(float *angleRad);
void Gimbal_YawSetExternalHeading(bool valid, float headingRad, float yawRateRadps,
                                 float bodyYawRateRadps);

#endif /* YAW_AXIS_H */
