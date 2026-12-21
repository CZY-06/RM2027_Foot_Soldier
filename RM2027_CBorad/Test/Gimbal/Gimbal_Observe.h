/**
  * @file    Gimbal_Observe.h
  * @brief   上层板折叠与俯仰角度观察。
  */
#ifndef GIMBAL_OBSERVE_H
#define GIMBAL_OBSERVE_H                  /*!< 防止重复包含 Gimbal_Observe.h。 */

#include "stm32f4xx_hal.h"

typedef struct
{
  uint8_t Online;          /*!< 最近 100 ms 内收到有效反馈。 */
  uint8_t State;           /*!< DM4310 状态码，0 表示失能，1 表示使能。 */
  uint16_t PositionRaw;    /*!< 输出轴绝对位置原始值。 */
  float PositionMax;      /*!< 从各自驱动器读取的 PMAX。 */
  uint8_t RangeReceived;   /*!< 已读取有效 PMAX，之后角度字段才有效。 */
  float PositionRad;       /*!< 按本电机 PMAX 换算的角度，未读取量程前为零。 */
  float OriginRad;        /*!< 本次连续测量的起始角度。 */
  float UnwrappedRad;     /*!< 起始角度加累计行程，跨编码边界时连续。 */
  float MinPositionRad;   /*!< 本次连续测量的最小展开位置。 */
  float MaxPositionRad;   /*!< 本次连续测量的最大展开位置。 */
  uint32_t Segment;       /*!< 连续测量段编号；量程变化或反馈恢复后递增。 */
  float TravelFromStart;   /*!< 从本次上电首次读数开始的展开角度变化。 */
  float MinTravel;         /*!< 本次手动检查记录到的最小相对角度。 */
  float MaxTravel;         /*!< 本次手动检查记录到的最大相对角度。 */
  uint32_t LastTick;       /*!< 最近反馈到达时间。 */
  uint32_t Frames;         /*!< 有效反馈帧计数。 */
} Gimbal_FoldFeedbackTypeDef;

extern volatile Gimbal_FoldFeedbackTypeDef gimbal_fold_feedback;
extern volatile Gimbal_FoldFeedbackTypeDef gimbal_pitch_feedback;

HAL_StatusTypeDef Gimbal_TestInit(CAN_HandleTypeDef *can, UART_HandleTypeDef *uart);
void Gimbal_TestPoll(void);
void Gimbal_TestReport(void);

#endif /* GIMBAL_OBSERVE_H */
