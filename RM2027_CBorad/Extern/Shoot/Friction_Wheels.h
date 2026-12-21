/**
  * @file    Friction_Wheels.h
  * @brief   上板双 M3508 摩擦轮速度环，参数沿用 test/shoot 台架默认值。
  */
#ifndef FRICTION_WHEELS_H
#define FRICTION_WHEELS_H

#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 上板 CAN2 车上映射：右/左 C620 ID 3/4，反馈 0x203/0x204；实车两轮方向均需取反。 */
#ifndef FRICTION_RIGHT_ID
#define FRICTION_RIGHT_ID 3U
#endif
#ifndef FRICTION_LEFT_ID
#define FRICTION_LEFT_ID 4U
#endif
#ifndef FRICTION_SIGN_RIGHT
#define FRICTION_SIGN_RIGHT (-1.0f)
#endif
#ifndef FRICTION_SIGN_LEFT
#define FRICTION_SIGN_LEFT (+1.0f)
#endif

/* 以下默认值来自 /home/zxq/e/material/RoboMaster/test/shoot/src/app_config.h。 */
#ifndef FRICTION_TARGET_RPM
#define FRICTION_TARGET_RPM 4000.0f  /* 按用户要求设为 4000 rpm。 */
#endif
#ifndef FRICTION_RAMP_RPM_S
#define FRICTION_RAMP_RPM_S 4000.0f  /* 同步斜坡，约 1 s 到目标。 */
#endif
#ifndef FRICTION_KP_RIGHT
#define FRICTION_KP_RIGHT 1.5f
#endif
#ifndef FRICTION_KI_RIGHT
#define FRICTION_KI_RIGHT 1.5f
#endif
#ifndef FRICTION_KD_RIGHT
#define FRICTION_KD_RIGHT 0.0f
#endif
#ifndef FRICTION_KP_LEFT
#define FRICTION_KP_LEFT 1.5f
#endif
#ifndef FRICTION_KI_LEFT
#define FRICTION_KI_LEFT 1.5f
#endif
#ifndef FRICTION_KD_LEFT
#define FRICTION_KD_LEFT 0.1f
#endif
#ifndef FRICTION_OUTPUT_LIMIT
#define FRICTION_OUTPUT_LIMIT 8000.0f
#endif
#ifndef FRICTION_FB_ALPHA_1MS
#define FRICTION_FB_ALPHA_1MS 0.10f
#endif
#ifndef FRICTION_D_ALPHA_1MS
#define FRICTION_D_ALPHA_1MS 0.10f
#endif
#ifndef FRICTION_START_FF_RAW
#define FRICTION_START_FF_RAW 400.0f
#endif
#ifndef FRICTION_START_FF_RPM_WIN
#define FRICTION_START_FF_RPM_WIN 50.0f
#endif
#ifndef FRICTION_FEEDBACK_TIMEOUT_MS
#define FRICTION_FEEDBACK_TIMEOUT_MS 100U
#endif
/* 就绪窗口与稳定时间为本车接入选择值，待空载实测确认。 */
/* 停止请求后的主动制动：比例反向电流，限幅与结束条件。 */
#ifndef FRICTION_BRAKE_KP_RAW_PER_RPM
#define FRICTION_BRAKE_KP_RAW_PER_RPM 2.0f
#endif
#ifndef FRICTION_BRAKE_LIMIT
#define FRICTION_BRAKE_LIMIT 10000.0f
#endif
#ifndef FRICTION_BRAKE_SPEED_RPM
#define FRICTION_BRAKE_SPEED_RPM 60.0f
#endif
#ifndef FRICTION_BRAKE_HOLD_MS
#define FRICTION_BRAKE_HOLD_MS 80U
#endif
#ifndef FRICTION_BRAKE_TIMEOUT_MS
#define FRICTION_BRAKE_TIMEOUT_MS 1500U
#endif
#ifndef FRICTION_READY_WINDOW_RPM
#define FRICTION_READY_WINDOW_RPM 150.0f /* 高速 2000 rpm 下按比例放宽到 ±150 rpm。 */
#endif
#ifndef FRICTION_READY_STABLE_MS
#define FRICTION_READY_STABLE_MS 100U
#endif

#define FRICTION_SEND_PERIOD_MS 10U    /*!< 摩擦轮常规指令发送间隔，ms。 */

enum { FRICTION_WHEEL_RIGHT = 0, FRICTION_WHEEL_LEFT = 1, FRICTION_WHEEL_COUNT = 2 };

typedef struct
{
  int16_t RawRPM;               /*!< C620 原始转子 rpm。 */
  int16_t CurrentRaw;           /*!< C620 反馈电流原始值。 */
  int16_t Output;               /*!< 当前控制计算得到的电流原始给定。 */
  uint8_t Temperature;          /*!< 电调温度，℃。 */
  uint8_t ErrorCode;            /*!< C620 状态/错误码。 */
  bool Seen;                    /*!< 上电后收到过反馈。 */
  uint32_t LastRxTick;          /*!< 最近反馈时刻，ms。 */
  float FilteredRPM;            /*!< 低通后的反馈 rpm。 */
  float PreviousFilteredRPM;    /*!< 上一控制周期低通反馈 rpm。 */
  float DerivativeFiltered;     /*!< 低通后的反馈微分项。 */
  float TargetRPM;              /*!< 斜坡后的逻辑目标 rpm。 */
  float FinalTargetRPM;         /*!< 含安装方向的逻辑目标 rpm。 */
  float Integral;               /*!< 积分输出，C620 原始单位。 */
} Friction_WheelState;

bool Friction_Init(CAN_HandleTypeDef *can);
HAL_StatusTypeDef Friction_ConfigureFilter(CAN_HandleTypeDef *can);
bool Friction_ParseFeedback(const CAN_RxHeaderTypeDef *header, const uint8_t data[8]);
bool Friction_SendDue(uint32_t now, bool enable);
void Friction_Poll(uint32_t now, bool enable);
bool Friction_IsRunning(void);
bool Friction_IsReady(void);
bool Friction_HasFault(void);
uint8_t Friction_FeedbackMask(void);
const Friction_WheelState *Friction_GetWheel(unsigned index);

#ifdef __cplusplus
}
#endif

#endif /* FRICTION_WHEELS_H */
