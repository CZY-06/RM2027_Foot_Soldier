/**
  * @file    Upper_Motor_Config.h
  * @brief   上板云台组与 Shoot 组的独立测试配置。
  */
#ifndef UPPER_MOTOR_CONFIG_H
#define UPPER_MOTOR_CONFIG_H              /*!< 防止重复包含 Upper_Motor_Config.h。 */

#include "DM_J4310_2EC_Driver.h"
#include "3508_Driver.h"

#define UPPER_FOLD_CAN_ID       1U        /*!< 上板 CAN2 上颈部/折叠电机的设备 ID；用户2026-12-14确认颈部=1。 */
#define UPPER_FOLD_MASTER_ID    1U        /*!< 折叠电机反馈帧的 CAN 标准 ID。 */
#define UPPER_PITCH_CAN_ID      2U        /*!< 上板 CAN2 上下巴电机的设备 ID；用户2026-12-14确认下巴=2。 */
#define UPPER_PITCH_MASTER_ID   2U        /*!< 下巴反馈 Master；2026-12-14寄存器读回为2。 */
#define UPPER_PITCH_HORIZONTAL_RAW 22921U /*!< 2026-12-13记录的“升起、俯仰水平”PITCH原始编码值。 */
#define UPPER_PITCH_HORIZONTAL_RAD (-3.756f) /*!< 按历史PMAX=12.5由raw换算的水平目标角，rad。 */
#define UPPER_PITCH_FOLD_HORIZONTAL_RAD (-2.780385f) /*!< 1219 交接的折叠水平角，raw=25479，rad。 */
#define UPPER_NECK_FOLD_CALIBRATION_RAD (-1.064508f) /*!< 1219 交接的颈部折叠角，raw=29977，rad。 */
#define UPPER_NECK_RAISED_RAD (-2.040f)   /*!< 升起标定时的颈部角度，rad。 */
#define UPPER_PITCH_HOLD_KP 100.0f         /*!< 下巴MIT位置保持比例增益。 */
#define UPPER_PITCH_HOLD_KD 5.0f          /*!< 下巴MIT位置保持阻尼。 */
#define UPPER_FRICTION_RIGHT_ID 3U        /*!< 上板右侧摩擦轮电调的设备 ID。 */
#define UPPER_FRICTION_LEFT_ID  4U        /*!< 上板左侧摩擦轮电调的设备 ID。 */
#define UPPER_FRICTION_REDUCTION 1.0f     /*!< 摩擦轮电机转速与轮体转速之比，直驱时为 1。 */

typedef struct
{
  DMJ4310_HandleTypeDef Fold;
  DMJ4310_HandleTypeDef Pitch;
} UpperGimbal_HandleTypeDef;

typedef struct
{
  M3508_HandleTypeDef FrictionRight;
  M3508_HandleTypeDef FrictionLeft;
} UpperShoot_HandleTypeDef;

HAL_StatusTypeDef UpperGimbal_Init(UpperGimbal_HandleTypeDef *motors, CAN_HandleTypeDef *can);
HAL_StatusTypeDef UpperShoot_Init(UpperShoot_HandleTypeDef *motors, CAN_HandleTypeDef *can);

#endif
