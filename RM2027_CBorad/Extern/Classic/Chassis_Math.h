/**
  * @file    Chassis_Math.h
  * @brief   全向底盘小陀螺的旋转优先轮速分配接口。
  */
#ifndef CHASSIS_MATH_H
#define CHASSIS_MATH_H                   /*!< 防止重复包含底盘数学接口。 */

#include "OmniWheel.h"
#include <stdint.h>

typedef enum
{
  CHASSIS_GIMBAL_HEADING_NONE,            /*!< 夹角无效，使用车体系平移。 */
  CHASSIS_GIMBAL_HEADING_ENCODER,         /*!< Yaw 编码器相对机械正前方的夹角。 */
  CHASSIS_GIMBAL_HEADING_DUAL_IMU         /*!< 上板航向减下板航向的备用夹角。 */
} Chassis_GimbalHeadingSource;

/** @brief 将枪口系平移旋转至车体系，角度 rad、逆时针为正，平移输入输出使用同一单位。 */
void Chassis_RotateTranslation(float yawRelativeRad, float *forwardMps, float *leftMps);
/** @brief 优先有限编码器角，其次有限双 IMU 角，输出归一化夹角与选中来源，均失效时输出零。 */
Chassis_GimbalHeadingSource Chassis_SelectGimbalHeading(bool encoderValid, float encoderRad,
    bool imuValid, float imuRelativeRad, float *relativeRad);

/**
  * @brief  先分配旋转轮速，再按剩余额度同比缩放平移轮速。
  * @param  geometry 四轮几何参数，长度单位 m。
  * @param  bodyForwardMps 车体系前进速度，m/s。
  * @param  bodyLeftMps 车体系左移速度，m/s。
  * @param  spinRadps 车体逆时针角速度，rad/s，可传入闭环输出。
  * @param  reduction 转子转速与轮轴转速的正减速比。
  * @param  maxRotorRpm 单轮目标转子转速绝对值上限，rpm，须大于零。
  * @param  targetRPM 输出右前、左前、左后、右后四轮目标转子 rpm。
  * @param  translationScale 可为 NULL，输出平移缩放比例 [0, 1]。
  * @param  saturated 可为 NULL，输出位 0 表示旋转限幅，位 1 表示平移缩放。
  * @retval true 成功，false 参数无效或计算溢出，输出保留原值。
  * @note   轮速正方向沿绕底盘中心逆时针的切向，由调用者映射电机方向。
  */
bool Chassis_MixOmniTargets(const OmniWheel_InitTypeDef *geometry,
                            float bodyForwardMps, float bodyLeftMps, float spinRadps,
                            float reduction, float maxRotorRpm,
                            float targetRPM[4], float *translationScale, uint8_t *saturated);

#endif /* CHASSIS_MATH_H */
