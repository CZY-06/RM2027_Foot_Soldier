/**
  * @file    Chassis_Math.c
  * @brief   采用同事整车版本的旋转优先算法分配四轮目标转速。
  */
#include "Classic/Chassis_Math.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define TWO_PI_RAD 6.28318530717958647692f /*!< 轮轴一圈对应的弧度。 */

/** @brief 将枪口坐标系平移旋转到车体系，夹角逆时针为正，输入输出单位相同。 */
void Chassis_RotateTranslation(float yawRelativeRad, float *forwardMps, float *leftMps)
{
  if (forwardMps == NULL || leftMps == NULL) return;
  if (!isfinite(yawRelativeRad) || !isfinite(*forwardMps) || !isfinite(*leftMps))
  {
    *forwardMps = *leftMps = 0.0f;
    return;
  }
  float angle = remainderf(yawRelativeRad, TWO_PI_RAD);
  float cosine = cosf(angle), sine = sinf(angle);
  float forward = *forwardMps, left = *leftMps;
  *forwardMps = cosine * forward - sine * left;
  *leftMps = sine * forward + cosine * left;
}

/** @brief 优先选择有限的编码器夹角，其次采用双 IMU，失效时输出车体系零参考。 */
Chassis_GimbalHeadingSource Chassis_SelectGimbalHeading(bool encoderValid, float encoderRad,
    bool imuValid, float imuRelativeRad, float *relativeRad)
{
  if (relativeRad == NULL) return CHASSIS_GIMBAL_HEADING_NONE;
  if (encoderValid && isfinite(encoderRad))
  {
    *relativeRad = remainderf(encoderRad, TWO_PI_RAD);
    return CHASSIS_GIMBAL_HEADING_ENCODER;
  }
  if (imuValid && isfinite(imuRelativeRad))
  {
    *relativeRad = remainderf(imuRelativeRad, TWO_PI_RAD);
    return CHASSIS_GIMBAL_HEADING_DUAL_IMU;
  }
  *relativeRad = 0.0f;
  return CHASSIS_GIMBAL_HEADING_NONE;
}

/** @brief 旋转先占用单轮转速额度，二维平移共用同一缩放比例。 */
bool Chassis_MixOmniTargets(const OmniWheel_InitTypeDef *geometry,
                            float bodyForwardMps, float bodyLeftMps, float spinRadps,
                            float reduction, float maxRotorRpm,
                            float targetRPM[4], float *translationScale, uint8_t *saturated)
{
  if (geometry == NULL || targetRPM == NULL || !isfinite(bodyForwardMps) ||
      !isfinite(bodyLeftMps) || !isfinite(spinRadps) || !isfinite(reduction) ||
      reduction <= 0.0f || !isfinite(maxRotorRpm) || maxRotorRpm <= 0.0f)
  {
    return false;
  }
  ChassisVelocity_TypeDef translation = {
    .ForwardMps = bodyForwardMps, .LeftMps = bodyLeftMps, .YawRadps = 0.0f
  };
  ChassisVelocity_TypeDef rotation = {
    .ForwardMps = 0.0f, .LeftMps = 0.0f, .YawRadps = spinRadps
  };
  WheelSpeed_TypeDef translationWheels, rotationWheels;
  if (!OmniWheel_Inverse(geometry, &translation, &translationWheels) ||
      !OmniWheel_Inverse(geometry, &rotation, &rotationWheels))
  {
    return false;
  }

  const float rpmPerRadps = 60.0f * reduction / TWO_PI_RAD;
  float translationRPM[WHEEL_COUNT], rotationRPM[WHEEL_COUNT];
  float rotationPeakRPM = 0.0f;
  for (unsigned i = 0U; i < WHEEL_COUNT; ++i)
  {
    translationRPM[i] = translationWheels.Radps[i] * rpmPerRadps;
    rotationRPM[i] = rotationWheels.Radps[i] * rpmPerRadps;
    if (!isfinite(translationRPM[i]) || !isfinite(rotationRPM[i])) return false;
    rotationPeakRPM = fmaxf(rotationPeakRPM, fabsf(rotationRPM[i]));
  }

  uint8_t saturationFlags = 0U;
  if (rotationPeakRPM > maxRotorRpm)
  {
    const float rotationScale = maxRotorRpm / rotationPeakRPM;
    for (unsigned i = 0U; i < WHEEL_COUNT; ++i)
    {
      rotationRPM[i] *= rotationScale;
    }
    saturationFlags |= 1U;
  }

  float scale = 1.0f;
  for (unsigned i = 0U; i < WHEEL_COUNT; ++i)
  {
    if (translationRPM[i] > 0.0f)
    {
      scale = fminf(scale, (maxRotorRpm - rotationRPM[i]) / translationRPM[i]);
    }
    else if (translationRPM[i] < 0.0f)
    {
      scale = fminf(scale, (-maxRotorRpm - rotationRPM[i]) / translationRPM[i]);
    }
  }
  scale = fmaxf(0.0f, fminf(1.0f, scale));
  if (scale < 1.0f) saturationFlags |= 2U;

  /* 四轮全部校验后再提交结果，计算失败时由调用者统一处理停车。 */
  float result[WHEEL_COUNT];
  for (unsigned i = 0U; i < WHEEL_COUNT; ++i)
  {
    result[i] = rotationRPM[i] + scale * translationRPM[i];
    if (!isfinite(result[i]) || fabsf(result[i]) > maxRotorRpm + 0.01f) return false;
    result[i] = fmaxf(-maxRotorRpm, fminf(maxRotorRpm, result[i]));
  }
  memcpy(targetRPM, result, sizeof(result));
  if (translationScale != NULL) *translationScale = scale;
  if (saturated != NULL) *saturated = saturationFlags;
  return true;
}
