/**
  * @file    test_chassis_math.c
  * @brief   验证旋转优先轮速分配、平移方向与非法参数处理。
  */
#include "Classic/Chassis_Math.h"
#include <assert.h>
#include <float.h>
#include <math.h>
#include <stdio.h>

static const OmniWheel_InitTypeDef geometry = {
  .WheelRadiusM = 0.076f, .CentreDistanceM = 0.250f
};
static const float reduction = 268.0f / 17.0f;
static const float maxRPM = 6500.0f;

static void TestRotationAndReference(void)
{
  const float pi = 3.14159265359f;
  for (int degree = -360; degree <= 360; ++degree)
  {
    const float angle = degree * pi / 180.0f;
    float forward = 0.3f, left = -0.2f;
    Chassis_RotateTranslation(angle, &forward, &left);
    assert(fabsf(hypotf(forward, left) - hypotf(0.3f, -0.2f)) < 0.00001f);
    assert(fabsf(forward - (cosf(angle) * 0.3f + sinf(angle) * 0.2f)) < 0.00001f);
    assert(fabsf(left - (sinf(angle) * 0.3f - cosf(angle) * 0.2f)) < 0.00001f);
    float targets[4], scale;
    assert(Chassis_MixOmniTargets(&geometry, forward * 3.8f, left * 3.8f, 3.0f,
                                  reduction, maxRPM, targets, &scale, NULL));
    WheelSpeed_TypeDef wheels;
    for (unsigned i = 0U; i < WHEEL_COUNT; ++i)
      wheels.Radps[i] = targets[i] * 6.28318530718f / (60.0f * reduction);
    ChassisVelocity_TypeDef body;
    assert(OmniWheel_Forward(&geometry, &wheels, &body));
    Chassis_RotateTranslation(-angle, &body.ForwardMps, &body.LeftMps);
    assert(fabsf(body.ForwardMps - scale * 3.8f * 0.3f) < 0.0001f);
    assert(fabsf(body.LeftMps + scale * 3.8f * 0.2f) < 0.0001f);
    assert(fabsf(body.YawRadps - 3.0f) < 0.0001f);
  }
  float relative, forward = 1.0f, left = 0.0f;
  assert(Chassis_SelectGimbalHeading(true, pi * 0.5f, true, -pi * 0.5f, &relative) ==
      CHASSIS_GIMBAL_HEADING_ENCODER);
  Chassis_RotateTranslation(relative, &forward, &left);
  assert(fabsf(forward) < 0.00001f && fabsf(left - 1.0f) < 0.00001f);
  assert(Chassis_SelectGimbalHeading(false, 0.0f, true, -pi * 0.5f, &relative) ==
      CHASSIS_GIMBAL_HEADING_DUAL_IMU);
  assert(fabsf(relative + pi * 0.5f) < 0.00001f);
  assert(Chassis_SelectGimbalHeading(true, NAN, true, 0.4f, &relative) ==
      CHASSIS_GIMBAL_HEADING_DUAL_IMU);
  assert(Chassis_SelectGimbalHeading(false, 0.0f, true, INFINITY, &relative) ==
      CHASSIS_GIMBAL_HEADING_NONE && relative == 0.0f);
  assert(Chassis_SelectGimbalHeading(false, 0.0f, false, 0.0f, &relative) ==
      CHASSIS_GIMBAL_HEADING_NONE && relative == 0.0f);
  assert(Chassis_SelectGimbalHeading(true, 1.0f, true, 0.0f, NULL) == CHASSIS_GIMBAL_HEADING_NONE);
  Chassis_RotateTranslation(NAN, &forward, &left);
  assert(forward == 0.0f && left == 0.0f);
  forward = INFINITY;
  left = 1.0f;
  Chassis_RotateTranslation(0.0f, &forward, &left);
  assert(forward == 0.0f && left == 0.0f);
  Chassis_RotateTranslation(0.0f, NULL, &left);
  Chassis_RotateTranslation(0.0f, &forward, NULL);
}

static void TestMix(void)
{
  const float translationInputs[] = {-3.8f, 0.0f, 3.8f};
  const float spinInputs[] = {-20.0f, -3.0f, 0.0f, 3.0f, 20.0f};
  const float rpmPerRadps = 60.0f * reduction / 6.28318530717958647692f;

  for (unsigned forward = 0U; forward < 3U; ++forward)
  {
    for (unsigned left = 0U; left < 3U; ++left)
    {
      for (unsigned spin = 0U; spin < 5U; ++spin)
      {
        ChassisVelocity_TypeDef translation = {
          .ForwardMps = translationInputs[forward], .LeftMps = translationInputs[left]
        };
        WheelSpeed_TypeDef translationWheels;
        assert(OmniWheel_Inverse(&geometry, &translation, &translationWheels));
        float rotationRPM = spinInputs[spin] * geometry.CentreDistanceM /
            geometry.WheelRadiusM * rpmPerRadps;
        const bool rotationLimited = fabsf(rotationRPM) > maxRPM;
        rotationRPM = fmaxf(-maxRPM, fminf(maxRPM, rotationRPM));

        float targets[WHEEL_COUNT], scale;
        uint8_t saturated;
        assert(Chassis_MixOmniTargets(&geometry, translation.ForwardMps, translation.LeftMps,
                                      spinInputs[spin], reduction, maxRPM,
                                      targets, &scale, &saturated));
        assert(scale >= 0.0f && scale <= 1.0f);
        assert(((saturated & 1U) != 0U) == rotationLimited);
        assert(((saturated & 2U) != 0U) == (scale < 1.0f));
        WheelSpeed_TypeDef combinedWheels;
        for (unsigned i = 0U; i < WHEEL_COUNT; ++i)
        {
          const float expectedRPM = rotationRPM + scale * translationWheels.Radps[i] * rpmPerRadps;
          assert(fabsf(targets[i] - expectedRPM) < 0.01f);
          assert(fabsf(targets[i]) <= maxRPM);
          combinedWheels.Radps[i] = targets[i] / rpmPerRadps;
        }
        ChassisVelocity_TypeDef actual;
        assert(OmniWheel_Forward(&geometry, &combinedWheels, &actual));
        assert(fabsf(actual.ForwardMps - scale * translation.ForwardMps) < 0.0001f);
        assert(fabsf(actual.LeftMps - scale * translation.LeftMps) < 0.0001f);
        const float expectedSpin = rotationRPM / rpmPerRadps *
            geometry.WheelRadiusM / geometry.CentreDistanceM;
        assert(fabsf(actual.YawRadps - expectedSpin) < 0.0001f);
      }
    }
  }

  /* 当前满杆前进和小陀螺同时输入时须限制平移，保持旋转分量。 */
  float targets[WHEEL_COUNT], scale;
  uint8_t saturated;
  assert(Chassis_MixOmniTargets(&geometry, 3.8f, 0.0f, 3.0f, reduction, maxRPM,
                                targets, &scale, &saturated));
  assert(scale < 1.0f && saturated == 2U);

  /* 未饱和时与原始逆解一致，可省略两个观测输出。 */
  ChassisVelocity_TypeDef velocity = {.ForwardMps = 1.0f, .LeftMps = 0.5f, .YawRadps = 3.0f};
  WheelSpeed_TypeDef wheels;
  assert(OmniWheel_Inverse(&geometry, &velocity, &wheels));
  assert(Chassis_MixOmniTargets(&geometry, velocity.ForwardMps, velocity.LeftMps,
                                velocity.YawRadps, reduction, maxRPM, targets, NULL, NULL));
  for (unsigned i = 0U; i < WHEEL_COUNT; ++i)
  {
    assert(fabsf(targets[i] - wheels.Radps[i] * rpmPerRadps) < 0.01f);
  }
}

static void TestInvalidInputs(void)
{
  float targets[WHEEL_COUNT] = {1.0f, 2.0f, 3.0f, 4.0f};
  float scale = -1.0f;
  uint8_t saturated = 0xFFU;
  const float invalidPositive[] = {0.0f, -1.0f, NAN, INFINITY};
  for (unsigned i = 0U; i < 4U; ++i)
  {
    assert(!Chassis_MixOmniTargets(&geometry, 1.0f, 0.0f, 3.0f, invalidPositive[i], maxRPM,
                                   targets, &scale, &saturated));
    assert(!Chassis_MixOmniTargets(&geometry, 1.0f, 0.0f, 3.0f, reduction, invalidPositive[i],
                                   targets, &scale, &saturated));
    OmniWheel_InitTypeDef invalidGeometry = geometry;
    invalidGeometry.WheelRadiusM = invalidPositive[i];
    assert(!Chassis_MixOmniTargets(&invalidGeometry, 1.0f, 0.0f, 3.0f, reduction, maxRPM,
                                   targets, &scale, &saturated));
    invalidGeometry = geometry;
    invalidGeometry.CentreDistanceM = invalidPositive[i];
    assert(!Chassis_MixOmniTargets(&invalidGeometry, 1.0f, 0.0f, 3.0f, reduction, maxRPM,
                                   targets, &scale, &saturated));
  }
  assert(!Chassis_MixOmniTargets(NULL, 1.0f, 0.0f, 3.0f, reduction, maxRPM,
                                 targets, &scale, &saturated));
  assert(!Chassis_MixOmniTargets(&geometry, 1.0f, 0.0f, 3.0f, reduction, maxRPM,
                                 NULL, &scale, &saturated));
  assert(!Chassis_MixOmniTargets(&geometry, NAN, 0.0f, 3.0f, reduction, maxRPM,
                                 targets, &scale, &saturated));
  assert(!Chassis_MixOmniTargets(&geometry, 1.0f, INFINITY, 3.0f, reduction, maxRPM,
                                 targets, &scale, &saturated));
  assert(!Chassis_MixOmniTargets(&geometry, 1.0f, 0.0f, -INFINITY, reduction, maxRPM,
                                 targets, &scale, &saturated));
  assert(!Chassis_MixOmniTargets(&geometry, 1.0f, 0.0f, 3.0f, FLT_MAX, maxRPM,
                                 targets, &scale, &saturated));
  for (unsigned i = 0U; i < WHEEL_COUNT; ++i) assert(targets[i] == (float)(i + 1U));
  assert(scale == -1.0f && saturated == 0xFFU);
}

int main(void)
{
  TestMix();
  TestInvalidInputs();
  TestRotationAndReference();
  puts("Chassis math: reference selection, 721-angle rotation/mixing, priority, limits and invalid inputs PASS");
  return 0;
}
