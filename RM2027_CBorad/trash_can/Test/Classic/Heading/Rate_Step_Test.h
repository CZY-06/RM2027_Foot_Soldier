/**
  * @file    Rate_Step_Test.h
  * @brief   独立底盘调试环境的角速度阶跃序列。
  */
#ifndef RATE_STEP_TEST_H
#define RATE_STEP_TEST_H                    /*!< 防止重复包含 Rate_Step_Test.h。 */

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
  float Forward, Turn;                     /*!< 测试平移与转向杆量，归一化值。 */
  float HeadingStepRad;                    /*!< 本轮一次性相对航向阶跃，rad。 */
} HeadingTune_OutputTypeDef;

bool HeadingTune_Poll(uint32_t now, uint8_t key, bool allowed, bool holding, HeadingTune_OutputTypeDef *output);
bool RateStepTest_Poll(uint32_t now, bool trigger, bool allowed, float *turn);
#endif
