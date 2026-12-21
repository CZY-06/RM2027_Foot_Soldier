/**
  * @file    Rate_Step_Test.c
  * @brief   按晚间交接的顺序产生正负角速度阶跃，输出为归一化杆量。
  */
#include "Rate_Step_Test.h"

#define RATE_STEP_DELAY_MS 500U             /*!< 开始后的零给定等待时间，ms。 */
#define RATE_STEP_PERIOD_MS 2000U           /*!< 相邻阶跃的起始间隔，ms。 */
#define RATE_STEP_ON_MS 1000U               /*!< 每次非零给定的持续时间，ms。 */
#define RATE_STEP_COUNT 6U                  /*!< 三档幅值，每档分别测试正向和反向。 */

/** @brief 推杆或失权立即取消；三种测试互斥，重复按键不重启序列。 */
bool HeadingTune_Poll(uint32_t now, uint8_t key, bool allowed, bool holding, HeadingTune_OutputTypeDef *out)
{
  static const float turns[RATE_STEP_COUNT] = {0.15f, -0.15f, 0.375f, -0.375f, 0.75f, -0.75f};
  static uint32_t started;
  static uint8_t mode, headingSteps;
  *out = (HeadingTune_OutputTypeDef){0};
  if (!allowed) mode = 0U;
  else if (!mode && (key == 'T' || key == 'H' || key == 'R'))
  {
    mode = key;
    started = now;
    headingSteps = 0U;
  }
  if (!mode) return false;
  uint32_t t = now - started;
  if (t < RATE_STEP_DELAY_MS) return true;
  if (mode == 'R')
  {
    uint32_t index = (t - RATE_STEP_DELAY_MS) / RATE_STEP_PERIOD_MS;
    if (index >= RATE_STEP_COUNT) mode = 0U;
    else if ((t - RATE_STEP_DELAY_MS) % RATE_STEP_PERIOD_MS < RATE_STEP_ON_MS) out->Turn = turns[index];
  }
  else if (mode == 'T')
  {
    /* 轮速测试（ms），每次使用同一组车体平移比例驱动四轮。 */
    if (t < 3000U || (t >= 11000U && t < 13500U)) out->Forward = 0.35f;
    else if ((t >= 4000U && t < 6500U) || (t >= 13500U && t < 15500U)) out->Forward = -0.35f;
    else if (t >= 7500U && t < 10000U) out->Forward = 0.75f;
    else if (t >= 17000U) mode = 0U;
  }
  else if (t < 14200U)
  {
    out->Forward = 0.15f;
    if (t >= 3500U && t < 3900U) out->Turn = 0.15f;
    if (t >= 6100U && t < 6500U) out->Turn = -0.15f;
    if (holding && headingSteps == 0U && t >= 9100U)
    {
      out->HeadingStepRad = 0.15f;
      headingSteps++;
    }
    else if (holding && headingSteps == 1U && t >= 11400U)
    {
      out->HeadingStepRad = -0.30f;
      headingSteps++;
    }
  }
  else mode = 0U;
  return mode != 0U;
}

/** @brief 保留原来的 R 单项测试接口。 */
bool RateStepTest_Poll(uint32_t now, bool trigger, bool allowed, float *turn)
{
  HeadingTune_OutputTypeDef out;
  bool active = HeadingTune_Poll(now, trigger ? 'R' : 0U, allowed, false, &out);
  *turn = out.Turn;
  return active;
}
