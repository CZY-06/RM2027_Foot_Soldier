/**
  * @file    Neck_Tune.h
  * @brief   独立颈部调参固件的串口、CAN1 与 JustFloat 接口。
  */
#ifndef NECK_TUNE_H
#define NECK_TUNE_H                         /*!< 防止重复包含。 */

#include "Two_Board.h"

#define NECK_TUNE_ID 0x112U                 /*!< 与折叠动作共用的 CAN1 标准 ID。 */
#define NECK_TUNE_MAGIC 0xB2U                /*!< DLC8 调参帧标记。 */
#define NECK_TUNE_ADJUST 1U                  /*!< 增益步进操作码。 */
#define NECK_TUNE_DUPLICATE_MS 500U          /*!< 上板拒绝相同序号重发的最长时间，ms。 */
#define NECK_TUNE_WAVE_MS 5U                 /*!< 独立诊断任务与 JustFloat 的标称周期，ms。 */
#define NECK_TUNE_P_STEP 0.05f               /*!< 一次 P 步进，1/s。 */
#define NECK_TUNE_I_STEP 0.02f               /*!< 一次 I 步进，1/s²。 */
#define NECK_TUNE_D_STEP 0.01f               /*!< 一次 D 步进。 */

void NeckTune_ReadKey(uint8_t key, uint32_t now);
void NeckTune_Cancel(void);
void NeckTune_ControlPoll(CAN_HandleTypeDef *bus, uint32_t now, bool online);
bool NeckTune_WaveActive(void);
bool NeckTune_Report(uint32_t now, const TwoBoard_FoldTelemetryTypeDef *fold);

#endif
