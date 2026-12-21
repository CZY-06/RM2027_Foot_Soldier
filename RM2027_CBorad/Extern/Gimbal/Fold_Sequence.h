/**
  * @file    Fold_Sequence.h
  * @brief   下板折叠前俯仰归水平、Yaw 回正与折叠许可状态机。
  */
#ifndef FOLD_SEQUENCE_H
#define FOLD_SEQUENCE_H                  /*!< 防止重复包含折叠协调接口。 */

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
  FOLD_SEQUENCE_IDLE,                    /*!< 等待升起到折叠请求。 */
  FOLD_SEQUENCE_PITCH,                   /*!< 上板颈部保持升起，等待俯仰水平。 */
  FOLD_SEQUENCE_YAW,                     /*!< 等待 Yaw 回机械正前方。 */
  FOLD_SEQUENCE_FOLDING,                 /*!< 允许颈部折叠，并维持 Yaw 回正。 */
  FOLD_SEQUENCE_HOLD,                    /*!< 预动作超时，保持升起，等待重新选择动作。 */
  FOLD_SEQUENCE_FAULT                    /*!< 折叠期间故障或超时，输出停止动作。 */
} FoldSequence_Phase;

typedef struct
{
  uint32_t PitchTimeoutMs;               /*!< 俯仰回水平等待上限，默认 5000 ms。 */
  uint32_t YawTimeoutMs;                 /*!< Yaw 回正等待上限，默认 5000 ms。 */
  uint32_t FoldTimeoutMs;                /*!< 许可后等待折叠完成的上限，默认 8000 ms。 */
  float FoldTargetRad;                   /*!< 颈部折叠目标，默认 −1.064508 rad。 */
  float TargetToleranceRad;              /*!< 用于识别折叠遥测目标的误差窗口，默认 0.05 rad。 */
} FoldSequence_InitTypeDef;

typedef struct
{
  bool Authorized;                      /*!< 本轮来源已接管且无急停。 */
  uint8_t RequestedAction;               /*!< 0 停止、1 折叠、2 升起。 */
  bool Raised;                          /*!< 上板当前已确认升起。 */
  bool StatusValid;                     /*!< 上板颈部状态遥测仍有效。 */
  uint8_t UpperPhase;                    /*!< 上板执行阶段，4 运行、5 故障。 */
  uint8_t UpperFlags;                    /*!< 状态位，0x40 到位，0x80 折叠前俯仰水平。 */
  float UpperTargetRad;                  /*!< 上板当前颈部目标，rad。 */
  bool YawReached;                      /*!< Yaw 已使能运行且新鲜反馈在机械回正容差内。 */
  bool YawAvailable;                    /*!< 折叠期间 Yaw 反馈新鲜、驱动器使能且无执行故障。 */
} FoldSequence_InputTypeDef;

typedef struct
{
  FoldSequence_InitTypeDef Init;         /*!< 调用者本实例配置。 */
  FoldSequence_Phase Phase;             /*!< 当前折叠协调阶段。 */
  uint32_t PhaseTick;                    /*!< 进入当前阶段的毫秒时刻。 */
  uint8_t PreviousAction;               /*!< 最近一次有效动作。 */
  uint8_t Action;                       /*!< 交给上板的动作，0 停止、1 折叠、2 升起。 */
  bool YawForward;                      /*!< 请求 Yaw 回正并保持，覆盖折叠过程。 */
  bool PermitFold;                      /*!< 本轮满足条件，可发送折叠许可。 */
} FoldSequence_HandleTypeDef;

void FoldSequence_StructInit(FoldSequence_InitTypeDef *config);
bool FoldSequence_Init(FoldSequence_HandleTypeDef *handle, const FoldSequence_InitTypeDef *config);
void FoldSequence_Update(FoldSequence_HandleTypeDef *handle, uint32_t now,
                          const FoldSequence_InputTypeDef *input);

#endif /* FOLD_SEQUENCE_H */
