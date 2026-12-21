/**
  * @file    Fold_Sequence.c
  * @brief   采用同事的俯仰、Yaw、颈部折叠顺序，处理取消、超时与遥测失效。
  */
#include "Gimbal/Fold_Sequence.h"
#include <math.h>
#include <stddef.h>

/** @brief 填写同事整车版本的等待时长和本车已接纳的折叠目标。 */
void FoldSequence_StructInit(FoldSequence_InitTypeDef *config)
{
  if (config == NULL) return;
  *config = (FoldSequence_InitTypeDef){
    .PitchTimeoutMs = 5000U, .YawTimeoutMs = 5000U, .FoldTimeoutMs = 8000U,
    .FoldTargetRad = -1.064508f, .TargetToleranceRad = 0.05f
  };
}

/** @brief 校验配置并初始化调用者的协调实例。 */
bool FoldSequence_Init(FoldSequence_HandleTypeDef *handle, const FoldSequence_InitTypeDef *config)
{
  if (handle == NULL || config == NULL || config->PitchTimeoutMs == 0U ||
      config->YawTimeoutMs == 0U || config->FoldTimeoutMs == 0U ||
      !isfinite(config->FoldTargetRad) || !isfinite(config->TargetToleranceRad) ||
      config->TargetToleranceRad <= 0.0f) return false;
  *handle = (FoldSequence_HandleTypeDef){.Init = *config};
  return true;
}

/** @brief 更新一次动作快照，预动作超时保持升起，折叠过程故障时请求停止。 */
void FoldSequence_Update(FoldSequence_HandleTypeDef *handle, uint32_t now,
                          const FoldSequence_InputTypeDef *input)
{
  if (handle == NULL || input == NULL) return;
  handle->Action = input->RequestedAction;
  handle->YawForward = handle->PermitFold = false;
  if (!input->Authorized || input->RequestedAction > 2U)
  {
    handle->Phase = FOLD_SEQUENCE_IDLE;
    handle->Action = handle->PreviousAction = 0U;
    return;
  }
  if (input->RequestedAction != 1U)
  {
    handle->Phase = FOLD_SEQUENCE_IDLE;
    handle->PreviousAction = input->RequestedAction;
    return;
  }

  bool pitchReady = input->StatusValid && input->UpperPhase == 4U &&
      (input->UpperFlags & 0x80U) != 0U;
  bool folded = input->StatusValid && input->UpperPhase == 4U &&
      (input->UpperFlags & 0x40U) != 0U && isfinite(input->UpperTargetRad) &&
      fabsf(input->UpperTargetRad - handle->Init.FoldTargetRad) <= handle->Init.TargetToleranceRad;
  if (handle->Phase != FOLD_SEQUENCE_IDLE && input->StatusValid && input->UpperPhase == 5U)
  {
    handle->Phase = FOLD_SEQUENCE_FAULT;
  }
  switch (handle->Phase)
  {
    case FOLD_SEQUENCE_IDLE:
      if (!folded && (handle->PreviousAction == 2U || input->Raised || pitchReady))
      {
        handle->Phase = FOLD_SEQUENCE_PITCH;
        handle->PhaseTick = now;
      }
      break;
    case FOLD_SEQUENCE_PITCH:
      if (pitchReady)
      {
        handle->Phase = FOLD_SEQUENCE_YAW;
        handle->PhaseTick = now;
      }
      else if (now - handle->PhaseTick >= handle->Init.PitchTimeoutMs)
      {
        handle->Phase = FOLD_SEQUENCE_HOLD;
      }
      break;
    case FOLD_SEQUENCE_YAW:
      if (pitchReady && input->YawReached)
      {
        handle->Phase = FOLD_SEQUENCE_FOLDING;
        handle->PhaseTick = now;
      }
      else if (now - handle->PhaseTick >= handle->Init.YawTimeoutMs)
      {
        handle->Phase = FOLD_SEQUENCE_HOLD;
      }
      break;
    case FOLD_SEQUENCE_FOLDING:
      if (!input->StatusValid || input->UpperPhase != 4U || !input->YawAvailable ||
          now - handle->PhaseTick >= handle->Init.FoldTimeoutMs)
      {
        handle->Phase = FOLD_SEQUENCE_FAULT;
      }
      else if (folded)
      {
        handle->Phase = FOLD_SEQUENCE_IDLE;
      }
      break;
    case FOLD_SEQUENCE_HOLD:
    case FOLD_SEQUENCE_FAULT:
      break;
  }
  handle->PreviousAction = input->RequestedAction;
  handle->YawForward = (handle->Phase == FOLD_SEQUENCE_YAW && pitchReady) ||
      handle->Phase == FOLD_SEQUENCE_FOLDING;
  handle->PermitFold = handle->Phase == FOLD_SEQUENCE_FOLDING && pitchReady && input->YawReached;
  if (handle->Phase == FOLD_SEQUENCE_HOLD) handle->Action = 2U;
  if (handle->Phase == FOLD_SEQUENCE_FAULT) handle->Action = 0U;
}
