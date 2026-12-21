/**
  * @file    OperatingMode.c
  * @brief   A 选择遥控或键鼠，B/C/D 生成底盘、云台和 Shoot 输入意图。
  */
#include "Remote_Control/OperatingMode.h"
#include "Common/Uart1_Buffer.h"
#include <stdlib.h>
#include <string.h>

#define KEYBOARD_RX_BUDGET 64U            /*!< 每个控制周期最多解释 64 个 UART1 接收事件。 */

static Lower_ModeTypeDef mode = LOWER_ALL;
static Lower_ControlTypeDef control;
static uint32_t lastKeyTick, lastMouseTick, changeTick;
static bool wheelRequest, upperOnline, upperRaised, upperFrictionReady;
static bool cArmed, lastRaiseRequested;
static uint8_t lastStableC = ET08_SWITCH_UNKNOWN;
static uint8_t candidateC = ET08_SWITCH_UNKNOWN;
static uint32_t cChangeTick;
static float mouseYaw, mousePitch;
static char mouseFrame[24];
static unsigned mouseLength;
static bool mouseReceiving;

#if defined(RM2027_PID_TUNE_DIAG)
static uint8_t tuneKey;

/** @brief 取走本轮独立调试环境的串口阶跃键。 */
uint8_t LowerControl_TakeTuneKey(void)
{
  uint8_t requested = tuneKey;
  tuneKey = 0U;
  return requested;
}
#endif

const Lower_ControlTypeDef *LowerControl_Read(void) { return &control; }
Lower_ModeTypeDef LowerMode_Get(void) { return mode; }

/** @brief 上板状态来自带超时校验的 CAN1 接收结果。 */
void LowerControl_SetUpperState(bool online, bool raised, bool frictionReady)
{
  upperOnline = online;
  upperRaised = online && raised;
  upperFrictionReady = online && frictionReady;
}

void LowerControl_CancelKey(void)
{
  control.Key = 0U;
  control.WaitKey = true;
  wheelRequest = false;
  mouseYaw = mousePitch = 0.0f;
}

bool LowerControl_TakeWheelTest(void)
{
  bool requested = wheelRequest;
  wheelRequest = false;
  return requested && control.Ready && control.Source == CONTROL_KEYBOARD;
}

bool LowerMode_Allows(Lower_ModeTypeDef module)
{
  return control.Ready && !control.Stop && (mode == LOWER_ALL || mode == module);
}

static void ReleaseControl(uint32_t now)
{
  control.Ready = false;
  LowerControl_CancelKey();
  cArmed = false;
  lastStableC = ET08_SWITCH_UNKNOWN;
  control.FeedCount = 0U;
  mouseReceiving = false;
  changeTick = now;
}

/* 鼠标报文 @x,y\n，x/y 是归一化比例乘 1000，单次报文最多保持 100 ms。 */
static void ParseMouse(uint8_t byte, uint32_t now)
{
  if (byte == '@')
  {
    mouseLength = 0U;
    mouseReceiving = true;
    lastMouseTick = now;
    return;
  }
  if (!mouseReceiving) return;
  if (byte == '\n')
  {
    mouseReceiving = false;
    mouseFrame[mouseLength] = 0;
    char *end;
    long x = strtol(mouseFrame, &end, 10);
    if (end == mouseFrame || *end != ',') return;
    char *yStart = end + 1;
    long y = strtol(yStart, &end, 10);
    if (end == yStart || *end != 0 || x < -1000 || x > 1000 || y < -1000 || y > 1000) return;
    if (control.Source == CONTROL_KEYBOARD && control.Ready && !control.Stop && !control.WaitKey)
    {
      mouseYaw = x * 0.001f;
      mousePitch = y * 0.001f;
      lastMouseTick = now;
    }
    return;
  }
  if (mouseLength + 1U >= sizeof(mouseFrame))
  {
    mouseReceiving = false;
    return;
  }
  mouseFrame[mouseLength++] = (char)byte;
}

/** @brief 按接收顺序解释一个字节，报文错误撤销键鼠接管。 */
static void ParseKeyboard(uint8_t key, bool error, uint32_t now)
{
  control.LastKey = key;
  control.KeyCount++;
  if (error)
  {
    control.KeyErrors++;
    mouseReceiving = false;
    LowerControl_CancelKey();
    return;
  }
  if (key == '!')
  {
    control.Stop = true;
    ReleaseControl(now);
    return;
  }
  if (key == 'x')
  {
    control.Stop = false;
    control.Key = 0U;
    control.WaitKey = false;
    wheelRequest = false;
    return;
  }
#if defined(RM2027_PID_TUNE_DIAG)
  bool tuneRequested = key == 'R';
#if defined(RM2027_HEADING_TUNE)
  tuneRequested |= key == 'T' || key == 'H';
#endif
  if (tuneRequested && control.Source == CONTROL_RADIO && control.Ready && !control.Stop)
  {
    tuneKey = key;
    return;
  }
#endif
  /* 遥控驾驶忽略普通键鼠字节，急停和释放键已优先处理。 */
  if (control.Source != CONTROL_KEYBOARD || control.Stop) return;
  if (key == '@' || mouseReceiving)
  {
    ParseMouse(key, now);
    return;
  }
  Lower_ModeTypeDef next = mode;
  switch (key)
  {
    case 'A': next = LOWER_ALL; break;
    case 'C': next = LOWER_CHASSIS; break;
    case 'G': next = LOWER_YAW; break;
    case 'D': next = LOWER_DISC; break;
    default: break;
  }
  if (next != mode)
  {
    mode = next;
    ReleaseControl(now);
    return;
  }
  if (control.Source != CONTROL_KEYBOARD || !LowerMode_Allows(LOWER_CHASSIS) || control.WaitKey) return;
  if (key == '1' && control.Key == 0U) wheelRequest = true;
  if (key != 0U && strchr("wsadqe", key) != NULL)
  {
    control.Key = key;
    lastKeyTick = now;
  }
}

/** @brief 每轮生成统一输入，运输请求只在 C 中/下档切入时触发一次。 */
/** @brief 每个控制周期有界消费队列，避免串口流量占满控制任务。 */
static void PollKeyboard(uint32_t now)
{
  for (unsigned count = 0U; count < KEYBOARD_RX_BUDGET; count++)
  {
    uint8_t key;
    bool error;
    if (!Uart1_Buffer_ReadByte(&key, &error)) break;
    ParseKeyboard(key, error, now);
  }
}

void LowerMode_Poll(const RemoteControlTest_InputTypeDef *input)
{
  uint32_t now = HAL_GetTick();
  Control_SourceTypeDef source = CONTROL_OFF;
  bool valid = input->Receiver.Online && input->Receiver.Protocol == RC_ET08 &&
      input->SB <= 2U;
  if (valid && input->SA == 0U) source = CONTROL_RADIO;
  if (valid && input->SA == 2U) source = CONTROL_KEYBOARD;
  if (source != control.Source)
  {
    control.Source = source;
    ReleaseControl(now);
  }
  if (mouseReceiving && now - lastMouseTick >= 100U) mouseReceiving = false;
  PollKeyboard(now);
  if (control.Key && now - lastKeyTick >= 150U) LowerControl_CancelKey();
  if (now - lastMouseTick >= 100U) mouseYaw = mousePitch = 0.0f;
  bool centred = input->Forward == 0.0f && input->Left == 0.0f && input->Turn == 0.0f;
  if (source != CONTROL_OFF && !control.Stop && now - changeTick >= 50U &&
      ((source == CONTROL_RADIO && centred) || (source == CONTROL_KEYBOARD && !control.WaitKey)))
  {
    control.Ready = true;
  }

  control.Forward = control.Left = control.Turn = 0.0f;
  control.Yaw = control.Pitch = 0.0f;
  control.Spin = control.RaiseRequested = control.FrictionRequested = false;
  control.Raised = upperOnline && upperRaised;
  control.FrictionReady = upperOnline && upperFrictionReady;
  bool active = control.Ready && !control.Stop;
  /* D/C 共用通道，只在有效端点更新 D，中间档沿用最近一次请求。 */
  if (valid && (input->SD == 0U || input->SD == 2U)) lastRaiseRequested = input->SD == 0U;
  control.RaiseRequested = active && lastRaiseRequested;
  if (active && LowerMode_Allows(LOWER_YAW))
  {
#if defined(RM2027_YAW_AXIS_TEST)
    if (source == CONTROL_RADIO && input->SB == 1U) control.Yaw = input->Turn;
#elif !defined(RM2027_DISABLE_YAW)
    bool radioSteersChassis = source == CONTROL_RADIO && input->SB != 0U && LowerMode_Allows(LOWER_CHASSIS);
    if (!radioSteersChassis) control.Yaw = source == CONTROL_RADIO ? input->Turn : mouseYaw;
#endif
    if (control.RaiseRequested && control.Raised)
    {
      control.Pitch = source == CONTROL_RADIO ? input->Pitch : mousePitch;
    }
  }
  if (active && LowerMode_Allows(LOWER_CHASSIS))
  {
    if (source == CONTROL_RADIO)
    {
      control.Forward = input->Forward;
      control.Left = input->Left;
      control.Spin = input->SB == 0U;
      control.Turn = control.Spin ? 0.0f : input->Turn;
    }
    else
    {
      control.Forward = (control.Key == 'w') - (control.Key == 's');
      control.Left = (control.Key == 'a') - (control.Key == 'd');
      control.Turn = (control.Key == 'q') - (control.Key == 'e');
      control.Spin = false;
    }
  }
  /* B 上、中位允许运输，键鼠模式撤销运输资格。 */
#if defined(RM2027_GIMBAL_WORLD)
  if (source == CONTROL_RADIO && control.Spin && control.RaiseRequested && control.Raised &&
      LowerMode_Allows(LOWER_YAW)) control.Yaw = input->Turn;
#endif
  bool shootAllowed = source == CONTROL_RADIO && active &&
      LowerMode_Allows(LOWER_DISC) && (input->SB == 0U || input->SB == 1U) &&
      control.RaiseRequested && control.Raised;
  control.FrictionRequested = shootAllowed;
  if (candidateC != input->SC)
  {
    candidateC = input->SC;
    cChangeTick = now;
  }
  bool stableC = now - cChangeTick >= 50U;
  bool feedAllowed = shootAllowed && control.FrictionReady && input->SC <= 2U;
  if (!feedAllowed)
  {
    cArmed = false;
    lastStableC = ET08_SWITCH_UNKNOWN;
    control.FeedCount = 0U;
  }
  else if (stableC && !cArmed)
  {
    /* 首次取得资格只建立档位基准，不将上电时已有档位当作请求。 */
    lastStableC = input->SC;
    cArmed = true;
    control.FeedCount = 0U;
  }
  else if (stableC && input->SC != lastStableC)
  {
    lastStableC = input->SC;
    control.FeedCount = 0U;
    if (input->SC == 1U || input->SC == 2U)
    {
      control.FeedCount = 1U;
      control.FeedSequence++;
    }
  }
}
