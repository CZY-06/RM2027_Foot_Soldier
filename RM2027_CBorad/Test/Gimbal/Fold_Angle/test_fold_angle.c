#include "Fold_Angle_Test.h"
#include "DM_J4310_2EC_Driver.h"

#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

CAN_TypeDef test_can1;
CAN_TypeDef test_can2;
static CAN_HandleTypeDef link_bus = {.Instance = CAN1};
static CAN_HandleTypeDef motor_bus = {.Instance = CAN2};
static UART_HandleTypeDef serial;
static uint32_t now_ms, specialFrames;
static uint16_t pitchTargetRaw;
static bool followPitch = true;

uint32_t HAL_GetTick(void);
void FoldAngle_TestSetAction(uint8_t value);
void FoldAngle_TestSetReady(void);
void FoldAngle_TestSetState(uint8_t state);
void FoldAngle_TestSetMeasured(float position, float speed);
void FoldAngle_TestSetPitchMeasured(float position);
uint8_t FoldAngle_TestPhase(void);
bool FoldAngle_TestTargetReached(void);
uint8_t FoldAngle_TestFault(void);
float FoldAngle_TestTarget(void);
float FoldAngle_TestMeasured(void);

uint32_t HAL_GetTick(void) { return now_ms; }

uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *can)
{
    assert(can == &link_bus || can == &motor_bus);
    return 3U;
}

HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *can,
    const CAN_TxHeaderTypeDef *header, const uint8_t *data, uint32_t *mailbox)
{
    assert(can != NULL && header != NULL && data != NULL && mailbox != NULL);
    if (can == &motor_bus && header->DLC == 8U && (header->StdId == 1U || header->StdId == 2U))
    {
        const uint8_t prefix[7] = {255,255,255,255,255,255,255};
        if (memcmp(data, prefix, sizeof(prefix)) == 0) specialFrames++;
        else if (header->StdId == 2U) pitchTargetRaw = ((uint16_t)data[0] << 8) | data[1];
    }
    *mailbox = 1U;
    can->Instance->TSR = CAN_TSR_TXOK0;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *can, CAN_FilterTypeDef *filter)
{
    assert(can != NULL && filter != NULL);
    return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *can) { assert(can != NULL); return HAL_OK; }
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef *can, uint32_t flags)
{
    assert(can != NULL);
    (void)flags;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef *can, uint32_t mailbox)
{
    assert(can != NULL);
    (void)mailbox;
    return HAL_OK;
}
bool HAL_CAN_IsTxMessagePending(CAN_HandleTypeDef *can, uint32_t mailbox)
{
    assert(can != NULL);
    (void)mailbox;
    return false;
}
uint32_t HAL_CAN_GetRxFifoFillLevel(CAN_HandleTypeDef *can, uint32_t fifo)
{
    (void)can;
    (void)fifo;
    return 0U;
}
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *can, uint32_t fifo,
    CAN_RxHeaderTypeDef *header, uint8_t *data)
{
    (void)can;
    (void)fifo;
    (void)header;
    (void)data;
    return HAL_ERROR;
}

static FoldAngle_InitTypeDef config;

#define PHASE_STOP 0U
#define PHASE_RUN 4U
#define PHASE_FAULT 5U

static void Init(void)
{
    now_ms = 0U;
    FoldAngle_StructInit(&config);
    assert(FoldAngle_Init(&link_bus, &motor_bus, &serial, &config) == HAL_OK);
    FoldAngle_TestSetReady();
}

static void Step(uint8_t action, float measured, float speed, bool link)
{
    if (link) FoldAngle_TestSetAction(action);
    FoldAngle_TestSetState(1U);
    if (followPitch && pitchTargetRaw) FoldAngle_TestSetPitchMeasured(pitchTargetRaw * 25.0f / 65535.0f - 12.5f);
    FoldAngle_TestSetMeasured(measured, speed);
    FoldAngle_Poll();
    now_ms += 10U;
}

static void Until(uint8_t action, float measured, float speed, bool link, uint8_t phase, unsigned ms)
{
    for (unsigned elapsed = 0U; elapsed < ms; elapsed += 10U)
    {
        Step(action, measured, speed, link);
        if (FoldAngle_TestPhase() == phase) return;
    }
    assert(!"phase timeout");
}

static void StopAndStart(uint8_t action, float measured)
{
    /* 保持动作不变时，先发 STOP 让状态回到 STOP，再切到新动作。 */
    for (unsigned i = 0U; i < 40U; ++i)
    {
        Step(0U, measured, 0.0f, true);
        if (FoldAngle_TestPhase() == PHASE_STOP) break;
    }
    assert(FoldAngle_TestPhase() == PHASE_STOP);
    Until(action, measured, 0.0f, true, PHASE_RUN, 2000U);
}

static void ReachTarget(uint8_t action, float target)
{
    Until(action, target, 0.0f, true, PHASE_RUN, 2000U);
    for (unsigned i = 0U; i < 10U; ++i) Step(action, target, 0.0f, true);
    if (!FoldAngle_TestTargetReached())
    {
        fprintf(stderr, "target not reached: phase=%u target=%.3f measured=%.3f fault=0x%02X\n",
            FoldAngle_TestPhase(), FoldAngle_TestTarget(), FoldAngle_TestMeasured(), FoldAngle_TestFault());
        assert(!"target not reached");
    }
    assert(FoldAngle_TestPhase() == PHASE_RUN);
}

static void HoldRecovery(uint8_t action, float target, float disturbance)
{
    ReachTarget(action, target);
    for (unsigned i = 0U; i < 30U; ++i) Step(action, target + disturbance, 0.0f, true);
    assert(FoldAngle_TestPhase() == PHASE_RUN);
    assert(FoldAngle_TestFault() == 0U);
    for (unsigned i = 0U; i < 30U; ++i) Step(action, target, 0.0f, true);
    assert(FoldAngle_TestPhase() == PHASE_RUN);
    assert(FoldAngle_TestTargetReached());
}

int main(void)
{
    Init();
    assert(fabsf(config.FoldRad + 1.064508f) < 0.000001f);
    assert(fabsf(config.RaisedRad + 2.040f) < 0.000001f);
    /* 升起到位后短碰：允许在保持阶段回位。 */
    HoldRecovery(2U, -2.040f, 0.08f);

    /* 运行中直接换目标，经过中点检查下巴指令插值及特种帧计数。 */
    uint32_t beforeSwitch = specialFrames;
    Step(1U, config.RaisedRad, 0.0f, true);
    for (unsigned i = 0U; i < 8U; i++) Step(1U, config.RaisedRad + 0.015f, 0.0f, true);
    float beforeLead = pitchTargetRaw * 25.0f / 65535.0f - 12.5f;
    assert(fabsf(beforeLead + 3.756f) < 0.003f);
    Step(1U, config.RaisedRad + 0.065f, 0.0f, true);
    for (unsigned i = 0U; i < 12U; ++i) Step(1U, config.RaisedRad + 0.08f, 0.0f, true);
    float ramp = pitchTargetRaw * 25.0f / 65535.0f - 12.5f;
    assert(ramp > beforeLead && ramp - beforeLead < 0.22f);
    for (unsigned i = 0U; i < 100U; ++i) Step(1U, config.RaisedRad + 0.08f, 0.0f, true);
    float expectedPitch = -3.756f + 0.08f * (-2.780385f + 3.756f) / (-1.064508f + 2.040f);
    assert(fabsf(pitchTargetRaw * 25.0f / 65535.0f - 12.5f - expectedPitch) < 0.003f);
    Step(2U, config.RaisedRad + 0.08f, 0.0f, true);
    assert(specialFrames == beforeSwitch && FoldAngle_TestPhase() == PHASE_RUN);

    /* 收缩到位后短碰：同样允许回位。 */
    StopAndStart(1U, config.FoldRad + 0.10f);
    HoldRecovery(1U, config.FoldRad - 0.002f, -0.08f);

    /* 保持阶段短时速度峰值不应立即停机，持续超速仍停机。 */
    StopAndStart(2U, -2.040f);
    ReachTarget(2U, -2.040f);
    for (unsigned i = 0U; i < 5U; ++i) Step(2U, -2.040f + 0.08f, 2.00f, true);
    assert(FoldAngle_TestPhase() == PHASE_RUN);
    for (unsigned i = 0U; i < 15U; ++i) Step(2U, -2.040f, 0.0f, true);
    for (unsigned i = 0U; i < 20U; ++i) Step(2U, -2.040f, 2.00f, true);
    assert(FoldAngle_TestPhase() == PHASE_FAULT);
    assert((FoldAngle_TestFault() & 4U) != 0U);

    /* 保持恢复期间收到 STOP：立即回到 STOP，不应继续驱动。 */
    StopAndStart(2U, -2.040f);
    ReachTarget(2U, -2.040f);
    for (unsigned i = 0U; i < 20U; ++i) Step(2U, -2.040f + 0.08f, 0.0f, true);
    Step(0U, -2.040f + 0.08f, 0.0f, true);
    assert(FoldAngle_TestPhase() == PHASE_STOP);

    /* 无进展窗口当前按用户要求关闭：持续小偏差保持不应立即停机。 */
    StopAndStart(1U, config.FoldRad + 0.10f);
    ReachTarget(1U, config.FoldRad - 0.002f);
    for (unsigned i = 0U; i < 6100U; ++i) Step(1U, config.FoldRad - 0.08f, 0.0f, true);
    assert(FoldAngle_TestPhase() == PHASE_RUN);

    /* 从区间外折叠，放行后退回起点触发间隙丢失。 */
    Step(1U, config.FoldRad + 0.10f, 0.0f, true);
    assert(FoldAngle_TestPhase() == PHASE_FAULT && FoldAngle_TestFault() == 128U);
    StopAndStart(1U, -1.50f);
    for (unsigned i = 0; i < 1010U; ++i) Step(1U, -1.50f, 0.0f, true);
    assert(FoldAngle_TestPhase() == PHASE_FAULT && FoldAngle_TestFault() == 128U);

    /* 颈部已让位，但下巴在给定斜坡期间卡住，10 s 无进展后应失能。 */
    followPitch = false;
    FoldAngle_TestSetPitchMeasured(-2.0f);
    StopAndStart(1U, -1.20f);
    for (unsigned i = 0U; i < 1100U; ++i) Step(1U, -1.12f, 0.0f, true);
    assert(FoldAngle_TestPhase() == PHASE_FAULT && FoldAngle_TestFault() == 128U);
    followPitch = true;

    /* 故障锁存仍由真实故障覆盖，下面用行程反向触发。 */

    /* 行程阶段反向位移仍应立即停机。 */
    StopAndStart(2U, -0.958f);
    const float approach[] = {-1.10f, -1.20f, -1.30f, -1.40f, -1.50f, -1.60f, -1.70f, -1.80f, -1.90f, -1.95f, -1.97f};
    for (unsigned i = 0U; i < sizeof(approach) / sizeof(approach[0]); ++i)
    {
        Step(2U, approach[i], 0.0f, true); /* 逐步接近目标，避免历史跳变保护 */
    }
    assert(!FoldAngle_TestTargetReached()); /* 距目标约 0.07 rad，仍在行程中。 */
    Step(2U, -1.84f, 0.0f, true); /* 远离0.13rad，超过反向阈值但低于跳变阈值 */
    if (FoldAngle_TestPhase() != PHASE_FAULT || (FoldAngle_TestFault() & 1U) == 0U)
    {
        fprintf(stderr, "wrong travel: phase=%u fault=0x%02X target=%.3f measured=%.3f reached=%u\n",
            FoldAngle_TestPhase(), FoldAngle_TestFault(), FoldAngle_TestTarget(),
            FoldAngle_TestMeasured(), (unsigned)FoldAngle_TestTargetReached());
        assert(!"wrong travel fault");
    }

    /* 保持恢复期间掉线：仍然停机。 */
    StopAndStart(2U, -2.040f);
    ReachTarget(2U, -2.040f);
    for (unsigned i = 0U; i < 30U; ++i) Step(2U, -2.040f + 0.08f, 0.0f, false);
    assert(FoldAngle_TestPhase() == PHASE_FAULT);
    assert((FoldAngle_TestFault() & 16U) != 0U);

    puts("Fold angle hold recovery: target switching, neck clearance and pitch rate limiting, hold recovery, overspeed, STOP and link loss passed.");
    return 0;
}
