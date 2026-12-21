#include "Gimbal/Neck_Pitch_Control.h"
#include "DM_J4310_2EC_Driver.h"
#if defined(NECK_TEST_ADAPTER)
#include "Gimbal/Upper_Gimbal.h"
#if defined(RM2027_NECK_TUNE)
#include "Neck_Tune.h"
#endif
#endif
#if defined(RM2027_UPPER_TRANSPORT)
#include "Shoot/Friction_Wheels.h"
#endif

#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

CAN_TypeDef test_can1;
CAN_TypeDef test_can2;
static CAN_HandleTypeDef link_bus = {.Instance = CAN1};
static CAN_HandleTypeDef motor_bus = {.Instance = CAN2};
static uint32_t now_ms, specialFrames;
static uint32_t stepMs = 10U;
static uint16_t pitchTargetRaw;
static bool followPitch = true;
static uint8_t lastNeckCommand[8];
static uint32_t neckCommands, motorFreeMailboxes = 3U;
static HAL_StatusTypeDef motorSendResult = HAL_OK;
static float testPitchDirection = 1.0f;
static uint32_t pitchCommands;
static uint8_t lastPitchCommand[8];
static bool testPrefold;
#if defined(NECK_TEST_ADAPTER)
static bool actionQueued;
static uint8_t queuedAction;
#if defined(RM2027_NECK_TUNE)
static bool tuneQueued;
static uint8_t tunePayload[8];
static uint32_t waveFrames;
#endif
#endif
#if defined(RM2027_UPPER_TRANSPORT)
static bool frictionRequested, modelMotorMailbox, motorMailboxPending;
static uint32_t motorMailboxTick, frictionFrames, nonzeroFrictionFrames;
static bool commandQueued, pitchEnabled, commandEnabled = true, commandStreaming = true;
static int16_t pitchInput;
static uint8_t commandPayload[8];
static bool permitQueued;
#endif

uint32_t HAL_GetTick(void);
void NeckPitch_TestSetReady(void);
void NeckPitch_TestSetState(uint8_t state);
void NeckPitch_TestSetMeasured(float position, float speed);
void NeckPitch_TestSetPitchMeasured(float position);
uint8_t NeckPitch_TestPhase(void);
bool NeckPitch_TestTargetReached(void);
uint8_t NeckPitch_TestFault(void);
float NeckPitch_TestTarget(void);
float NeckPitch_TestMeasured(void);
float NeckPitch_TestIntegral(void);

uint32_t HAL_GetTick(void) { return now_ms; }

uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *can)
{
    assert(can == &link_bus || can == &motor_bus);
#if defined(RM2027_UPPER_TRANSPORT)
    if (can == &motor_bus && modelMotorMailbox && motorMailboxPending && now_ms == motorMailboxTick)
        return 2U;
#endif
    return can == &motor_bus ? motorFreeMailboxes : 3U;
}

HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *can,
    const CAN_TxHeaderTypeDef *header, const uint8_t *data, uint32_t *mailbox)
{
    assert(can != NULL && header != NULL && data != NULL && mailbox != NULL);
    if (can == &motor_bus && motorSendResult != HAL_OK) return motorSendResult;
#if defined(RM2027_UPPER_TRANSPORT)
    if (can == &motor_bus && modelMotorMailbox)
    {
        assert(HAL_CAN_GetTxMailboxesFreeLevel(can) == 3U);
        motorMailboxPending = true;
        motorMailboxTick = now_ms;
        if (header->StdId == 0x200U)
        {
            frictionFrames++;
            if ((data[4] | data[5] | data[6] | data[7]) != 0U) nonzeroFrictionFrames++;
        }
    }
#endif
#if defined(NECK_TEST_ADAPTER)
#if defined(RM2027_NECK_TUNE)
    if (can == &link_bus && header->StdId == TWO_BOARD_FOLD_WAVE_ID) waveFrames++;
#endif
    if (can == &link_bus && header->StdId == 0x113U)
    {
        NeckPitch_StatusTypeDef status;
        assert(NeckPitch_ReadStatus(&status));
        assert(header->DLC == 8U && data[0] == status.Phase && data[1] == status.Flags);
        assert((int16_t)((uint16_t)data[6] | ((uint16_t)data[7] << 8)) ==
            (int16_t)(status.CommandRadps * 1000.0f));
    }
#endif
    if (can == &motor_bus && header->DLC == 8U && (header->StdId == 1U || header->StdId == 2U))
    {
        const uint8_t prefix[7] = {255,255,255,255,255,255,255};
        if (memcmp(data, prefix, sizeof(prefix)) == 0) specialFrames++;
        else if (header->StdId == 2U)
        {
            pitchTargetRaw = ((uint16_t)data[0] << 8) | data[1];
            memcpy(lastPitchCommand, data, sizeof(lastPitchCommand));
            pitchCommands++;
        }
        else
        {
            memcpy(lastNeckCommand, data, sizeof(lastNeckCommand));
            neckCommands++;
        }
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
#if defined(RM2027_UPPER_TRANSPORT)
    return can == &motor_bus && modelMotorMailbox && motorMailboxPending && now_ms == motorMailboxTick;
#else
    return false;
#endif
}
uint32_t HAL_CAN_GetRxFifoFillLevel(CAN_HandleTypeDef *can, uint32_t fifo)
{
#if defined(NECK_TEST_ADAPTER)
#if defined(RM2027_UPPER_TRANSPORT)
    return can == &link_bus && fifo == CAN_RX_FIFO1 && (actionQueued || commandQueued || permitQueued);
#else
#if defined(RM2027_NECK_TUNE)
    return can == &link_bus && fifo == CAN_RX_FIFO1 && (actionQueued || tuneQueued);
#else
    return can == &link_bus && fifo == CAN_RX_FIFO1 && actionQueued;
#endif
#endif
#else
    (void)can;
    (void)fifo;
    return 0U;
#endif
}
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *can, uint32_t fifo,
    CAN_RxHeaderTypeDef *header, uint8_t *data)
{
#if defined(NECK_TEST_ADAPTER)
#if defined(RM2027_UPPER_TRANSPORT)
    if (!actionQueued && !commandQueued && permitQueued)
    {
        *header = (CAN_RxHeaderTypeDef){
            .StdId = 0x112U, .IDE = CAN_ID_STD, .RTR = CAN_RTR_DATA, .DLC = 8U
        };
        const uint8_t permit[8] = {0xB4U};
        memcpy(data, permit, sizeof(permit));
        permitQueued = false;
        return HAL_OK;
    }
    if (!actionQueued && commandQueued)
    {
        *header = (CAN_RxHeaderTypeDef){
            .StdId = 0x100U, .IDE = CAN_ID_STD, .RTR = CAN_RTR_DATA, .DLC = 8U
        };
        memcpy(data, commandPayload, sizeof(commandPayload));
        commandQueued = false;
        return HAL_OK;
    }
#endif
#if defined(RM2027_NECK_TUNE)
    if (!actionQueued && tuneQueued)
    {
        *header = (CAN_RxHeaderTypeDef){.StdId = NECK_TUNE_ID, .IDE = CAN_ID_STD,
            .RTR = CAN_RTR_DATA, .DLC = 8U};
        memcpy(data, tunePayload, sizeof(tunePayload));
        tuneQueued = false;
        return HAL_OK;
    }
#endif
    assert(can == &link_bus && fifo == CAN_RX_FIFO1 && actionQueued);
    *header = (CAN_RxHeaderTypeDef){
        .StdId = 0x112U, .IDE = CAN_ID_STD, .RTR = CAN_RTR_DATA, .DLC = 4U
    };
    const uint8_t command[8] = {0xA1U, 0U, queuedAction, 0xFFU};
    memcpy(data, command, sizeof(command));
    actionQueued = false;
    return HAL_OK;
#else
    (void)can;
    (void)fifo;
    (void)header;
    (void)data;
    return HAL_ERROR;
#endif
}

static NeckPitch_InitTypeDef config;

#define PHASE_STOP 0U
#define PHASE_RUN 4U
#define PHASE_FAULT 5U

static void Init(void)
{
    now_ms = 0U;
    NeckPitch_StructInit(&config);
    assert(!NeckPitch_ReadStatus(NULL));
    assert(NeckPitch_Init(NULL, &config) == HAL_ERROR);
    const float badKp[] = {-1.0f, 501.0f, NAN, INFINITY};
    const float badKd[] = {0.0f, 5.1f, NAN, INFINITY};
    for (unsigned i = 0U; i < 4U; ++i)
    {
        NeckPitch_InitTypeDef invalid = config;
        invalid.NeckHoldKp = badKp[i];
        assert(NeckPitch_Init(&motor_bus, &invalid) == HAL_ERROR);
        invalid = config;
        invalid.NeckHoldKd = badKd[i];
        assert(NeckPitch_Init(&motor_bus, &invalid) == HAL_ERROR);
        invalid = config;
        invalid.PitchInputDirection = badKd[i];
        assert(NeckPitch_Init(&motor_bus, &invalid) == HAL_ERROR);
    }
    const float badPitch[] = {-1.0f, NAN, INFINITY, -INFINITY};
    for (unsigned i = 0U; i < 4U; ++i)
    {
        NeckPitch_InitTypeDef invalid = config;
        invalid.PitchOffsetLimitRad = badPitch[i];
        assert(NeckPitch_Init(&motor_bus, &invalid) == HAL_ERROR);
        invalid = config;
        invalid.PitchRateRadps = badPitch[i];
        assert(NeckPitch_Init(&motor_bus, &invalid) == HAL_ERROR);
    }
    assert(config.PitchOffsetLimitRad == 0.35f && config.PitchRateRadps == 1.35f);
    assert(config.PitchInputDirection == 1.0f);
    config.PitchInputDirection = testPitchDirection;
    config.RequireFoldPermit = testPrefold;
#if defined(NECK_TEST_ADAPTER)
    assert(UpperGimbal_Init(&link_bus, &motor_bus, &config) == HAL_OK);
#else
    assert(NeckPitch_Init(&motor_bus, &config) == HAL_OK);
#endif
    NeckPitch_TestSetReady();
}

static void Step(uint8_t action, float measured, float speed, bool link)
{
    if (link)
    {
#if defined(NECK_TEST_ADAPTER)
        queuedAction = action;
        actionQueued = true;
#if defined(RM2027_UPPER_TRANSPORT)
        if (commandStreaming)
        {
            const uint8_t command[8] = {
                2U, 0U, (uint8_t)(commandEnabled | (pitchEnabled << 1) | (frictionRequested << 2)),
                action == 2U ? 2U : 1U,
                (uint8_t)pitchInput, (uint8_t)((uint16_t)pitchInput >> 8), 1U, 0U
            };
            memcpy(commandPayload, command, sizeof(commandPayload));
            commandQueued = true;
        }
#endif
#else
        NeckPitch_SetAction((NeckPitch_ActionTypeDef)action);
#endif
    }
    NeckPitch_TestSetState(1U);
    if (followPitch && pitchTargetRaw) NeckPitch_TestSetPitchMeasured(pitchTargetRaw * 25.0f / 65535.0f - 12.5f);
    NeckPitch_TestSetMeasured(measured, speed);
#if defined(NECK_TEST_ADAPTER)
    UpperGimbal_Poll();
#else
    NeckPitch_Poll();
#endif
    now_ms += stepMs;
}

static void Until(uint8_t action, float measured, float speed, bool link, uint8_t phase, unsigned ms)
{
    for (unsigned elapsed = 0U; elapsed < ms; elapsed += 10U)
    {
        Step(action, measured, speed, link);
        if (NeckPitch_TestPhase() == phase) return;
    }
    assert(!"phase timeout");
}

static void StopAndStart(uint8_t action, float measured)
{
    /* 保持动作不变时，先发 STOP 让状态回到 STOP，再切到新动作。 */
    for (unsigned i = 0U; i < 40U; ++i)
    {
        Step(0U, measured, 0.0f, true);
        if (NeckPitch_TestPhase() == PHASE_STOP) break;
    }
    assert(NeckPitch_TestPhase() == PHASE_STOP);
    Until(action, measured, 0.0f, true, PHASE_RUN, 2000U);
}

static void ReachTarget(uint8_t action, float target)
{
    Until(action, target, 0.0f, true, PHASE_RUN, 2000U);
    for (unsigned i = 0U; i < 10U; ++i) Step(action, target, 0.0f, true);
    if (!NeckPitch_TestTargetReached())
    {
        fprintf(stderr, "target not reached: phase=%u target=%.3f measured=%.3f fault=0x%02X\n",
            NeckPitch_TestPhase(), NeckPitch_TestTarget(), NeckPitch_TestMeasured(), NeckPitch_TestFault());
        assert(!"target not reached");
    }
    assert(NeckPitch_TestPhase() == PHASE_RUN);
}

static void CheckHold(float target)
{
    const DM_MITRangeTypeDef range = {12.5f, 30.0f, 10.0f};
    const DM_MITCommandTypeDef command = {
        .PositionRad = target, .Kp = config.NeckHoldKp, .Kd = config.NeckHoldKd
    };
    uint8_t expected[8];
    assert(neckCommands != 0U && DM_EncodeMIT(&range, &command, expected));
    assert(memcmp(lastNeckCommand, expected, sizeof(expected)) == 0);
    assert(NeckPitch_TestIntegral() == 0.0f);
    NeckPitch_StatusTypeDef status;
    assert(NeckPitch_ReadStatus(&status));
    assert(status.Phase == PHASE_RUN && (status.Flags & 64U));
    assert(status.CommandRadps == 0.0f && status.TargetRad == target);
}

static void HoldRecovery(uint8_t action, float target, float disturbance)
{
    ReachTarget(action, target);
    const float commandTarget = action == 1U ? config.FoldRad : config.RaisedRad;
    CheckHold(commandTarget);
    for (unsigned i = 0U; i < 30U; ++i) Step(action, target + disturbance, 0.0f, true);
    assert(NeckPitch_TestPhase() == PHASE_RUN);
    assert(NeckPitch_TestFault() == 0U);
    CheckHold(commandTarget);
    for (unsigned i = 0U; i < 30U; ++i) Step(action, target, 0.0f, true);
    assert(NeckPitch_TestPhase() == PHASE_RUN);
    assert(NeckPitch_TestTargetReached());
    CheckHold(commandTarget);
}

static void SetPitchInput(bool enabled, int16_t input)
{
#if defined(RM2027_UPPER_TRANSPORT)
    pitchEnabled = enabled;
    pitchInput = input;
#else
    NeckPitch_SetPitchIntent(enabled, input);
#endif
}

static NeckPitch_StatusTypeDef PitchStatus(void)
{
    NeckPitch_StatusTypeDef status;
    assert(NeckPitch_ReadStatus(&status));
    return status;
}

static void TestManualPitch(void)
{
    StopAndStart(1U, config.FoldRad);
    ReachTarget(1U, config.FoldRad);
    SetPitchInput(true, 1000);
    for (unsigned i = 0U; i < 20U; ++i) Step(1U, config.FoldRad, 0.0f, true);
    assert(!PitchStatus().PitchOperating && !NeckPitch_UpperRaised());

    SetPitchInput(false, 0);
    StopAndStart(2U, config.RaisedRad);
    ReachTarget(2U, config.RaisedRad);
    for (unsigned i = 0U; i < 100U; ++i) Step(2U, config.RaisedRad, 0.0f, true);
    NeckPitch_StatusTypeDef status = PitchStatus();
    assert(status.PitchOperating && NeckPitch_UpperRaised());
    const float base = status.PitchBaseRad;
    const float initialOffset = status.PitchOffsetRad;
    const uint32_t beforeCommands = pitchCommands;
    SetPitchInput(true, 500);
    for (unsigned i = 0U; i < 20U; ++i) Step(2U, config.RaisedRad, 0.0f, true);
    status = PitchStatus();
    const float expectedChange = (pitchCommands - beforeCommands) * 0.02f * 0.5f *
        config.PitchRateRadps * config.PitchInputDirection;
    assert(fabsf(status.PitchOffsetRad - initialOffset - expectedChange) < 0.0001f);
    assert(NeckPitch_UpperRaised());

    SetPitchInput(true, 0);
    for (unsigned i = 0U; i < 20U; ++i) Step(2U, config.RaisedRad, 0.0f, true);
    const float held = PitchStatus().PitchTargetRad;
    for (unsigned i = 0U; i < 1200U; ++i) Step(2U, config.RaisedRad, 0.0f, true);
    assert(fabsf(PitchStatus().PitchTargetRad - held) < 0.0001f);
    assert(NeckPitch_TestPhase() == PHASE_RUN && NeckPitch_UpperRaised());

    /* 颈部到位窗口内的微扰应保留已冻结的俯仰基准。 */
    for (unsigned i = 0U; i < 20U; ++i) Step(2U, config.RaisedRad + 0.01f, 0.0f, true);
    assert(PitchStatus().PitchBaseRad == base && fabsf(PitchStatus().PitchTargetRad - held) < 0.0001f);

    for (int direction = -1; direction <= 1; direction += 2)
    {
        SetPitchInput(true, (int16_t)(direction * 1000));
        for (unsigned i = 0U; i < 120U; ++i) Step(2U, config.RaisedRad, 0.0f, true);
        status = PitchStatus();
        const float expected = base + direction * config.PitchInputDirection * config.PitchOffsetLimitRad;
        assert(fabsf(status.PitchTargetRad - expected) < 0.001f);
        assert(fabsf(status.PitchOffsetRad) <= config.PitchOffsetLimitRad);
        assert(NeckPitch_UpperRaised());
    }

    const uint32_t count = pitchCommands;
    const float busyOffset = PitchStatus().PitchOffsetRad;
    motorFreeMailboxes = 0U;
    SetPitchInput(true, -1000);
    for (unsigned i = 0U; i < 30U; ++i) Step(2U, config.RaisedRad, 0.0f, true);
    assert(pitchCommands == count && PitchStatus().PitchOffsetRad == busyOffset);
    motorFreeMailboxes = 3U;
    for (unsigned i = 0U; i < 3U; ++i) Step(2U, config.RaisedRad, 0.0f, true);
    assert(fabsf(PitchStatus().PitchOffsetRad - busyOffset) <= config.PitchRateRadps * 0.07f + 0.001f);

    SetPitchInput(false, 1000);
    for (unsigned i = 0U; i < 10U; ++i) Step(2U, config.RaisedRad, 0.0f, true);
    const float disabled = PitchStatus().PitchTargetRad;
    for (unsigned i = 0U; i < 20U; ++i) Step(2U, config.RaisedRad, 0.0f, true);
    assert(fabsf(PitchStatus().PitchTargetRad - disabled) < 0.0001f);

    const DM_MITRangeTypeDef limits = {12.5f, 30.0f, 10.0f};
    const DM_MITCommandTypeDef command = {
        .PositionRad = PitchStatus().PitchTargetRad, .Kp = 100.0f, .Kd = 5.0f
    };
    uint8_t encoded[8];
    assert(DM_EncodeMIT(&limits, &command, encoded));
    assert(memcmp(lastPitchCommand, encoded, sizeof(encoded)) == 0);

    followPitch = false;
    NeckPitch_TestSetPitchMeasured(base + config.PitchOffsetLimitRad + 0.10f);
    Step(2U, config.RaisedRad, 0.0f, true);
    assert(!NeckPitch_UpperRaised());
    NeckPitch_TestSetPitchMeasured(disabled);
    followPitch = true;
    Step(2U, config.RaisedRad, 0.0f, true);
    assert(NeckPitch_UpperRaised());

#if defined(RM2027_UPPER_TRANSPORT)
    SetPitchInput(true, 500);
    commandStreaming = false;
    for (unsigned i = 0U; i < 12U; ++i) Step(2U, config.RaisedRad, 0.0f, true);
    assert(!PitchStatus().PitchIntentEnabled);
    const float expired = PitchStatus().PitchOffsetRad;
    for (unsigned i = 0U; i < 20U; ++i) Step(2U, config.RaisedRad, 0.0f, true);
    assert(PitchStatus().PitchOffsetRad == expired);
    commandStreaming = true;
    commandEnabled = false;
    for (unsigned i = 0U; i < 10U; ++i) Step(2U, config.RaisedRad, 0.0f, true);
    assert(!PitchStatus().PitchIntentEnabled && PitchStatus().PitchOffsetRad == expired);
    commandEnabled = true;
#endif

    SetPitchInput(false, 0);
    Step(1U, config.RaisedRad, 0.0f, true);
    assert(!PitchStatus().PitchOperating && PitchStatus().PitchOffsetRad == 0.0f);
    assert(!NeckPitch_UpperRaised());
    Step(0U, config.RaisedRad, 0.0f, true);
    assert(NeckPitch_TestPhase() == PHASE_STOP && !PitchStatus().PitchIntentEnabled);

    StopAndStart(2U, config.RaisedRad);
    ReachTarget(2U, config.RaisedRad);
    SetPitchInput(true, 500);
    for (unsigned i = 0U; i < 20U; ++i) Step(2U, config.RaisedRad, 0.0f, true);
    for (unsigned i = 0U; i < 30U; ++i) Step(2U, config.RaisedRad, 0.0f, false);
    status = PitchStatus();
    assert(NeckPitch_TestPhase() == PHASE_FAULT && !status.PitchOperating && !status.PitchIntentEnabled);
    assert(status.PitchOffsetRad == 0.0f && !NeckPitch_UpperRaised());
}

static void PermitFold(void)
{
#if defined(RM2027_UPPER_TRANSPORT)
    permitQueued = true;
#else
    NeckPitch_PermitFold();
#endif
}

static void TestPrefold(void)
{
    StopAndStart(2U, config.RaisedRad);
    ReachTarget(2U, config.RaisedRad);
    for (unsigned i = 0U; i < 80U; ++i) Step(2U, config.RaisedRad, 0.0f, true);
    SetPitchInput(true, 1000);
    for (unsigned i = 0U; i < 60U; ++i) Step(2U, config.RaisedRad, 0.0f, true);
    assert(fabsf(PitchStatus().PitchOffsetRad) > 0.30f);
    /* 预动作前的旧许可必须丢弃。 */
    PermitFold();
    Step(2U, config.RaisedRad, 0.0f, true);
    followPitch = false;
    Step(1U, config.RaisedRad, 0.0f, true);
    assert(PitchStatus().PreFoldPending && !PitchStatus().PreFoldPitchReady);
    assert(PitchStatus().TargetRad == config.RaisedRad && !PitchStatus().PitchOperating);
    PermitFold();
    for (unsigned i = 0U; i < 30U; ++i) Step(1U, config.RaisedRad, 0.0f, true);
    assert(PitchStatus().PreFoldPending && PitchStatus().TargetRad == config.RaisedRad);
    followPitch = true;
    for (unsigned i = 0U; i < 50U; ++i) Step(1U, config.RaisedRad, 0.0f, true);
    assert(PitchStatus().PreFoldPending && PitchStatus().PreFoldPitchReady);
    assert((PitchStatus().Flags & 0x80U) != 0U);
    CheckHold(config.RaisedRad);
    /* 切回升起取消预动作，保持颈部使能。 */
    Step(2U, config.RaisedRad, 0.0f, true);
    assert(!PitchStatus().PreFoldPending && NeckPitch_TestPhase() == PHASE_RUN);
    Step(1U, config.RaisedRad, 0.0f, true);
    for (unsigned i = 0U; i < 10U; ++i) Step(1U, config.RaisedRad, 0.0f, true);
    assert(PitchStatus().PreFoldPitchReady);
    PermitFold();
    Step(1U, config.RaisedRad, 0.0f, true);
    assert(!PitchStatus().PreFoldPending && PitchStatus().TargetRad == config.FoldRad);
    assert(!NeckPitch_TestTargetReached());
    /* 完成一次真实的区间采样路径，确认许可只开启本轮折叠。 */
    for (float neck = config.RaisedRad; neck < config.FoldRad; neck += 0.04f)
    {
        for (unsigned i = 0U; i < 10U; ++i) Step(1U, neck, 0.0f, true);
    }
    ReachTarget(1U, config.FoldRad);
    assert(PitchStatus().TargetRad == config.FoldRad);
    StopAndStart(2U, config.RaisedRad);
    ReachTarget(2U, config.RaisedRad);
    for (unsigned i = 0U; i < 80U; ++i) Step(2U, config.RaisedRad, 0.0f, true);
    Step(1U, config.RaisedRad, 0.0f, true);
    assert(PitchStatus().PreFoldPending);
    Step(0U, config.RaisedRad, 0.0f, true);
    assert(!PitchStatus().PreFoldPending && NeckPitch_TestPhase() == PHASE_STOP);
    StopAndStart(2U, config.RaisedRad);
    ReachTarget(2U, config.RaisedRad);
    for (unsigned i = 0U; i < 80U; ++i) Step(2U, config.RaisedRad, 0.0f, true);
    Step(1U, config.RaisedRad, 0.0f, true);
    assert(PitchStatus().PreFoldPending);
    /* 持续收到许可不能代替有效动作心跳。 */
    for (unsigned i = 0U; i < 30U; ++i)
    {
        PermitFold();
        Step(1U, config.RaisedRad, 0.0f, false);
    }
    assert(NeckPitch_TestPhase() == PHASE_FAULT && (NeckPitch_TestFault() & 16U));
    puts("Upper prefold: horizontal return, neck hold, fresh permit, cancellation, travel and STOP PASS");
}

#if defined(RM2027_NECK_TUNE)
static void QueueGain(uint8_t sequence, uint8_t gain, float delta)
{
    tunePayload[0] = NECK_TUNE_MAGIC;
    tunePayload[1] = sequence;
    tunePayload[2] = NECK_TUNE_ADJUST;
    tunePayload[3] = gain;
    memcpy(tunePayload + 4, &delta, sizeof(delta));
    tuneQueued = true;
}

static void TestTune(void)
{
    QueueGain(1U, 0U, NECK_TUNE_P_STEP);
    Step(2U, config.RaisedRad, 0.0f, false);
    assert(PitchStatus().TravelKp == config.Kp); /* 动作链路尚未就绪。 */
    StopAndStart(2U, config.RaisedRad);
    ReachTarget(2U, config.RaisedRad);

    QueueGain(1U, 0U, NECK_TUNE_P_STEP);
    Step(2U, config.RaisedRad, 0.0f, true);
    assert(fabsf(PitchStatus().TravelKp - 1.55f) < 0.001f);
    QueueGain(1U, 0U, NECK_TUNE_P_STEP);
    Step(2U, config.RaisedRad, 0.0f, true);
    assert(fabsf(PitchStatus().TravelKp - 1.55f) < 0.001f);
    QueueGain(2U, 1U, -NECK_TUNE_I_STEP);
    Step(2U, config.RaisedRad, 0.0f, true);
    assert(fabsf(PitchStatus().TravelKi - 0.28f) < 0.001f);
    QueueGain(3U, 2U, NECK_TUNE_D_STEP);
    Step(2U, config.RaisedRad, 0.0f, true);
    assert(fabsf(PitchStatus().TravelKd - 0.01f) < 0.001f);
    QueueGain(4U, 0U, 10.0f);
    Step(2U, config.RaisedRad, 0.0f, true);
    assert(fabsf(PitchStatus().TravelKp - 1.55f) < 0.001f);
    QueueGain(4U, 0U, NAN);
    Step(2U, config.RaisedRad, 0.0f, true);
    assert(fabsf(PitchStatus().TravelKp - 1.55f) < 0.001f);
    assert(PitchStatus().LastMIT.Valid && PitchStatus().LastMIT.Kp == 30.0f);

    stepMs = 1U;
    for (unsigned i = 0U; i < 100U; i++) Step(2U, config.RaisedRad, 0.0f, true);
    assert(waveFrames > 0U);
    for (unsigned i = 0U; i < 210U; i++)
    {
        QueueGain(4U, 2U, NECK_TUNE_D_STEP);
        Step(2U, config.RaisedRad, 0.0f, false);
    }
    assert(NeckPitch_TestPhase() == PHASE_FAULT && (NeckPitch_TestFault() & 16U));
    assert(!PitchStatus().LastMIT.Valid);
    assert(fabsf(PitchStatus().TravelKd - 0.02f) < 0.001f);
    puts("Neck tuning CAN receive: validated steps, duplicate, hold isolation and timeout PASS");
}
#endif

int main(int argc, char **argv)
{
    if (argc >= 2) testPitchDirection = strtof(argv[1], NULL);
    testPrefold = argc == 3 && strcmp(argv[2], "prefold") == 0;
    Init();
#if defined(RM2027_NECK_TUNE)
    if (argc == 3 && strcmp(argv[2], "tune") == 0)
    {
        TestTune();
        return 0;
    }
#endif
    if (testPrefold)
    {
        TestPrefold();
        return 0;
    }
    assert(fabsf(config.FoldRad + 1.064508f) < 0.000001f);
    assert(fabsf(config.RaisedRad + 2.040f) < 0.000001f);
    assert(config.NeckHoldKp == 30.0f && config.NeckHoldKd == 3.0f);
    /* 升起到位后短碰：允许在保持阶段回位。 */
    HoldRecovery(2U, -2.040f, 0.08f);

    if (argc == 3 && strcmp(argv[2], "cadence") == 0)
    {
        stepMs = 1U;
        uint32_t beforeNeck = neckCommands, beforePitch = pitchCommands;
        for (unsigned i = 0U; i < 20U; i++) Step(2U, config.RaisedRad, 0.0f, true);
        assert(neckCommands - beforeNeck == 10U && pitchCommands - beforePitch == 10U);
        assert(NeckPitch_TestPhase() == PHASE_RUN && NeckPitch_TestTargetReached());
        puts("Neck/pitch scheduler: 1 ms control slot, alternate axes, 2 ms per axis PASS");
        return 0;
    }

#if defined(RM2027_UPPER_TRANSPORT)
    if (argc == 3 && strcmp(argv[2], "friction") == 0)
    {
        modelMotorMailbox = true;
        frictionRequested = true;
        stepMs = 1U;
        CAN_RxHeaderTypeDef frame = {.IDE = CAN_ID_STD, .RTR = CAN_RTR_DATA, .DLC = 8U};
        const uint8_t feedback[8] = {0};
        uint32_t beforeNeck = neckCommands, beforePitch = pitchCommands;
        for (unsigned i = 0U; i < 100U; i++)
        {
            frame.StdId = 0x203U;
            assert(Friction_ParseFeedback(&frame, feedback));
            frame.StdId = 0x204U;
            assert(Friction_ParseFeedback(&frame, feedback));
            Step(2U, config.RaisedRad, 0.0f, true);
        }
        assert(frictionFrames == 10U && nonzeroFrictionFrames == 10U);
        assert(neckCommands - beforeNeck == 45U && pitchCommands - beforePitch == 45U);
        assert(PitchStatus().LastMIT.Valid && PitchStatus().LastMIT.TargetReached);
        assert(PitchStatus().LastMIT.Kp == 30.0f && PitchStatus().LastMIT.Kd == 3.0f);
        frictionRequested = false;
        for (unsigned i = 0U; i < 120U; i++) Step(2U, config.RaisedRad, 0.0f, true);
        assert(frictionFrames > 10U && nonzeroFrictionFrames == 10U && !Friction_IsReady());
        puts("Upper CAN2 shared slot: no starvation, motor cadence and stop output PASS");
        return 0;
    }
#endif

    /* 运行中直接换目标，经过中点检查下巴指令插值及特种帧计数。 */
    uint32_t beforeSwitch = specialFrames;
    Step(1U, config.RaisedRad, 0.0f, true);
    for (unsigned i = 0U; i < 8U; i++) Step(1U, config.RaisedRad + 0.015f, 0.0f, true);
    assert(!NeckPitch_TestTargetReached());
    assert((((lastNeckCommand[3] & 15U) << 8) | lastNeckCommand[4]) == 0U);
    assert((((uint16_t)lastNeckCommand[5] << 4) | (lastNeckCommand[6] >> 4)) == 4095U);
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
    assert(specialFrames == beforeSwitch && NeckPitch_TestPhase() == PHASE_RUN);

    /* 收缩到位后短碰：同样允许回位。 */
    StopAndStart(1U, config.FoldRad + 0.10f);
    HoldRecovery(1U, config.FoldRad - 0.002f, -0.08f);
    const uint32_t commandsBeforeBusy = neckCommands;
    motorFreeMailboxes = 0U;
    for (unsigned i = 0U; i < 10U; ++i) Step(1U, config.FoldRad, 0.0f, true);
    assert(neckCommands == commandsBeforeBusy && NeckPitch_TestPhase() == PHASE_RUN);
    motorFreeMailboxes = 3U;
    for (unsigned i = 0U; i < 10U; ++i) Step(1U, config.FoldRad, 0.0f, true);
    CheckHold(config.FoldRad);
    motorSendResult = HAL_ERROR;
    for (unsigned i = 0U; i < 4U; ++i) Step(1U, config.FoldRad, 0.0f, true);
    assert(NeckPitch_TestPhase() == PHASE_FAULT && (NeckPitch_TestFault() & 64U));
    motorSendResult = HAL_OK;

    /* 保持阶段短时速度峰值不应立即停机，持续超速仍停机。 */
    StopAndStart(2U, -2.040f);
    ReachTarget(2U, -2.040f);
    for (unsigned i = 0U; i < 5U; ++i) Step(2U, -2.040f + 0.08f, 2.00f, true);
    assert(NeckPitch_TestPhase() == PHASE_RUN);
    for (unsigned i = 0U; i < 15U; ++i) Step(2U, -2.040f, 0.0f, true);
    for (unsigned i = 0U; i < 20U; ++i) Step(2U, -2.040f, 2.00f, true);
    assert(NeckPitch_TestPhase() == PHASE_FAULT);
    assert((NeckPitch_TestFault() & 4U) != 0U);

    /* 保持恢复期间收到 STOP：立即回到 STOP，不应继续驱动。 */
    StopAndStart(2U, -2.040f);
    ReachTarget(2U, -2.040f);
    for (unsigned i = 0U; i < 20U; ++i) Step(2U, -2.040f + 0.08f, 0.0f, true);
    Step(0U, -2.040f + 0.08f, 0.0f, true);
    assert(NeckPitch_TestPhase() == PHASE_STOP);

    /* 无进展窗口当前按用户要求关闭：持续小偏差保持不应立即停机。 */
    StopAndStart(1U, config.FoldRad + 0.10f);
    ReachTarget(1U, config.FoldRad - 0.002f);
    for (unsigned i = 0U; i < 6100U; ++i) Step(1U, config.FoldRad - 0.08f, 0.0f, true);
    assert(NeckPitch_TestPhase() == PHASE_RUN);

    /* 从区间外折叠，放行后退回起点触发间隙丢失。 */
    Step(1U, config.FoldRad + 0.10f, 0.0f, true);
    assert(NeckPitch_TestPhase() == PHASE_FAULT && NeckPitch_TestFault() == 128U);
    StopAndStart(1U, -1.50f);
    for (unsigned i = 0; i < 1010U; ++i) Step(1U, -1.50f, 0.0f, true);
    assert(NeckPitch_TestPhase() == PHASE_FAULT && NeckPitch_TestFault() == 128U);

    /* 颈部已让位，但下巴在给定斜坡期间卡住，10 s 无进展后应失能。 */
    followPitch = false;
    NeckPitch_TestSetPitchMeasured(-2.0f);
    StopAndStart(1U, -1.20f);
    for (unsigned i = 0U; i < 1100U; ++i) Step(1U, -1.12f, 0.0f, true);
    assert(NeckPitch_TestPhase() == PHASE_FAULT && NeckPitch_TestFault() == 128U);
    followPitch = true;

    /* 故障锁存仍由真实故障覆盖，下面用行程反向触发。 */

    /* 行程阶段反向位移仍应立即停机。 */
    StopAndStart(2U, -0.958f);
    const float approach[] = {-1.10f, -1.20f, -1.30f, -1.40f, -1.50f, -1.60f, -1.70f, -1.80f, -1.90f, -1.95f, -1.97f};
    for (unsigned i = 0U; i < sizeof(approach) / sizeof(approach[0]); ++i)
    {
        Step(2U, approach[i], 0.0f, true); /* 逐步接近目标，避免历史跳变保护 */
    }
    assert(!NeckPitch_TestTargetReached()); /* 距目标约 0.07 rad，仍在行程中。 */
    Step(2U, -1.84f, 0.0f, true); /* 远离0.13rad，超过反向阈值但低于跳变阈值 */
    if (NeckPitch_TestPhase() != PHASE_FAULT || (NeckPitch_TestFault() & 1U) == 0U)
    {
        fprintf(stderr, "wrong travel: phase=%u fault=0x%02X target=%.3f measured=%.3f reached=%u\n",
            NeckPitch_TestPhase(), NeckPitch_TestFault(), NeckPitch_TestTarget(),
            NeckPitch_TestMeasured(), (unsigned)NeckPitch_TestTargetReached());
        assert(!"wrong travel fault");
    }

    /* 保持恢复期间掉线：仍然停机。 */
    StopAndStart(2U, -2.040f);
    ReachTarget(2U, -2.040f);
    for (unsigned i = 0U; i < 30U; ++i) Step(2U, -2.040f + 0.08f, 0.0f, false);
    assert(NeckPitch_TestPhase() == PHASE_FAULT);
    assert((NeckPitch_TestFault() & 16U) != 0U);

    TestManualPitch();

    puts("Neck/pitch: MIT hold, manual pitch range/rate/hold, frozen base, switching, CAN retry and faults PASS");
    return 0;
}
