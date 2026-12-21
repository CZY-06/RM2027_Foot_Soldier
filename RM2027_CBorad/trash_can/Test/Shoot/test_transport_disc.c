#include "Shoot/Transport_Disc.h"
#include "Shoot/Shoot_App.h"
#include "Remote_Control/OperatingMode.h"
#include "Common/CAN_Tx.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

CAN_TypeDef test_can1, test_can2;
static CAN_HandleTypeDef bus = {.Instance = CAN2};
static uint32_t tick;
static Lower_ControlTypeDef control;
static int16_t sentCurrent;
static unsigned sendCount;

uint32_t HAL_GetTick(void) { return tick; }
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *can, CAN_FilterTypeDef *f)
{
    assert(can == &bus && f->FilterBank == 15U && f->FilterFIFOAssignment == CAN_FILTER_FIFO0);
    return HAL_OK;
}
void TestCAN_TxPoll(void) {}
HAL_StatusTypeDef TestCAN_Send(CAN_HandleTypeDef *can, const CAN_TxHeaderTypeDef *header,
    const uint8_t data[8], TestCAN_TxTypeDef *request)
{
    assert(can == &bus && header->StdId == 0x1FFU && header->DLC == 8U);
    (void)header;
    sentCurrent = (int16_t)(((uint16_t)data[0] << 8) | data[1]);
    sendCount++;
    if (request != NULL) request->Pending = 0U;
    return HAL_OK;
}
void TestCAN_Abort(TestCAN_TxTypeDef *request) { if (request) request->Pending = 0U; }
const Lower_ControlTypeDef *LowerControl_Read(void) { return &control; }
bool LowerMode_Allows(Lower_ModeTypeDef module)
{
    return control.Ready && !control.Stop && module == LOWER_DISC;
}

static void feedback(uint16_t angle, int16_t rpm, int16_t current, uint8_t error)
{
    CAN_RxHeaderTypeDef header = {.StdId = 0x205U, .IDE = CAN_ID_STD, .RTR = CAN_RTR_DATA, .DLC = 8U};
    uint8_t data[8] = {0};
    data[0] = (uint8_t)(angle >> 8);
    data[1] = (uint8_t)angle;
    data[2] = (uint8_t)((uint16_t)rpm >> 8);
    data[3] = (uint8_t)rpm;
    data[4] = (uint8_t)((uint16_t)current >> 8);
    data[5] = (uint8_t)current;
    data[7] = error;
    Disc_ParseFeedback(&header, data);
}
static void permitted(void)
{
    memset(&control, 0, sizeof(control));
    control.Ready = true;
    control.Source = CONTROL_RADIO;
    control.Raised = true;
    control.FrictionRequested = true;
    control.FrictionReady = true;
}
static void step(uint32_t ms)
{
    tick += ms;
    ShootApp_Poll();
}

int main(void)
{
    assert(ShootApp_Init(&bus) == HAL_OK);
    permitted();
    tick = 100U;
    feedback(0U, 0, 0, 0U);
    ShootApp_Poll();
    Disc_StatusTypeDef status;
    Disc_GetStatus(&status);
    assert(status.State == 0U && status.PendingBalls == 0U);

    /* 单球事件：180° 输出 × 36 减速比换算为转子 counts。 */
    control.FeedCount = 1U;
    control.FeedSequence = 1U;
    ShootApp_Poll();
    Disc_GetStatus(&status);
    assert(status.State == 1U && status.PendingBalls == 1U && status.FeedSequence == 1U);
    step(1U);
    assert(sentCurrent > 0);
    float target = status.TargetCounts;
    assert(fabsf(target - 180.0f * 36.0f / 360.0f * 8192.0f) < 1.0f);

    /* 模拟拨盘向目标推进并稳定，事件完成后不因同 FeedSequence 重复动作。 */
    float pos = 0.0f;
    for (unsigned i = 0U; i < 1400U; ++i)
    {
        step(10U);
        Disc_GetStatus(&status);
        if (status.State == 0U) break;
        float delta = status.TargetCounts - pos;
        float move = delta > 400.0f ? 400.0f : (delta < -400.0f ? -400.0f : delta);
        pos += move;
        int16_t rpm = (int16_t)(move * 6.0f); /* 400 counts/10ms -> 240 counts/10ms ≈ 1750 rpm? */
        if (fabsf(delta) < 50.0f) rpm = 0;
        feedback((uint16_t)((int32_t)pos & 0x1FFFU), rpm, 500, 0U);
        ShootApp_Poll();
    }
    step(10U);
    Disc_GetStatus(&status);
    assert(status.State == 0U && status.PendingBalls == 0U);
    assert(status.FeedSequence == 1U && status.EndReason == DISC_END_SETTLED && status.FeedbackFresh);
    unsigned before = sendCount;
    step(10U);
    step(10U);
    assert(sendCount > before && sentCurrent == 0);

    /* 4 球事件：忙时新事件丢弃，不叠加。 */
    control.FeedCount = 4U;
    control.FeedSequence = 2U;
    ShootApp_Poll();
    Disc_GetStatus(&status);
    assert(status.State == 1U && status.PendingBalls == 4U);
    control.FeedCount = 1U;
    control.FeedSequence = 3U;
    ShootApp_Poll();
    Disc_GetStatus(&status);
    assert(status.State == 1U && status.PendingBalls == 4U && status.FeedSequence == 3U);
    /* 中途失权立即取消并归零。 */
    control.FrictionReady = false;
    step(10U);
    Disc_GetStatus(&status);
    assert(status.State == 0U && status.PendingBalls == 0U);
    assert(sentCurrent == 0 && status.EndReason == DISC_END_PERMISSION);

    /* 卡球超时 20000 ms。 */
    permitted();
    control.FeedCount = 1U;
    control.FeedSequence = 4U;
    ShootApp_Poll();
    feedback(0U, 0, 0, 0U);
    for (unsigned i = 0U; i < 1999U; ++i)
    {
        feedback(0U, 0, 0, 0U);
        step(10U);
    }
    Disc_GetStatus(&status);
    assert(status.State == 1U);
    step(10U);
    Disc_GetStatus(&status);
    assert(status.State == 0U && status.Fault == 1U && status.EndReason == DISC_END_TIMEOUT);

    /* 电机错误码立即停止。 */
    permitted();
    control.FeedCount = 1U;
    control.FeedSequence = 5U;
    ShootApp_Poll();
    feedback(0U, 0, 0, 6U);
    step(10U);
    Disc_GetStatus(&status);
    assert(status.State == 0U && status.Fault == 4U && status.EndReason == DISC_END_MOTOR);
    puts("Transport disc PASS: FeedSequence consume once, single/four queue, busy drop, permission loss, timeout and motor error");
    return 0;
}
