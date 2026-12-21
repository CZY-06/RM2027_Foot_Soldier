#include "Shoot/Friction_Wheels.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

CAN_TypeDef test_can1, test_can2;
static CAN_HandleTypeDef bus = {.Instance = CAN2};
static uint32_t tick;
static CAN_FilterTypeDef filter;
static CAN_TxHeaderTypeDef tx_header;
static uint8_t tx_data[8];
static unsigned tx_count;

uint32_t HAL_GetTick(void) { return tick; }
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *can, CAN_FilterTypeDef *f)
{
    assert(can == &bus && f->FilterBank == 15U && f->FilterFIFOAssignment == CAN_FILTER_FIFO0);
    filter = *f;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *can, const CAN_TxHeaderTypeDef *h,
    const uint8_t *d, uint32_t *mailbox)
{
    assert(can == &bus && h->StdId == 0x200U && h->DLC == 8U);
    tx_header = *h;
    can->Instance->TSR |= CAN_TSR_TXOK0;
    memcpy(tx_data, d, 8U);
    tx_count++;
    *mailbox = 1U;
    return HAL_OK;
}
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *can)
{ assert(can == &bus); return 3U; }
HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef *can, uint32_t mailbox)
{ (void)can; (void)mailbox; return HAL_OK; }
bool HAL_CAN_IsTxMessagePending(CAN_HandleTypeDef *can, uint32_t mailbox)
{ (void)can; (void)mailbox; return false; }

static int16_t slot(unsigned offset)
{
    return (int16_t)(((uint16_t)tx_data[offset] << 8) | tx_data[offset + 1U]);
}

static void feedback(uint16_t id, int16_t rpm, int16_t current, uint8_t error)
{
    CAN_RxHeaderTypeDef header = {.StdId = id, .IDE = CAN_ID_STD, .RTR = CAN_RTR_DATA, .DLC = 8U};
    uint8_t data[8] = {0};
    data[0] = 0x12U;
    data[2] = (uint8_t)((uint16_t)rpm >> 8);
    data[3] = (uint8_t)rpm;
    data[4] = (uint8_t)((uint16_t)current >> 8);
    data[5] = (uint8_t)current;
    data[6] = 35U;
    data[7] = error;
    assert(Friction_ParseFeedback(&header, data));
}

int main(void)
{
    assert(Friction_Init(&bus));
    assert(Friction_ConfigureFilter(&bus) == HAL_OK);
    assert(filter.FilterScale == CAN_FILTERSCALE_16BIT && filter.FilterMode == CAN_FILTERMODE_IDLIST);
    assert((filter.FilterIdHigh >> 5) == 0x203U && (filter.FilterMaskIdHigh >> 5) == 0x204U);
    feedback(0x203U, 0, 0, 0U);
    feedback(0x204U, 0, 0, 0U);
    assert(Friction_FeedbackMask() == 3U);

    tick = 100U;
    Friction_Poll(tick, true);
    assert(Friction_IsRunning());
    assert(tx_header.StdId == 0x200U);
    int16_t right = slot(4U);
    int16_t left = slot(6U);
    assert(right < -350 && right > -500);
    assert(left > 350 && left < 500);

    /* 1 kHz 更新；目标斜坡 4000 rpm/s，反馈逐渐跟随到 4000 rpm。 */
    for (unsigned ms = 0U; ms < 1500U; ++ms)
    {
        tick = 101U + ms;
        uint32_t simulated = (ms * 4000U) / 150U;
        if (simulated > 4000U) simulated = 4000U;
        int16_t speed = (int16_t)simulated;
        feedback(0x203U, (int16_t)-speed, (int16_t)(right / 8), 0U);
        feedback(0x204U, speed, (int16_t)(left / 8), 0U);
        Friction_Poll(tick, true);
        right = slot(4U);
        left = slot(6U);
    }
    assert(Friction_IsReady());
    const Friction_WheelState *w = Friction_GetWheel(FRICTION_WHEEL_RIGHT);
    assert(w != NULL && w->Seen && w->RawRPM == -4000);
    assert(Friction_GetWheel(FRICTION_WHEEL_LEFT)->RawRPM == 4000);

    /* 掉速立即撤销就绪。 */
    tick = 1700U;
    feedback(0x203U, -2400, 1000, 0U);
    feedback(0x204U, 4000, 1000, 0U);
    Friction_Poll(tick, true);
    assert(!Friction_IsReady());

    /* 反馈超时触发故障并停止输出。 */
    tick = 1900U;
    Friction_Poll(tick, true);
    assert(Friction_HasFault() && !Friction_IsRunning());
    memset(tx_data, 0xFF, sizeof(tx_data));
    Friction_Poll(1911U, true);
    assert(slot(4U) == 0 && slot(6U) == 0);
    assert(Friction_HasFault());

    /* 撤销请求后清除故障，恢复反馈可重新启动。 */
    Friction_Poll(1920U, false);
    assert(!Friction_HasFault());
    feedback(0x203U, 0, 0, 0U);
    feedback(0x204U, 0, 0, 0U);
    Friction_Poll(1930U, true);
    assert(Friction_IsRunning() && !Friction_HasFault());

    /* 关闭请求后主动制动：输出与当前反馈转速相反，降到阈值并保持后归零。 */
    tick = 1950U;
    feedback(0x203U, -500, 0, 0U);
    feedback(0x204U, 500, 0, 0U);
    Friction_Poll(1950U, true);
    Friction_Poll(1960U, false);
    assert(!Friction_IsRunning() && !Friction_IsReady());
    tick = 1961U;
    feedback(0x203U, -500, 0, 0U);
    feedback(0x204U, 500, 0, 0U);
    Friction_Poll(1961U, false);
    assert(slot(4U) > 0 && slot(6U) < 0);
    unsigned stopTick = 1970U;
    for (unsigned i = 0U; i < 12U; ++i)
    {
        tick = stopTick;
        feedback(0x203U, 0, 0, 0U);
        feedback(0x204U, 0, 0, 0U);
        Friction_Poll(tick, false);
        stopTick += 10U;
    }
    assert(slot(4U) == 0 && slot(6U) == 0);
    puts("Friction wheels PASS: bench gains/ramp/filter, signed 0x200 slots, ready window/timeout, fault latch, active brake");
    return 0;
}
