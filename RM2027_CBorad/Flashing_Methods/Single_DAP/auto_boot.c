#include "auto_boot.h"
#include "update.h"
#include "can.h"

/* The normal CAN1 link uses bank 0 / FIFO1. Reserve one exact extended ID. */
#define AUTO_ID (REQUEST_ID | HELLO)      /*!< 上板应用自动唤起及 CRC 查询的 CAN1 扩展 ID。 */

void AutoBoot_Init(void)
{
    CAN_FilterTypeDef f = {0};
    f.FilterBank = 1;
    f.SlaveStartFilterBank = 14;
    f.FilterMode = CAN_FILTERMODE_IDMASK;
    f.FilterScale = CAN_FILTERSCALE_32BIT;
    f.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    f.FilterActivation = ENABLE;
    f.FilterIdHigh = AUTO_ID >> 13;
    f.FilterIdLow = ((AUTO_ID << 3) | CAN_ID_EXT) & 0xffff;
    f.FilterMaskIdHigh = 0xffff;
    f.FilterMaskIdLow = 0xfffe;
    if (HAL_CAN_ConfigFilter(&hcan1, &f) != HAL_OK) Error_Handler();
#ifdef CAN_AUTOBOOT_START_CAN
    /* 独立测试可只初始化 CAN2，自动升级接口负责启动本板 CAN1。 */
    if (HAL_CAN_GetState(&hcan1) == HAL_CAN_STATE_READY &&
        HAL_CAN_Start(&hcan1) != HAL_OK) Error_Handler();
#endif
}

void AutoBoot_Poll(void)
{
    CAN_RxHeaderTypeDef rx;
    uint32_t data[2];
    if (!HAL_CAN_GetRxFifoFillLevel(&hcan1, CAN_RX_FIFO0) ||
        HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &rx, (uint8_t *)data) != HAL_OK ||
        rx.IDE != CAN_ID_EXT || rx.ExtId != AUTO_ID || rx.RTR != CAN_RTR_DATA ||
        rx.DLC != 8) return;

    if (data[0] == AUTO_ENTER && data[1] == APP_BASE) {
        /* Only the bootloader can acknowledge entry, after its own startup. */
        NVIC_SystemReset();
    }
    if (data[0] != AUTO_CHECK) return;

    CAN_TxHeaderTypeDef tx = {0};
    tx.ExtId = ACK_ID | HELLO;
    tx.IDE = CAN_ID_EXT;
    tx.RTR = CAN_RTR_DATA;
    tx.DLC = 8;
    uint32_t mailbox;
    data[1] = data[1] == *(const uint32_t *)(ACTIVE + 8) ? OK : BAD_IMAGE;
    (void)HAL_CAN_AddTxMessage(&hcan1, &tx, (uint8_t *)data, &mailbox);
}
