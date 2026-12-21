/**
  * @file    Yaw_Axis_Test.c
  * @brief   下板 Yaw 单轴测试入口，负责遥控仲裁、CAN2 分发和串口诊断。
  */
#include "Common/Uart1_Buffer.h"
#include "Board/LowerBoard.h"
#include "Gimbal/Gimbal_App.h"
#include "Gimbal/Yaw_Axis.h"
#include "Remote_Control/OperatingMode.h"
#include "usart.h"

#define YAW_REPORT_MS 200U               /*!< UART1 Yaw 状态行的最短采样间隔，ms。 */

static CAN_HandleTypeDef *yawBus;

/** @brief 绑定 Yaw 执行模块并启动下板 CAN2 反馈接收。 */
HAL_StatusTypeDef LowerBoard_Init(CAN_HandleTypeDef *can)
{
  if (yawBus != NULL || can == NULL || GimbalApp_Init(can, &huart1) != HAL_OK ||
      HAL_CAN_Start(can) != HAL_OK)
  {
    return HAL_ERROR;
  }
  if (HAL_CAN_ActivateNotification(can, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
  {
    (void)HAL_CAN_Stop(can);
    return HAL_ERROR;
  }
  yawBus = can;
  return HAL_OK;
}

/** @brief 单轴固件由本入口将 CAN2 FIFO0 反馈交给 Yaw 执行模块。 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *can)
{
  while (can == yawBus && HAL_CAN_GetRxFifoFillLevel(can, CAN_RX_FIFO0) != 0U)
  {
    CAN_RxHeaderTypeDef header;
    uint8_t data[8];
    if (HAL_CAN_GetRxMessage(can, CAN_RX_FIFO0, &header, data) != HAL_OK) break;
    Gimbal_YawParseFeedback(can, &header, data);
  }
}

/** @brief 控制任务更新输入和 Yaw 执行，诊断任务独立输出状态。 */
void LowerBoard_Poll(void)
{
  if (yawBus == NULL) return;
  RemoteControlTest_InputTypeDef input;
  RemoteControlTest_Poll();
  (void)RemoteControlTest_Read(&input);
  LowerMode_Poll(&input);
  GimbalApp_Poll(!LowerMode_Allows(LOWER_YAW));

}

/** @brief 诊断任务单独输出 Yaw 快照。 */
void LowerBoard_Report(void)
{
  static char line[768];
  static uint32_t lastReport;
  if (yawBus == NULL) return;

  uint32_t now = HAL_GetTick();
  if (now - lastReport < YAW_REPORT_MS) return;
  lastReport = now;
  int count = Gimbal_YawFormat(line, sizeof(line));
  if (count > 0 && (unsigned)count < sizeof(line))
    (void)Uart1_Buffer_Write((const uint8_t *)line, (uint16_t)count);
}
