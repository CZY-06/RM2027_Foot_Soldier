/**
  * @file    Shoot_Lower.c
  * @brief   只观察拨盘 ID 5 的反馈与下板控制来源。
  */
#include "Common/Uart1_Buffer.h"
#include "Shoot_Lower.h"
#include "Remote_Control/OperatingMode.h"
#include <stdio.h>

static volatile int16_t rotorRPM;
static volatile uint32_t frames;
static volatile uint32_t lastTick;

void ShootTest_ParseFeedback(const CAN_RxHeaderTypeDef *header, const uint8_t data[8])
{
  if (header->StdId == 0x205U)
  {
    rotorRPM = (int16_t)(((uint16_t)data[2] << 8) | data[3]);
    lastTick = HAL_GetTick();
    frames++;
  }
}

void ShootTest_Report(void)
{
  static char line[160];
  static uint32_t lastReport;

  uint32_t now = HAL_GetTick();
  if (now - lastReport < 200U) return;
  lastReport = now;
  uint32_t irq = __get_PRIMASK();
  __disable_irq();
  int16_t rpm = rotorRPM;
  uint32_t count = frames;
  uint32_t tick = lastTick;
  Lower_ControlTypeDef control = *LowerControl_Read();
  __set_PRIMASK(irq);
  int size = snprintf(line, sizeof(line),
      "SHOOT disc_id=5 online=%u rpm=%d frames=%lu source=%u ready=%u stop=%u\r\n",
      (unsigned)(count != 0U && now - tick <= 50U), rpm,
      (unsigned long)count, (unsigned)control.Source,
      (unsigned)control.Ready, (unsigned)control.Stop);
  if (size > 0 && (unsigned)size < sizeof(line))
    (void)Uart1_Buffer_Write((const uint8_t *)line, (uint16_t)size);
}
