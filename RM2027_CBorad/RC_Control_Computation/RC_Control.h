#ifndef RC_CONTROL_H
#define RC_CONTROL_H                      /*!< 防止重复包含 RC_Control.h。 */

#include "stm32f4xx_hal.h"
#include "DT7.h"
#include "ET08.h"

typedef enum { RC_DT7, RC_ET08 } RC_Protocol;

typedef struct
{
  UART_HandleTypeDef *UART;             /*!< 由 CubeMX 初始化并绑定 RX DMA。 */
  RC_Protocol Protocol;                 /*!< 同一时间选择一个接收机。 */
  uint32_t TimeoutMs;                   /*!< 末次有效输入的最大有效时间。 */
} RC_InitTypeDef;

typedef struct
{
  RC_Protocol Protocol;
  bool Online;
  bool Failsafe;
  uint32_t LastGoodTick, GoodFrames, BadFrames, LostFrames, UartErrors;
  bool DmaCircular;                     /*!< true 表示当前使用循环 DMA。 */
  uint32_t DmaIdleEvents;                /*!< USART IDLE 通知累计次数。 */
  uint32_t DmaHalfEvents;                /*!< DMA 半传输通知累计次数。 */
  uint32_t DmaFullEvents;                /*!< DMA 全传输通知累计次数。 */
  uint32_t DmaRestarts;                  /*!< 错误后成功重新启动 DMA 的次数。 */
  uint32_t DmaRestartFailures;           /*!< 错误后重新启动 DMA 失败的次数。 */
  uint32_t RxOverruns;                   /*!< 事件队列满或 DMA 覆盖导致的丢弃次数。 */
  union { DT7_StateTypeDef DT7; ET08_StateTypeDef ET08; } Input;
} RC_StateTypeDef;

void RC_StructInit(RC_InitTypeDef *config);
HAL_StatusTypeDef RC_Init(const RC_InitTypeDef *config);
void RC_Poll(void);
bool RC_Read(RC_StateTypeDef *state);
#endif
