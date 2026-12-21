#ifndef FOLD_ANGLE_TEST_HAL_H
#define FOLD_ANGLE_TEST_HAL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY } HAL_StatusTypeDef;

typedef struct
{
    uint32_t TSR;
    uint32_t ESR;
} CAN_TypeDef;

typedef struct { CAN_TypeDef *Instance; } CAN_HandleTypeDef;

extern CAN_TypeDef test_can1;
extern CAN_TypeDef test_can2;
#define CAN1 (&test_can1)
#define CAN2 (&test_can2)

#define CAN_ID_STD 0U
#define CAN_ID_EXT 4U
#define CAN_RTR_DATA 0U
#define CAN_RTR_REMOTE 2U
#define CAN_RX_FIFO0 0U
#define CAN_RX_FIFO1 1U
#define CAN_FILTERMODE_IDLIST 1U
#define CAN_FILTERMODE_IDMASK 0U
#define CAN_FILTERSCALE_16BIT 0U
#define CAN_FILTERSCALE_32BIT 1U
#define CAN_FILTER_FIFO0 0U
#define CAN_FILTER_FIFO1 1U
#define CAN_IT_RX_FIFO0_MSG_PENDING 2U
#define ENABLE 1U
#define DISABLE 0U

#define CAN_TSR_TXOK0 (1UL << 1)
#define CAN_TSR_RQCP0 (1UL << 0)
#define CAN_TSR_ALST0 (1UL << 2)          /*!< 模拟发送仲裁丢失标志。 */
#define CAN_TSR_TERR0 (1UL << 3)          /*!< 模拟发送总线错误标志。 */
#define POSITION_VAL(V) ((uint32_t)__builtin_ctz((unsigned)(V)))

typedef struct
{
    uint32_t StdId, ExtId, IDE, RTR, DLC, TransmitGlobalTime;
} CAN_TxHeaderTypeDef;

typedef struct
{
    uint32_t StdId, ExtId, IDE, RTR, DLC;
} CAN_RxHeaderTypeDef;

typedef struct
{
    uint32_t FilterBank, SlaveStartFilterBank, FilterMode, FilterScale;
    uint32_t FilterFIFOAssignment, FilterActivation;
    uint32_t FilterIdHigh, FilterIdLow, FilterMaskIdHigh, FilterMaskIdLow;
} CAN_FilterTypeDef;

typedef struct { uint32_t dummy; } SPI_HandleTypeDef;
typedef struct { uint32_t dummy; } GPIO_TypeDef;

static inline uint32_t __get_PRIMASK(void) { return 0U; }
static inline void __disable_irq(void) {}
static inline void __set_PRIMASK(uint32_t value) { (void)value; }

typedef struct { uint32_t SR, DR, CR1, CR3; } USART_TypeDef;
typedef struct
{
  USART_TypeDef *Instance;
  void *hdmarx, *hdmatx;
} UART_HandleTypeDef;
typedef USART_TypeDef Test_USART_TypeDef;
extern Test_USART_TypeDef test_usart1;
#define USART1 (&test_usart1)              /*!< 模拟下板键盘输入串口。 */
static inline void __DMB(void) {}
#define USART_SR_PE (1U << 0)             /*!< 奇偶校验错误。 */
#define USART_CR1_TXEIE (1U << 7)          /*!< 发送寄存器空中断。 */
#define USART_CR1_RXNEIE (1U << 5)         /*!< 接收中断。 */
#define USART_CR1_PEIE (1U << 8)           /*!< 奇偶错误中断。 */
#define USART_CR3_EIE (1U << 0)            /*!< 错误中断。 */
#define USART_SR_RXNE (1U << 5)            /*!< 接收数据就绪。 */
#define USART_SR_TXE (1U << 7)             /*!< 发送数据寄存器空。 */
#define USART_SR_ORE  (1U << 3)            /*!< 接收溢出。 */
#define USART_SR_NE   (1U << 2)            /*!< 噪声错误。 */
#define USART_SR_FE   (1U << 1)            /*!< 帧错误。 */

uint32_t HAL_GetTick(void);
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *can);
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *can,
    const CAN_TxHeaderTypeDef *header, const uint8_t *data, uint32_t *mailbox);
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *can, CAN_FilterTypeDef *filter);
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *can);
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef *can, uint32_t flags);
HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef *can, uint32_t mailbox);
bool HAL_CAN_IsTxMessagePending(CAN_HandleTypeDef *can, uint32_t mailbox);
uint32_t HAL_CAN_GetRxFifoFillLevel(CAN_HandleTypeDef *can, uint32_t fifo);
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *can, uint32_t fifo,
    CAN_RxHeaderTypeDef *header, uint8_t *data);

#endif
