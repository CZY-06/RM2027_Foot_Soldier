#ifndef HEADING_TEST_STM32F4XX_HAL_H
#define HEADING_TEST_STM32F4XX_HAL_H      /*!< 防止重复包含主机测试 HAL 替身。 */

#include <stddef.h>
#include <stdint.h>

typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY } HAL_StatusTypeDef;
typedef enum { GPIO_PIN_RESET = 0, GPIO_PIN_SET } GPIO_PinState;

typedef struct { int dummy; } SPI_HandleTypeDef;
typedef struct { int dummy; } GPIO_TypeDef;

extern GPIO_TypeDef test_gpioa;
extern GPIO_TypeDef test_gpiob;
#define GPIOA (&test_gpioa)               /*!< 模拟加速度计片选端口。 */
#define GPIOB (&test_gpiob)               /*!< 模拟陀螺仪片选端口。 */
#define GPIO_PIN_0 0x0001U                /*!< PB0 片选掩码。 */
#define GPIO_PIN_4 0x0010U                /*!< PA4 片选掩码。 */

HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *spi, uint8_t *tx, uint8_t *rx,
                                          uint16_t length, uint32_t timeout);
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state);
void HAL_Delay(uint32_t ms);
uint32_t HAL_GetTick(void);
#endif
