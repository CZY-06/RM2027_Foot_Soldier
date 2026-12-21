#ifndef TASK_MANAGER_TEST_HAL_H
#define TASK_MANAGER_TEST_HAL_H
#include "../Gimbal/Fold_Angle/stubs/stm32f4xx_hal.h"
typedef struct { uint32_t CTRL, CYCCNT; } Test_DWT_TypeDef;
typedef struct { uint32_t DEMCR; } Test_CoreDebug_TypeDef;
extern Test_DWT_TypeDef testDwt;
extern Test_CoreDebug_TypeDef testCoreDebug;
extern uint32_t SystemCoreClock;
#define DWT (&testDwt)
#define CoreDebug (&testCoreDebug)
#define DWT_CTRL_CYCCNTENA_Msk 1U
#define CoreDebug_DEMCR_TRCENA_Msk (1U << 24)
#endif
