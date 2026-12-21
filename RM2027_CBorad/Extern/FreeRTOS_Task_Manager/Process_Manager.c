/**
  * @file    Process_Manager.c
  * @brief   板级控制与诊断任务调度，提供周期、耗时、栈和堆统计。
  */
#include "Process_Manager.h"
#include "FreeRTOS.h"
#include "task.h"
#include "Board_Config.h"
#include "Common/Uart1_Buffer.h"
#include <stdio.h>

#ifdef CAN_AUTOBOOT
#include "auto_boot.h"
#endif

#if defined(RM2027_IMU_DIAG)
#include "Imu_Diagnostic.h"
#elif defined(RM2027_FOLD_UPPER_APP)
#include "Gimbal/Upper_Gimbal.h"
#elif defined(RM2027_FOLD_ANGLE_TEST)
#include "Fold_Angle_Test.h"
#if defined(RM2027_NECK_TUNE) && RM2027_BOARD_ROLE == RM2027_ROLE_LOWER
#include "Neck_Tune.h"
#endif
#endif

#if defined(RM2027_GIMBAL_RELAY)
#include "Gimbal_Relay.h"
#endif

#if RM2027_BOARD_ROLE == RM2027_ROLE_LOWER
#include "Board/LowerBoard.h"
#else
#include "Board/UpperBoard.h"
#if defined(RM2027_FOLD_OBSERVE_TEST)
#include "Gimbal/Gimbal_App.h"
#include "Gimbal_Observe.h"
#elif defined(RM2027_SHOOT_TEST)
#include "Shoot_Observe.h"
#endif
#endif

#if RM2027_BOARD_ROLE == RM2027_ROLE_LOWER && !defined(RM2027_IMU_DIAG) && \
    !defined(RM2027_FOLD_ANGLE_TEST) && !defined(RM2027_GIMBAL_RELAY)
#include "Classic/Chassis_Wheels.h"
#endif

static volatile Process_Manager_Statistics statistics;
static TaskHandle_t controlTask, defaultTask;

/** @brief 记录首次任务故障，供调试器或统计日志读取。 */
void Process_Manager_RecordFault(Process_Manager_Fault code, uint32_t detail)
{
  uint32_t irq = __get_PRIMASK();
  __disable_irq();
  if (statistics.FaultCode == PROCESS_FAULT_NONE)
  {
    statistics.FaultCode = code;
    statistics.FaultDetail = detail;
  }
  __set_PRIMASK(irq);
}

#if configCHECK_FOR_STACK_OVERFLOW > 0
/** @brief CubeIDE 启用栈检查后生效，故障现场记录后停止调度。 */
void vApplicationStackOverflowHook(TaskHandle_t task, char *name)
{
  (void)task;
  statistics.StackOverflowCount++;
  Process_Manager_RecordFault(PROCESS_FAULT_STACK_OVERFLOW, (uint32_t)(uintptr_t)name);
  taskDISABLE_INTERRUPTS();
  for (;;) __NOP();
}
#endif

#if configUSE_MALLOC_FAILED_HOOK == 1
/** @brief CubeIDE 启用分配失败钩子后记录首次故障，分配调用者仍需检查返回值。 */
void vApplicationMallocFailedHook(void)
{
  statistics.MallocFailCount++;
  Process_Manager_RecordFault(PROCESS_FAULT_HEAP_ALLOCATION, 0U);
}
#endif

/** @brief 短临界区复制统计，可同时取走当前窗口以免清零时丢失样本。 */
void Process_Manager_ReadStatistics(Process_Manager_Statistics *out, bool resetWindow)
{
  if (out == NULL) return;
  uint32_t irq = __get_PRIMASK();
  __disable_irq();
  *out = statistics;
  if (resetWindow)
  {
    statistics.WindowSamples = 0U;
    statistics.WindowPeriodSumUs = 0U;
    statistics.WindowPeriodMinUs = 0U;
    statistics.WindowPeriodMaxUs = 0U;
    statistics.WindowExecMaxUs = 0U;
    statistics.WindowExecOverBudget = 0U;
    statistics.WindowTickMin = 0U;
    statistics.WindowTickMax = 0U;
  }
  __set_PRIMASK(irq);
}

static uint32_t CyclesToUs(uint32_t cycles)
{
  return (uint32_t)((uint64_t)cycles * 1000000U / SystemCoreClock);
}

static void ControlWork(void)
{
#ifdef CAN_AUTOBOOT
  AutoBoot_Poll();
#endif
#if defined(RM2027_IMU_DIAG)
  ImuDiagnostic_ControlPoll();
#elif defined(RM2027_FOLD_UPPER_APP)
  UpperGimbal_Poll();
#elif defined(RM2027_FOLD_ANGLE_TEST)
  FoldAngle_ControlPoll();
#elif defined(RM2027_GIMBAL_RELAY)
#if RM2027_BOARD_ROLE == RM2027_ROLE_UPPER
  GimbalApp_Poll(false);
#endif
  GimbalRelay_Poll();
#elif RM2027_BOARD_ROLE == RM2027_ROLE_LOWER
  LowerBoard_Poll();
#else
#if !defined(RM2027_FOLD_OBSERVE_TEST)
  UpperBoard_Poll();
#endif
#if defined(RM2027_FOLD_OBSERVE_TEST)
  GimbalApp_Poll(false);
#elif defined(RM2027_SHOOT_TEST)
  ShootObserve_Poll();
#endif
#endif
}

static void DiagnosticsWork(void)
{
#if defined(RM2027_IMU_DIAG)
  ImuDiagnostic_ReportPoll();
#elif defined(RM2027_FOLD_UPPER_APP)
  /* 上板业务遥测由控制任务按 CAN1 时隙提交，串口 SYS 仍在诊断任务。 */
#elif defined(RM2027_FOLD_ANGLE_TEST)
  FoldAngle_Report();
#elif defined(RM2027_GIMBAL_RELAY)
#if RM2027_BOARD_ROLE == RM2027_ROLE_LOWER
  GimbalRelay_Report();
#endif
#elif RM2027_BOARD_ROLE == RM2027_ROLE_LOWER
  LowerBoard_Report();
#elif defined(RM2027_FOLD_OBSERVE_TEST)
  Gimbal_TestReport();
#elif defined(RM2027_SHOOT_TEST)
  ShootObserve_Report();
#else
  UpperBoard_Report();
#endif
}

/** @brief 绝对周期等待，超期后从当前 tick 重新排程，避免连续补跑控制。 */
static void WaitPeriod(TickType_t *lastWake, uint32_t periodMs)
{
  TickType_t period = pdMS_TO_TICKS(periodMs);
  TickType_t now = xTaskGetTickCount();
  if ((TickType_t)(now - *lastWake) >= period) *lastWake = now;
  vTaskDelayUntil(lastWake, period);
}

/** @brief 保留 CubeIDE 已创建的默认任务，由 RTOS 阻塞等待。 */
void Process_Manager_DefaultTask(void *argument)
{
  (void)argument;
  defaultTask = xTaskGetCurrentTaskHandle();
  for (;;) vTaskDelay(pdMS_TO_TICKS(1000U));
}

/** @brief AboveNormal 控制入口，每 1 ms 拥有输入、IMU、CAN 和电机状态更新。 */
void Process_Manager_ControlTask(void *argument)
{
  (void)argument;
  controlTask = xTaskGetCurrentTaskHandle();
  /* IMU 初始化已使用 DWT，继续累计同一计数器。 */
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  TickType_t lastWake = xTaskGetTickCount(), previousTick = lastWake;
  uint32_t previousCycles = DWT->CYCCNT;
  for (;;)
  {
    uint32_t start = DWT->CYCCNT;
    TickType_t tick = xTaskGetTickCount();
    uint32_t periodUs = CyclesToUs(start - previousCycles);
    uint32_t tickDelta = (TickType_t)(tick - previousTick);
    previousCycles = start;
    previousTick = tick;
    if (statistics.ControlLoops != 0U)
    {
      statistics.ControlLastPeriodUs = periodUs;
      if (periodUs > statistics.ControlMaxPeriodUs) statistics.ControlMaxPeriodUs = periodUs;
      if (periodUs > PROCESS_CONTROL_PERIOD_MS * 1000U + 500U) statistics.ControlMissed++;
      if (statistics.WindowSamples == 0U || periodUs < statistics.WindowPeriodMinUs)
        statistics.WindowPeriodMinUs = periodUs;
      if (periodUs > statistics.WindowPeriodMaxUs) statistics.WindowPeriodMaxUs = periodUs;
      if (statistics.WindowSamples == 0U || tickDelta < statistics.WindowTickMin)
        statistics.WindowTickMin = tickDelta;
      if (tickDelta > statistics.WindowTickMax) statistics.WindowTickMax = tickDelta;
      statistics.WindowPeriodSumUs += periodUs;
      statistics.WindowSamples++;
    }
    ControlWork();
    statistics.ControlLoops++;
    uint32_t execUs = CyclesToUs(DWT->CYCCNT - start);
    if (execUs > statistics.ControlMaxExecUs) statistics.ControlMaxExecUs = execUs;
    if (execUs > statistics.WindowExecMaxUs) statistics.WindowExecMaxUs = execUs;
    if (execUs > PROCESS_CONTROL_PERIOD_MS * 1000U) statistics.WindowExecOverBudget++;
    WaitPeriod(&lastWake, PROCESS_CONTROL_PERIOD_MS);
  }
}

/** @brief 栈扫描在低优先级诊断任务执行，剩余栈量统一换算为字节。 */
static void SampleMemory(void)
{
  if (controlTask != NULL)
    statistics.StackControlBytes = uxTaskGetStackHighWaterMark(controlTask) * sizeof(StackType_t);
  statistics.StackDiagnosticsBytes = uxTaskGetStackHighWaterMark(NULL) * sizeof(StackType_t);
  if (defaultTask != NULL)
    statistics.StackDefaultBytes = uxTaskGetStackHighWaterMark(defaultTask) * sizeof(StackType_t);
  statistics.HeapFreeBytes = xPortGetFreeHeapSize();
  statistics.HeapMinEverBytes = xPortGetMinimumEverFreeHeapSize();
}

static void ReportStatistics(uint32_t now)
{
#if defined(RM2027_NECK_TUNE) && RM2027_BOARD_ROLE == RM2027_ROLE_LOWER
  if (NeckTune_WaveActive()) return;
#endif
#if !defined(CLASSIC_VOFA_ENABLED) || !CLASSIC_VOFA_ENABLED
  static uint32_t previous;
  if (now - previous < PROCESS_SYSTEM_REPORT_MS) return;
  previous = now;
  static Process_Manager_Statistics status;
  static char line[896];
  Uart1_BufferStats uart;
  Uart1_Buffer_GetStats(&uart);
  Process_Manager_ReadStatistics(&status, true);
  int size = snprintf(line, sizeof(line),
      "SYS ctrl_loops=%lu ctrl_miss=%lu ctrl_max_us=%lu ctrl_per_us=%lu ctrl_max_per_us=%lu "
      "win_n=%lu win_per_avg=%lu win_per_min=%lu win_per_max=%lu win_exec_max=%lu win_over=%lu "
      "win_tick_min=%lu win_tick_max=%lu diag_loops=%lu diag_max_us=%lu "
      "stk_ctrl=%lu stk_diag=%lu stk_default=%lu heap=%lu heap_min=%lu "
      "fault=%lu detail=%lu stack_ovf=%lu malloc_fail=%lu u1_rx=%lu u1_rxerr=%lu u1_rxovf=%lu u1_hwerr=%lu u1_tx=%lu u1_txdrop=%lu u1_txovf=%lu u1_rxp=%u u1_txp=%u\r\n",
      (unsigned long)status.ControlLoops, (unsigned long)status.ControlMissed,
      (unsigned long)status.ControlMaxExecUs, (unsigned long)status.ControlLastPeriodUs,
      (unsigned long)status.ControlMaxPeriodUs, (unsigned long)status.WindowSamples,
      (unsigned long)(status.WindowSamples == 0U ? 0U : status.WindowPeriodSumUs / status.WindowSamples),
      (unsigned long)status.WindowPeriodMinUs, (unsigned long)status.WindowPeriodMaxUs,
      (unsigned long)status.WindowExecMaxUs, (unsigned long)status.WindowExecOverBudget,
      (unsigned long)status.WindowTickMin, (unsigned long)status.WindowTickMax,
      (unsigned long)status.DiagnosticsLoops, (unsigned long)status.DiagnosticsMaxExecUs,
      (unsigned long)status.StackControlBytes, (unsigned long)status.StackDiagnosticsBytes,
      (unsigned long)status.StackDefaultBytes, (unsigned long)status.HeapFreeBytes,
      (unsigned long)status.HeapMinEverBytes,
      (unsigned long)status.FaultCode, (unsigned long)status.FaultDetail,
      (unsigned long)status.StackOverflowCount, (unsigned long)status.MallocFailCount,
      (unsigned long)uart.RxBytes, (unsigned long)uart.RxErrors, (unsigned long)uart.RxOverflow,
      (unsigned long)uart.HardwareErrors, (unsigned long)uart.TxBytes,
      (unsigned long)uart.TxDroppedFrames, (unsigned long)uart.TxOverflow,
      (unsigned)uart.RxPending, (unsigned)uart.TxPending);
  if (size > 0 && (unsigned)size < sizeof(line))
    (void)Uart1_Buffer_Write((const uint8_t *)line, (uint16_t)size);
#else
  (void)now;
#endif
}

/** @brief BelowNormal 诊断入口，按快照格式化日志并读取运行统计。 */
void Process_Manager_DiagnosticsTask(void *argument)
{
  (void)argument;
  TickType_t lastWake = xTaskGetTickCount();
  uint32_t previousMemory = HAL_GetTick() - 100U;
#if defined(RM2027_NECK_TUNE) && RM2027_BOARD_ROLE == RM2027_ROLE_LOWER
  const uint32_t diagnosticsPeriod = NECK_TUNE_WAVE_MS;
#else
  const uint32_t diagnosticsPeriod = PROCESS_DIAGNOSTICS_PERIOD_MS;
#endif
  for (;;)
  {
    uint32_t start = DWT->CYCCNT;
    DiagnosticsWork();
    uint32_t now = HAL_GetTick();
    if (now - previousMemory >= 100U)
    {
      previousMemory = now;
      SampleMemory();
    }
    ReportStatistics(now);
    statistics.DiagnosticsLoops++;
    uint32_t execUs = CyclesToUs(DWT->CYCCNT - start);
    if (execUs > statistics.DiagnosticsMaxExecUs) statistics.DiagnosticsMaxExecUs = execUs;
    WaitPeriod(&lastWake, diagnosticsPeriod);
  }
}
