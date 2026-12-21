/**
  * @file    test_task_manager.c
  * @brief   使用实际任务管理模块验证周期、超期、回绕与诊断调度。
  */
#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include "../../../Extern/FreeRTOS_Task_Manager/Process_Manager.c"

Test_DWT_TypeDef testDwt;
Test_CoreDebug_TypeDef testCoreDebug;
Test_USART_TypeDef test_usart1;
uint32_t SystemCoreClock = 168000000U;
static uint64_t timeUs;
static uint32_t tickOrigin, cycleOrigin;
static unsigned controlCalls, reportCalls, delays, stopAfter, workUs;
static bool runDiagnostics;
static jmp_buf finish;

static void Advance(unsigned us)
{
  timeUs += us;
  testDwt.CYCCNT = cycleOrigin + (uint32_t)(timeUs * 168U);
}

uint32_t HAL_GetTick(void)
{
  return tickOrigin + (uint32_t)(timeUs / 1000U);
}
TickType_t xTaskGetTickCount(void) { return HAL_GetTick(); }
TaskHandle_t xTaskGetCurrentTaskHandle(void) { return (TaskHandle_t)(uintptr_t)1U; }
unsigned uxTaskGetStackHighWaterMark(TaskHandle_t task) { (void)task; return 128U; }
size_t xPortGetFreeHeapSize(void) { return 1800U; }
size_t xPortGetMinimumEverFreeHeapSize(void) { return 1700U; }
void ImuDiagnostic_ControlPoll(void)
{
  assert(testDwt.CYCCNT == cycleOrigin + (uint32_t)(timeUs * 168U));
  controlCalls++;
  Advance(workUs);
}
void ImuDiagnostic_ReportPoll(void) { reportCalls++; Advance(100U); }

void vTaskDelay(TickType_t ticks)
{
  assert(ticks == 1000U);
  delays++;
  longjmp(finish, 1);
}

void vTaskDelayUntil(TickType_t *wake, TickType_t period)
{
  assert(period == (runDiagnostics ? 10U : 1U));
  TickType_t now = xTaskGetTickCount();
  TickType_t next = *wake + period;
  TickType_t remaining = next - now;
  /* Every call blocks for its next future tick, including an overrun. */
  assert(remaining > 0U && remaining <= period);
  Advance(remaining * 1000U - (unsigned)(timeUs % 1000U));
  *wake = next;
  if (++delays == stopAfter) longjmp(finish, 1);
}

static void Reset(void)
{
  statistics = (Process_Manager_Statistics){0};
  timeUs = 0U;
  tickOrigin = 0U;
  cycleOrigin = UINT32_MAX - 10000U;
  testDwt.CYCCNT = cycleOrigin;
  controlCalls = reportCalls = delays = 0U;
  workUs = 100U;
  stopAfter = 8U;
  runDiagnostics = false;
  test_usart1.SR = USART_SR_TXE;
}

int main(void)
{
  Reset();
  if (setjmp(finish) == 0) Process_Manager_DefaultTask(NULL);
  assert(controlCalls == 0U && reportCalls == 0U && delays == 1U);

  Reset();
  if (setjmp(finish) == 0) Process_Manager_ControlTask(NULL);
  assert(controlCalls == 8U && reportCalls == 0U);
  Process_Manager_Statistics snapshot;
  Process_Manager_ReadStatistics(&snapshot, true);
  assert(snapshot.ControlLoops == 8U && snapshot.ControlMissed == 0U);
  assert(snapshot.ControlLastPeriodUs == 1000U && snapshot.ControlMaxExecUs == 100U);
  assert(snapshot.WindowSamples == 7U && snapshot.WindowPeriodSumUs == 7000U);
  assert(snapshot.WindowPeriodMinUs == 1000U && snapshot.WindowPeriodMaxUs == 1000U);
  assert(snapshot.WindowTickMin == 1U && snapshot.WindowTickMax == 1U);
  Process_Manager_ReadStatistics(&snapshot, false);
  assert(snapshot.WindowSamples == 0U && snapshot.WindowPeriodSumUs == 0U);
  assert(snapshot.WindowPeriodMaxUs == 0U && snapshot.ControlLoops == 8U);
  Process_Manager_ReadStatistics(NULL, true);

  Reset();
  workUs = 2500U;
  stopAfter = 3U;
  if (setjmp(finish) == 0) Process_Manager_ControlTask(NULL);
  Process_Manager_ReadStatistics(&snapshot, false);
  assert(snapshot.ControlMissed == 2U && snapshot.WindowExecOverBudget == 3U);
  assert(snapshot.ControlMaxExecUs == 2500U && delays == 3U);

  Reset();
  tickOrigin = UINT32_MAX - 2U;
  if (setjmp(finish) == 0) Process_Manager_ControlTask(NULL);
  assert(statistics.ControlMissed == 0U && statistics.WindowTickMax == 1U);

  Reset();
  runDiagnostics = true;
  if (setjmp(finish) == 0) Process_Manager_DiagnosticsTask(NULL);
  assert(controlCalls == 0U && reportCalls == 8U && statistics.DiagnosticsLoops == 8U);
  assert(statistics.HeapFreeBytes == 1800U && statistics.HeapMinEverBytes == 1700U);
  assert(statistics.StackControlBytes == 512U && statistics.StackDiagnosticsBytes == 512U);

  Process_Manager_RecordFault(PROCESS_FAULT_TASK_CREATION, 123U);
  Process_Manager_RecordFault(PROCESS_FAULT_HEAP_ALLOCATION, 456U);
  Process_Manager_ReadStatistics(&snapshot, true);
  assert(snapshot.FaultCode == PROCESS_FAULT_TASK_CREATION && snapshot.FaultDetail == 123U);
  puts("Task manager: dispatch, absolute periods, overruns, counter wraps, memory, snapshots and UART statistics PASS");
  return 0;
}
