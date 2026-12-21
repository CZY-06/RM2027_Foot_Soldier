/**
  * @file    Process_Manager.h
  * @brief   板级控制、诊断任务入口和运行统计读取接口。
  */
#ifndef PROCESS_MANAGER_H
#define PROCESS_MANAGER_H               /*!< 防止重复包含。 */

#include <stdbool.h>
#include <stdint.h>

#define PROCESS_CONTROL_PERIOD_MS 1U    /*!< 控制任务绝对周期，ms，CubeIDE tick 为 1000 Hz。 */
#define PROCESS_DIAGNOSTICS_PERIOD_MS 10U /*!< 诊断任务绝对检查周期，ms，UART1 报文整帧入队。 */
#define PROCESS_SYSTEM_REPORT_MS 1000U  /*!< SYS 统计最短输出间隔，ms。 */

typedef enum
{
  PROCESS_FAULT_NONE = 0,               /*!< 尚未记录任务故障。 */
  PROCESS_FAULT_STACK_OVERFLOW = 1,     /*!< FreeRTOS 栈溢出钩子。 */
  PROCESS_FAULT_HEAP_ALLOCATION = 2,    /*!< FreeRTOS 堆分配失败钩子。 */
  PROCESS_FAULT_TASK_CREATION = 3       /*!< CubeIDE 创建的任一任务返回空句柄。 */
} Process_Manager_Fault;

typedef struct
{
  uint32_t ControlLoops;                 /*!< 控制轮询累计次数。 */
  uint32_t ControlMissed;                /*!< 两次控制起点间隔超过 1500 µs 的累计次数。 */
  uint32_t ControlLastPeriodUs;          /*!< 最近控制起点间隔，µs。 */
  uint32_t ControlMaxPeriodUs;           /*!< 上电以来最大控制起点间隔，µs。 */
  uint32_t ControlMaxExecUs;             /*!< 上电以来控制轮询最大耗时，包含中断时间，µs。 */
  uint32_t DiagnosticsLoops;             /*!< 诊断检查累计次数。 */
  uint32_t DiagnosticsMaxExecUs;         /*!< 诊断轮询最大耗时，包含被抢占时间，µs。 */
  uint32_t WindowSamples;               /*!< 本窗口的有效控制间隔数。 */
  uint64_t WindowPeriodSumUs;           /*!< 本窗口控制间隔总和，µs。 */
  uint32_t WindowPeriodMinUs;           /*!< 本窗口最小控制间隔，µs。 */
  uint32_t WindowPeriodMaxUs;           /*!< 本窗口最大控制间隔，µs。 */
  uint32_t WindowExecMaxUs;             /*!< 本窗口控制轮询最大耗时，µs。 */
  uint32_t WindowExecOverBudget;        /*!< 本窗口控制轮询耗时超过 1000 µs 的次数。 */
  uint32_t WindowTickMin;               /*!< 本窗口两次控制起点最小 RTOS tick 增量。 */
  uint32_t WindowTickMax;               /*!< 本窗口两次控制起点最大 RTOS tick 增量。 */
  uint32_t StackControlBytes;            /*!< ControlTask 历史最小剩余栈，字节。 */
  uint32_t StackDiagnosticsBytes;        /*!< DiagnosticsTask 历史最小剩余栈，字节。 */
  uint32_t StackDefaultBytes;            /*!< defaultTask 历史最小剩余栈，字节。 */
  uint32_t HeapFreeBytes;                /*!< 当前 FreeRTOS 堆剩余字节数。 */
  uint32_t FaultCode;                    /*!< 首次故障码，取 Process_Manager_Fault。 */
  uint32_t FaultDetail;                  /*!< 故障细节，任务创建为零，栈溢出为任务名地址。 */
  uint32_t StackOverflowCount;           /*!< 栈溢出钩子累计调用数，需要 CubeIDE 启用检查。 */
  uint32_t MallocFailCount;              /*!< FreeRTOS 堆分配失败钩子次数，需要 CubeIDE 启用。 */
  uint32_t HeapMinEverBytes;             /*!< FreeRTOS 堆历史最小剩余字节数。 */
} Process_Manager_Statistics;

void Process_Manager_DefaultTask(void *argument);
void Process_Manager_ControlTask(void *argument);
void Process_Manager_DiagnosticsTask(void *argument);
void Process_Manager_RecordFault(Process_Manager_Fault code, uint32_t detail);
void Process_Manager_ReadStatistics(Process_Manager_Statistics *out, bool resetWindow);

#endif
