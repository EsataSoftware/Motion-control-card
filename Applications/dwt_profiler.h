/**
 * @file    dwt_profiler.h
 * @brief   ISR 周期计数 — Cortex-M3 DWT CYCCNT
 *
 * 测的是回调本体耗时（不含 HAL IRQHandler 开销），是下界。
 * 压测性能时把 USE_DWT_PROFILER 置 0，排除探针自身约 10 周期开销。
 */

#ifndef _DWT_PROFILER_H
#define _DWT_PROFILER_H

#include <stdint.h>
#include <stdbool.h>

#ifndef USE_DWT_PROFILER
#define USE_DWT_PROFILER 1
#endif

#if USE_DWT_PROFILER

void DWT_Profiler_Init(void);
bool DWT_Profiler_Ready(void);
uint32_t DWT_Profiler_Enter(void);
void DWT_Profiler_Exit(uint32_t t0);
uint32_t DWT_Profiler_Peak(void);
uint32_t DWT_Profiler_Avg(void);     /* 一阶 IIR，不是算术平均 */
uint32_t DWT_Profiler_Count(void);
void DWT_Profiler_ClearPeak(void);
void DWT_Profiler_Reset(void);

#else

#define DWT_Profiler_Init()        ((void)0)
#define DWT_Profiler_Ready()       (false)
#define DWT_Profiler_Enter()       (0u)
#define DWT_Profiler_Exit(t0)      ((void)(t0))
#define DWT_Profiler_Peak()        (0u)
#define DWT_Profiler_Avg()         (0u)
#define DWT_Profiler_Count()       (0u)
#define DWT_Profiler_ClearPeak()   ((void)0)
#define DWT_Profiler_Reset()       ((void)0)

#endif /* USE_DWT_PROFILER */

#endif /* _DWT_PROFILER_H */
