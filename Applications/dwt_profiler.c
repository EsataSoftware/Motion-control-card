/**
 * @file    dwt_profiler.c
 * @brief   ISR 周期计数实现 (DWT->CYCCNT)
 */

#include "include.h"


#if USE_DWT_PROFILER

/* ══════════════════════════════════════════════════════════════════
 *  统计量
 * ══════════════════════════════════════════════════════════════════ */

static volatile uint8_t  s_ready;      /* DWT 自检是否通过 */
static volatile uint32_t s_peak;       /* 峰值周期 */
static volatile uint32_t s_avg;        /* 一阶 IIR 均值 */
static volatile uint8_t  s_avg_valid;  /* 首次进入前 s_avg 没有意义 */
static volatile uint32_t s_count;      /* 累计次数 */

/* ══════════════════════════════════════════════════════════════════
 *  DWT_Profiler_Init
 * ══════════════════════════════════════════════════════════════════ */

void DWT_Profiler_Init(void)
{
    /* TRCENA=0 时对 DWT 的写入会被硬件忽略。 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

    /* ── 清计数器并使能 ── */
    DWT->CYCCNT = 0;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;

    DWT->CYCCNT = 0;
    for (volatile int i = 0; i < 100; i++)
    {
    }

    s_ready = (DWT->CYCCNT != 0u) ? 1u : 0u;

    s_peak      = 0u;
    s_avg       = 0u;
    s_avg_valid = 0u;
    s_count     = 0u;
}

bool DWT_Profiler_Ready(void)
{
    return (s_ready != 0u);
}

/* ══════════════════════════════════════════════════════════════════
 *  采样
 * ══════════════════════════════════════════════════════════════════ */

uint32_t DWT_Profiler_Enter(void)
{
    if (!s_ready)
        return 0u;

    return DWT->CYCCNT;
}

void DWT_Profiler_Exit(uint32_t t0)
{
    if (!s_ready)
        return;

    uint32_t t1 = DWT->CYCCNT;

    uint32_t cycles = t1 - t0;   /* 无符号相减处理 CYCCNT 回绕 */

    if (cycles > 0x80000000u)    /* 异常差值，丢弃 */
        return;

    /* 峰值: 只升不降, 由 ClearPeak() 归零 */
    if (cycles > s_peak)
        s_peak = cycles;

    /* IIR: 差值必须用有符号，否则 cycles<avg 时无符号右移会把均值推飞。 */
    if (!s_avg_valid)
    {
        s_avg       = cycles;
        s_avg_valid = 1u;
    }
    else
    {
        int32_t d = (int32_t)(cycles - s_avg);
        s_avg = (uint32_t)((int32_t)s_avg + (d >> 4));
    }

    s_count++;
}

/* ══════════════════════════════════════════════════════════════════
 *  读取 / 复位
 * ══════════════════════════════════════════════════════════════════ */

uint32_t DWT_Profiler_Peak(void)  { return s_peak;  }
uint32_t DWT_Profiler_Avg(void)   { return s_avg;   }
uint32_t DWT_Profiler_Count(void) { return s_count; }

void DWT_Profiler_ClearPeak(void)
{
    s_peak = 0u;
}

void DWT_Profiler_Reset(void)
{
    s_peak      = 0u;
    s_avg       = 0u;
    s_avg_valid = 0u;
    s_count     = 0u;
}

#endif /* USE_DWT_PROFILER */
