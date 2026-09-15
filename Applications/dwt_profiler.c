/**
 * @file    dwt_profiler.c
 * @brief   ISR 周期计数实现 (DWT->CYCCNT)
 *
 * 设计约束: 本文件的代码运行在**中断上下文**, 且会被 6 轴逐个调用
 * (旧路径) 或每拍调用一次 (新路径)。因此:
 *   - 没有断言, 没有错误分支的字符串
 *   - 没有除法
 *   - 统计量全部是 volatile 的 32 位标量, 读改写不关中断 ——
 *     主循环读到"稍微旧一点"的值是可以接受的, 读到撕裂值不可能
 *     (32 位对齐的标量在 Cortex-M3 上是单指令访问, 天生原子)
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
    /* ── 打开跟踪与调试单元 ──
     * TRCENA 必须先置位。理由不是"clean code", 而是一个很隐蔽的坑:
     * DWT 属于调试外设, 在 TRCENA=0 时对它的**写入被硬件忽略**,
     * 而且读回来是 0 —— 不报错、不 HardFault, 只是所有读数恒为 0。
     * 于是"中断耗时 0 周期"这个荒谬的结论会被当成真的。 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

    /* ── 清计数器并使能 ── */
    DWT->CYCCNT = 0;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;

    /* ── 自检 ──
     * 空转一小段已知的工作量, 看计数器是否真的在走。
     * volatile 保证循环不被优化掉; 100 次迭代 ≥ 数百个周期,
     * 只要 CYCCNT 在工作就不可能还是 0。 */
    DWT->CYCCNT = 0;
    for (volatile int i = 0; i < 100; i++)
    {
        /* 故意空转 */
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

    /* ── 无符号相减天然处理回绕 ──
     * CYCCNT 是 32 位自由计数器, 每 2^32 / 72MHz ≈ 59.6 秒回绕一次。
     * 在"一次中断"这个尺度上不可能跨越回绕点, 所以直接相减就是正确
     * 的周期数 —— 前提是 t1 确实晚于 t0。 */
    uint32_t cycles = t1 - t0;

    /* ── 防御: 半个计数器周期以上的差值一定不是真实的中断耗时 ──
     * 只可能来自"Enter 与 Exit 之间被跨了几十秒", 也就是调用方用错了
     * (比如 Enter 了却忘了 Exit, 几十秒后才补上)。
     * 这种值一旦并进统计, 会永久污染峰值, 所以直接丢弃。 */
    if (cycles > 0x80000000u)
        return;

    /* 峰值: 只升不降, 由 ClearPeak() 归零 */
    if (cycles > s_peak)
        s_peak = cycles;

    /* ── 一阶 IIR: avg += (cycles - avg) >> 4 ──
     * α = 1/16, 时间常数 16 个中断。
     *
     * ⚠ 差值必须用**有符号**算。写成
     *       s_avg += (cycles - s_avg) >> 4;      // 错的
     *   在 cycles < s_avg 时, 无符号相减得到的是一个接近 2^32 的巨数,
     *   右移 4 位后仍然是 2^28 量级, 加回去就把均值推飞了 ——
     *   而且因为是模 2^32 运算, 看起来"还能跑", 只是数字完全不对。
     *   转成 int32 再右移才有正确的算术位移语义。 */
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
