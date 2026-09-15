/**
 * @file    dwt_profiler.h
 * @brief   ISR 周期计数 — 基于 Cortex-M3 DWT 循环计数器
 *
 * 为什么需要这个文件 (读起来像废话, 但它是整个 P4 的前提):
 *
 *   在这之前, 仓库里**从来没有实测过中断到底跑多少个时钟周期**。
 *   所有关于性能的说法 —— README 里的 "最高 40kHz 六轴并行"、
 *   S 曲线注释里的 "ISR 安全"、以及 P4 方案里 "从 350 周期降到
 *   65 周期" 这个目标 —— 全部来自静态估算, 没有一个数字有实测支撑。
 *
 *   更要命的是一个可查证的时间线事实: 最后一次成功构建的 .map 是
 *   2025-11-19, 而 S 曲线的提交是 2025-11-29。也就是说**当前工作树里
 *   的 S 曲线 ISR 从未在真实硬件上跑过一次成功的构建**。
 *   在实测之前, 不能对它的性能做任何断言。
 *
 * 本文件只做一件事: 在中断入口读一次 DWT->CYCCNT, 出口再读一次,
 * 记录差值的峰值与滑动平均。不改变任何控制行为。
 *
 * ⚠ 关于"周期数"这个数字怎么读:
 *   它包含 HAL 在调用回调**之前**已经花掉的时间吗? 不包含。
 *   计数从 HAL_TIM_PeriodElapsedCallback() 的第一行开始, 到返回为止。
 *   HAL 在 IRQHandler 里判标志、清标志、查找回调的开销没有计入,
 *   那部分通常还有几十个周期。
 *   所以本工具给出的是**回调本体**的耗时, 是一个下界。
 *   要测整体, 得把探针挪到 stm32f1xx_it.c 的 IRQHandler 里 —— 但那个
 *   文件是 CubeMX 生成物, 动它下次 regen 就没了, 所以没这么做。
 *
 * ⚠ 自身的开销: 两次 CYCCNT 读取 + 几条运算, 约 10~12 个周期。
 *   在 P4 目标 (60~70 周期) 下这是 15% 的量级, 不可忽略 ——
 *   所以在压测性能时应把 USE_DWT_PROFILER 置 0 再测一次,
 *   那个才是真实值, 带探针的值是"带观测者"的值。
 */

#ifndef _DWT_PROFILER_H
#define _DWT_PROFILER_H

#include <stdint.h>
#include <stdbool.h>

/* 置 0 可完全关掉探针 (编译期, 不产生任何代码) */
#ifndef USE_DWT_PROFILER
#define USE_DWT_PROFILER 1
#endif

#if USE_DWT_PROFILER

/**
 * 初始化 DWT 循环计数器。在 SystemClock_Config() 之后调用一次。
 *
 * 必须先置 CoreDebug->DEMCR 的 TRCENA 位, 否则对 DWT 寄存器的写入
 * **会被静默忽略** —— 这就是"CYCCNT 读出来永远是 0"最常见的原因。
 * 本函数会回读 CYCCNT 做一次自检, 结果由 DWT_Profiler_Ready() 查询。
 * 如果 Ready() 返回 false, 说明芯片没有把 DWT 引出来或者调试器占用了
 * 跟踪单元, 此时所有读数都是 0, 不能当作"中断只花 0 周期"。
 */
void DWT_Profiler_Init(void);

/** DWT 是否可用。false 时下面所有读数都无意义 (恒为 0)。 */
bool DWT_Profiler_Ready(void);

/**
 * 进入被测区间, 返回进入时刻的计数器值。
 * 用法:
 *     uint32_t t0 = DWT_Profiler_Enter();
 *     ... 被测代码 ...
 *     DWT_Profiler_Exit(t0);
 */
uint32_t DWT_Profiler_Enter(void);

/** 退出被测区间, 把本次耗时并入统计。 */
void DWT_Profiler_Exit(uint32_t t0);

/** 峰值周期数 (自上次 ClearPeak 以来) */
uint32_t DWT_Profiler_Peak(void);

/**
 * 滑动平均周期数。
 *
 * ⚠ 这**不是**算术平均, 是一阶 IIR: avg += (cycles - avg) >> 4,
 *   时间常数 16 个中断。之所以不用算术平均, 是因为真实的算术平均
 *   需要一个 64 位累加器 (40kHz × 400 周期 × 200 秒就溢出 32 位),
 *   而 ISR 里做 64 位加法要额外的指令和寄存器压力。
 *   IIR 在中断里只有 3 条指令, 代价可忽略。
 *   要看"平均"的准确值, 请用 Peak + 计数自行计算, 或者用调试器读。
 */
uint32_t DWT_Profiler_Avg(void);

/** 累计进入次数 (32 位, 40kHz 下约 30 小时回绕一次) */
uint32_t DWT_Profiler_Count(void);

/** 只清峰值 (保留滑动平均与计数)。查询指令读到峰值后会自动调用。 */
void DWT_Profiler_ClearPeak(void);

/** 全部复位: 峰值 / 滑动平均 / 计数 */
void DWT_Profiler_Reset(void);

#else /* USE_DWT_PROFILER == 0 */

/* 关掉时全部退化为空操作, 调用点不用加条件编译 */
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
