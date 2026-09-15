/**
 * @file    planner.h
 * @brief   运动块队列 + 前瞻 (look-ahead) 速度规划
 *
 * ══════════════════════════════════════════════════════════════════
 *  这个文件解决什么问题
 * ══════════════════════════════════════════════════════════════════
 *
 * 老架构里每个轴一个定时器, 每段运动独立做加减速, 段与段之间必然
 * 减速到 0。走一条 100 段的折线, 机器就要启停 100 次 —— 又慢又抖。
 *
 * 前瞻要做的事: **在拐角处不减速到 0, 只减速到"过得去"**。
 * 拐角越平缓, 允许的速度越高; 越接近直角, 必须越慢。
 *
 * ══════════════════════════════════════════════════════════════════
 *  关键设计一: 全程在 v² 空间计算, 前瞻里没有任何 sqrt
 * ══════════════════════════════════════════════════════════════════
 *
 * 匀加速的基本关系是  v² = v₀² + 2·a·L。
 * 如果以 v 为变量, 每一步都要开方; 以 v² 为变量, 就只剩乘加。
 * 所以本文件所有速度字段都是 **vsq(= v²)**, 单位 steps²/s²。
 * 唯一一次开方发生在 step_gen 准备段表时 (把 vsq 换成事件周期)。
 *
 * 拐角限速的公式在 v² 空间里也只需要一次乘除:
 *
 *     vsq_max = a · h · s / (1 − s)
 *
 * 其中 s = sin(θ/2), θ 是两段路径的转角, h 是 junction deviation
 * (允许偏离理想路径多少步)。
 *
 * ══════════════════════════════════════════════════════════════════
 *  关键设计二: 为什么用 junction deviation, 而不是经典夹角余弦
 * ══════════════════════════════════════════════════════════════════
 *
 * 经典做法是"每个夹角对应一个速度", 需要 acos + 一张角度→速度表。
 * 在**没有 FPU** 的 Cortex-M3 上自己造 acos 是纯粹的倒退。
 *
 * grbl 的做法 (本文件沿用): 用三角恒等式把 cos 直接变成 sin(θ/2),
 * 全程没有三角函数 —— grbl 源码原话是 "computed without any expensive
 * trig, sin() or acos(), by trig identity"。
 *
 * 而且它只有 **一个物理意义明确的参数 h**: "过这个拐角时, 允许刀尖
 * 偏离理论路径多少步"。h 越小拐角越慢越精确, 越大越快越圆滑。
 * 这比"给每个角度配一个速度"直观得多, 也只需要调一个数。
 *
 * ══════════════════════════════════════════════════════════════════
 *  关键设计三: 简化掉了 grbl 的增量式重算
 * ══════════════════════════════════════════════════════════════════
 *
 * grbl 为长队列做了增量式的 planner_recalculate (记住"最后一个有效
 * 块"、只重算变化的部分), 复杂度不低。
 *
 * 这里用**每次推入新块就整队重算**: 队列上限 16, 反向+正向两趟一共
 * 32 次迭代, 每次几微秒 —— 在 1kHz 任务里占比可以忽略。
 *
 * 代价是 O(n) 而不是 O(1), 收益是"明显正确"。对一个教学仓库,
 * 这个取舍是划算的: 学弟能读懂整队重算, 读不懂 grbl 的增量收敛。
 */

#ifndef _PLANNER_H
#define _PLANNER_H

#include <stdint.h>
#include <stdbool.h>
#include "fixed_math.h"

/* 前瞻队列深度。
 * 16 块在 1kHz 下意味着"最多能提前 16ms 看到未来" —— 对串口喂块的
 * 场景绰绰有余。SRAM 代价 = 16 × sizeof(MotionBlock) ≈ 1.1 KB,
 * 而实测全片只用了 2.94 KB / 48 KB, 不是约束。 */
#ifndef PLAN_BUFFER_SIZE
#define PLAN_BUFFER_SIZE 16
#endif

/* 前瞻不动点迭代的趟数上限。
 * 每一趟都是"只降不升"的更新, 所以一定收敛; 实测两趟就稳定。
 * 这里给 8 是保险 —— 万一遇到构造出来的病态队列, 宁可多算几微秒,
 * 也不要让"收敛"变成一个需要证明的前提。 */
#ifndef PLANNER_MAX_PASSES
#define PLANNER_MAX_PASSES 8
#endif

/* vsq 的饱和上限。
 * v_max 取 65535 steps/s 时 vsq = 4.29e9, 已经贴到 uint32 上限,
 * 再做任何加法都会回绕 —— 而回绕出来的速度值看起来"很正常",
 * 不报错, 只是机器突然飞车。所以所有 vsq 加法都走饱和。
 * 0xF0000000 对应 v ≈ 63456 steps/s, 远高于任何真实步进电机的
 * 可用转速, 但留出了足够的不回绕余量。 */
#define VSQ_MAX 0xF0000000u

/* 运动块标志 */
#define BLOCK_FLAG_NONE      0x00u
#define BLOCK_FLAG_LAST      0x01u  /* 用户显式要求的最后一块 (预留) */

/**
 * MotionBlock — 一个多轴协同运动块
 *
 * 一个块 = "所有轴同时出发、同时到达"的一段直线运动。
 * 这正是 Bresenham 能成立的前提: 各轴按比例分步。
 *
 * ⚠ 实际占用 68 字节, 不是设计文档里写的 52 字节 —— 差的 16 字节是
 *   unit[] 单位向量 (12B) 和两个对齐字节。文档那个数字是漏算了
 *   单位向量的估计值, 这里以实际为准。
 */
typedef struct
{
    int32_t  steps[MOTOR_COUNT];  /* 各轴带符号目标步数 */
    int16_t  unit[MOTOR_COUNT];   /* Q1.15 单位向量, 前瞻算夹角用 */

    uint8_t  axis_mask;           /* 参与运动的轴, bit0=轴1 */
    uint8_t  flags;               /* BLOCK_FLAG_* */
    uint16_t rsv;                 /* 对齐填充 */

    uint32_t vsq_entry;           /* 入口速度² — 前瞻的解 */
    uint32_t vsq_exit;            /* 出口速度² — 由后继块的入口导出 */
    uint32_t vsq_max_entry;       /* 拐角限速给出的入口上限 */
    uint32_t vsq_nominal;         /* 本块名义最高速度² (来自 v_max) */
    uint32_t accel;               /* 加速度, steps/s² */
    uint32_t step_event_count;    /* = max|steps[i]|, Bresenham 的分母 */
    uint32_t length_steps;        /* = isqrt(Σ steps[i]²), 路径长度 */
} MotionBlock;

/* ── 生命周期 ── */

/** 清空队列。上电时调用一次。 */
void Planner_Init(void);

/**
 * 设置拐角偏差 h (单位: 步, Q16.16)。
 * 典型取值 1~10 步。设 0 会让所有拐角都减速到 0 (= 关闭前瞻)。
 */
void Planner_SetJunctionDeviation(fixed_t h_q16);

fixed_t Planner_GetJunctionDeviation(void);

/**
 * 推入一个运动块。
 *
 *   steps[]  : 各轴带符号步数。全 0 的块会被拒绝 (无意义且会让
 *              step_event_count = 0, 变成除零)。
 *   v_max    : 本块允许的最高速度, steps/s (0 则用默认值)
 *   accel    : 本块加速度, steps/s² (0 则用默认值)
 *   v_entry  : 期望的入口速度, steps/s (0 = 不限, 由前瞻决定)
 *   v_exit   : 期望的出口速度, steps/s (0 = 走完停住)
 *
 * 返回 false 表示队列满或参数非法 —— 调用方应回错误码, 不能静默丢弃。
 */
bool Planner_Push(const int32_t steps[MOTOR_COUNT],
                  uint32_t v_max, uint32_t accel,
                  uint32_t v_entry, uint32_t v_exit);

/** 剩余空槽数 (给 0x31 流控指令用) */
uint8_t Planner_FreeSlots(void);
uint8_t Planner_UsedSlots(void);

/** 队首块 (即将执行或正在执行的那个)。空队列返回 0。 */
const MotionBlock *Planner_Head(void);

/**
 * 按队列下标取块 (0 = 队首)。越界返回 0。
 *
 * 给 step_gen 的跨块预取用: 它要把下一个块的段提前切好塞进缓冲,
 * 所以必须能看到队首之后的块。
 *
 * ⚠ 返回的指针在下一次 Planner_Pop() 之后失效 —— 出队是整体
 *   memmove 前移。不要跨调用持有它。
 */
const MotionBlock *Planner_At(uint8_t idx);

/**
 * 标记队首块已执行完毕并释放槽位。
 *
 * ⚠ 只能在 step_gen 确认该块的**最后一个脉冲已经发出**之后调用。
 *   提前调用会让正在执行的块被下一块覆盖, 而 ISR 还在按旧块分步。
 */
void Planner_Pop(void);

/**
 * 告诉规划器"队首块已经开始执行了"。
 *
 * 这一步很关键: 一旦开始执行, 该块的入口速度就已经写进硬件, 出口
 * 速度也决定了它此刻减速段的形状 —— 两者都变成既成事实, 重算时
 * 不能再改。详见 planner.c 里 Planner_Recalculate() 的说明。
 */
void Planner_MarkHeadCommitted(void);

bool Planner_IsEmpty(void);

/** 紧急清空 (急停/中止时用) */
void Planner_Flush(void);

/**
 * 整队重算 (反向遍历 + 正向遍历)。
 * 每次 Planner_Push 后自动调用, 一般不需要手工调。
 */
void Planner_Recalculate(void);

#endif /* _PLANNER_H */
