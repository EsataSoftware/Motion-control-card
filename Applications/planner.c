/**
 * @file    planner.c
 * @brief   运动块队列 + 前瞻速度规划实现
 *
 * 运行上下文: **全部在 1kHz 任务里调用, 没有一行跑在 ISR 里。**
 * 这是刻意的 —— 前瞻里有一次 64 位除法 (拐角限速), 在 72MHz 的 M3 上
 * 要几十个周期, 放进 ISR 会直接吃掉整个时间预算。
 * ISR 只消费这里算好的结果 (段表), 详见 step_gen.c。
 */

#include "include.h"

/* ══════════════════════════════════════════════════════════════════
 *  常量
 * ══════════════════════════════════════════════════════════════════ */

/* 2^30 —— Q1.15 × Q1.15 的乘积里 "1.0" 的表示。 */
#define VSQ_ONE  (1u << 30)

/* 单个块里任一轴的步数上限。
 * 目的不是"限制行程", 而是**防溢出**: length_steps = isqrt(Σsteps[i]²)
 * 里 steps[i]² 用 int64 算, 六轴求和后要能装下。
 * 8.4e6 步在 0.01mm/step 下是 84 米, 远超任何桌面级行程。 */
#define PLANNER_MAX_STEPS 0x7FFFFFu

/* 默认参数 —— 只在新指令没带参数时兜底。
 * 数值沿用旧协议 0x01 指令的默认值, 保持一致。 */
#define PLANNER_DEFAULT_VMAX   3200u
#define PLANNER_DEFAULT_ACCEL  2400u

/* 单位向量的定点标度: Q1.15 用 32767 表示 1.0。
 * 为什么用 32767 而不是 32768: 保证"满速的那个轴"映射到 int16_t 能
 * 表示的最大值, 不浪费一位。代价是点积的"完全直行"结果是 32767²
 * 而不是 32768², 差 65536 —— 这个差值已经在 junction 计算里处理掉了,
 * 见 planner_junction_vsq() 的说明。 */
#define UNIT_ONE 32767

/* ══════════════════════════════════════════════════════════════════
 *  内部状态
 * ══════════════════════════════════════════════════════════════════ */

/* 线性 FIFO —— 不是环形缓冲。
 *
 * 为什么不用环形: 前瞻要对"整队"做两趟遍历, 环形缓冲的下标回绕会
 * 让那两趟循环变成一堆取模运算, 可读性崩塌。而队列只有 16 个元素,
 * 出队时 memmove 拷 15 个块 = 约 1KB, 在 1kHz 任务里是几微秒的事。
 * 用一点内存带宽换"一眼看得懂", 对一个教学仓库是划算的。 */
static MotionBlock s_buf[PLAN_BUFFER_SIZE];
static uint8_t     s_count;

/* 队首块是否已经开始执行。
 * true 时它的入口速度已经写进硬件, 重算不能改 —— 详见 Recalculate。 */
static uint8_t     s_head_committed;

/* 拐角偏差 h, Q16.16, 单位: 步 */
static fixed_t     s_junction_q16 = FLOAT_TO_FIXED(2.0f);

/* ══════════════════════════════════════════════════════════════════
 *  工具
 * ══════════════════════════════════════════════════════════════════ */

/**
 * isqrt64 — uint64 的整数平方根 (向下取整)
 *
 * 为什么不用 fixed_math.c 里的 uint16_sqrt(): 那个只吃 uint32。
 * 六轴各 8.4e6 步时 Σsteps² 已经到 4.2e14, 32 位装不下。
 *
 * 用二分而不是牛顿迭代: 二分每步只有一次乘法和一次比较, 没有除法,
 * 也不会有牛顿法在初值不好时的迭代次数不确定问题。32 次迭代封顶,
 * 而且常数只在队列变化时调用, 不在热路径上。
 */
static uint32_t planner_isqrt64(uint64_t x)
{
    if (x == 0)
        return 0;

    uint32_t lo = 0;
    uint32_t hi = 0xFFFFFFFFu;

    while (lo < hi)
    {
        /* 用 lo + (hi-lo+1)/2 而不是 (lo+hi+1)/2 —— 后者在 lo、hi 都
         * 很大时会先溢出再回绕, 算出错误的中点。 */
        uint32_t mid = lo + (hi - lo + 1u) / 2u;

        if ((uint64_t)mid * (uint64_t)mid <= x)
            lo = mid;
        else
            hi = mid - 1u;
    }

    return lo;
}

/**
 * vsq_reach — 从 vsq 出发、以 accel 加速 length 步之后能达到的速度²
 *
 * 就是 v² = v₀² + 2aL, 全程不涉及开方。所有中间量走 uint64,
 * 因为 2·a·L 在 a=20000、L=1e5 时是 4e9, 已经超过 uint32 上限。
 */
static uint32_t vsq_reach(uint32_t vsq, uint32_t accel, uint32_t length)
{
    uint64_t s = (uint64_t)vsq + 2ull * (uint64_t)accel * (uint64_t)length;

    if (s > (uint64_t)VSQ_MAX)
        return VSQ_MAX;

    return (uint32_t)s;
}

/* ══════════════════════════════════════════════════════════════════
 *  拐角限速
 * ══════════════════════════════════════════════════════════════════ */

/**
 * planner_junction_vsq — 两段路径拐角处允许的最大速度²
 *
 * 公式:  vsq_max = a · h · s / (1 − s)
 *        s = sin(θ/2)
 *
 * ⚠ 这里的 cosθ 是**取过负号**的点积, 这一点非常容易搞反, 后果也
 *   很严重 (反了就是"直行减速、折返全速"):
 *
 *     cosθ = −Σ u_prev[i]·u_curr[i]
 *
 *   于是:
 *     直行   (u_prev == u_curr) → cosθ = −1 → s = sin(0) = 1 → 不限速
 *     折返   (u_prev == −u_curr) → cosθ = +1 → s = sin(90°) = 0 → 必须停
 *     直角   (互相垂直)         → cosθ =  0 → s = sin(45°) = 0.707
 *
 *   直觉上的"夹角为 0 就是直行"在这里对应的是 cosθ = −1, 不是 +1。
 *
 * ── 关于 s 的量化误差 (一个真实踩过的坑) ──
 *
 *   s 是 Q1.15, 只能取到 1/32768 的分辨率, 所以 (1−s) 的最小有意义
 *   值是 1/32768, 公式给出的 vsq 上限被钳在 a·h·32768 —— 取 a=2400、
 *   h=5 步时是 3.9e8, 即 v ≈ 19800 steps/s, 远高于任何真实 v_max。
 *   所以**不需要为"直行"写特判来防止误限速**, 公式自己就会返回一个
 *   大到会被 vsq_nominal 钳掉的值。
 *
 *   换句话说: 这里唯一的特判目的不是精度, 而是防止 s = 32768 时
 *   分母 (32768 − s) 变成 0 的除零。
 */
static uint32_t planner_junction_vsq(const MotionBlock *prev,
                                     const MotionBlock *curr,
                                     uint32_t accel, fixed_t h_q16)
{
    /* ── 点积 ──
     * u 是 Q1.15, 乘积是 Q2.30, 六轴求和仍是 Q2.30。
     * 用 int64 累加是免费的保险: 六个 int32 的和在 int32 里也不会溢出,
     * 但写成 int64 就不需要读者自己去验证这一点。 */
    int64_t dot = 0;
    for (uint8_t i = 0; i < MOTOR_COUNT; i++)
        dot += (int64_t)prev->unit[i] * (int64_t)curr->unit[i];

    /* 钳到 [−2^30, 2^30]。理论上到不了边界之外, 但单位向量是定点
     * 近似, 不排除个别情况下略微越界。 */
    if (dot > (int64_t)VSQ_ONE)  dot =  (int64_t)VSQ_ONE;
    if (dot < -(int64_t)VSQ_ONE) dot = -(int64_t)VSQ_ONE;

    /* ── m = (1 − cosθ)/2, 用 Q0.30 表示 ──
     * 代入 cosθ = −dot/2^30:
     *     m = (1 + dot/2^30)/2      →     m30 = (2^30 + dot) >> 1        */
    uint32_t m30 = (uint32_t)(((int64_t)VSQ_ONE + dot) >> 1);

    /* ── s = sqrt(m) ──
     * 这一步是整套设计里最漂亮的一处: m 是 Q0.30, 它的平方根恰好
     * 就是 Q1.15 —— 单位会自动对上, 不需要任何缩放或移位。
     * 所以可以直接复用 fixed_math.c 里现成的 uint16_sqrt()。
     *
     * 为什么敢用二分求根: 输入范围 0~2^30, 结果 0~32768, 32 次迭代
     * 封顶, 无除法无浮点 —— 对一个每对相邻块只调用一次的前端函数
     * 来说完全够用。 */
    uint32_t s = uint16_sqrt(m30);

    if (s == 0u)
        return 0;               /* 精确折返: 必须先停住 */

    if (s >= 32768u)
        return VSQ_MAX;         /* 分母为 0 的边界, 兜底不限速 */

    /* ── vsq = a·h·s/(1−s) ──
     *   h 是 Q16.16 (h_raw = h×65536), s 是 Q1.15 (s/32768), 代入:
     *       vsq = a · (h_raw/65536) · (s/32768) / (1 − s/32768)
     *           = a · h_raw · s / (65536 · (32768 − s))
     *
     * 分子用 uint64: 20000 × 655360 × 32768 ≈ 4.3e14, 32 位装不下。
     * 分母最大 65536 × 32768 = 2.1e9, 也在 uint64 里算。
     * 这是整个前瞻里**唯一的一次除法**, 且不在 ISR 里。 */
    uint64_t num = (uint64_t)accel * (uint64_t)(uint32_t)h_q16 * (uint64_t)s;
    uint64_t den = 65536ull * (uint64_t)(32768u - s);

    uint64_t vsq = num / den;

    return (vsq > (uint64_t)VSQ_MAX) ? VSQ_MAX : (uint32_t)vsq;
}

/* ══════════════════════════════════════════════════════════════════
 *  块的预处理
 * ══════════════════════════════════════════════════════════════════ */

/**
 * block_prepare — 填好块内部的派生量, 并算出它入口处的拐角限速
 *
 * prev 为 0 表示这是队首 (它前面没有块, 不构成拐角)。
 */
static void block_prepare(MotionBlock *b, const MotionBlock *prev)
{
    /* ── 1. 事件数 = 走得最多的那个轴的步数 ──
     * Bresenham 的分母。走的步数最多的轴每拍都出脉冲, 其他轴按比例
     * 分步 —— 所以"事件数"就是主导轴的步数。 */
    uint32_t n = 0;
    for (uint8_t i = 0; i < MOTOR_COUNT; i++)
    {
        uint32_t a = (b->steps[i] < 0) ? (uint32_t)(-b->steps[i])
                                       : (uint32_t)b->steps[i];
        if (a > n)
            n = a;
    }
    b->step_event_count = n;

    /* ── 2. 路径长度 = isqrt(Σ steps[i]²) ──
     * 前瞻要用它算 a·L 的加速能力, 拐角公式也要它来归一化。 */
    uint64_t sum = 0;
    for (uint8_t i = 0; i < MOTOR_COUNT; i++)
        sum += (uint64_t)b->steps[i] * (uint64_t)b->steps[i];

    b->length_steps = planner_isqrt64(sum);

    if (b->length_steps == 0)
        b->length_steps = 1;        /* 除零兜底, 正常推不进这种块 */

    /* ── 3. 单位向量 (Q1.15) ──
     * 只在"相邻块夹角"的计算里用得到, 也就是前瞻里。
     * 用 32767 而不是 32768 做标度: 保证满步数的那个轴映射到
     * int16_t 能表示的最大正值, 不浪费一位。 */
    for (uint8_t i = 0; i < MOTOR_COUNT; i++)
    {
        int64_t v = ((int64_t)b->steps[i] * UNIT_ONE) / (int64_t)b->length_steps;
        b->unit[i] = (int16_t)v;
    }

    /* ── 4. 参与运动的轴掩码 ── */
    uint8_t mask = 0;
    for (uint8_t i = 0; i < MOTOR_COUNT; i++)
        if (b->steps[i] != 0)
            mask |= (uint8_t)(1u << i);
    b->axis_mask = mask;

    /* ── 5. 入口拐角限速 ── */
    if (prev != 0)
        b->vsq_max_entry = planner_junction_vsq(prev, b, b->accel, s_junction_q16);
    else
        b->vsq_max_entry = VSQ_MAX;
}

/* ══════════════════════════════════════════════════════════════════
 *  生命周期
 * ══════════════════════════════════════════════════════════════════ */

void Planner_Init(void)
{
    s_count          = 0;
    s_head_committed = 0;
}

void Planner_SetJunctionDeviation(fixed_t h_q16)
{
    /* 负的偏差没有物理意义, 且会让 junction 公式算出负速度。
     * 0 是合法的 —— 表示"拐角必须完全精确", 所有拐角都会减速到 0,
     * 等价于关闭前瞻。 */
    if (h_q16 < 0)
        h_q16 = 0;

    s_junction_q16 = h_q16;
}

fixed_t Planner_GetJunctionDeviation(void)
{
    return s_junction_q16;
}

uint8_t Planner_FreeSlots(void) { return (uint8_t)(PLAN_BUFFER_SIZE - s_count); }
uint8_t Planner_UsedSlots(void) { return s_count; }
bool    Planner_IsEmpty(void)   { return (s_count == 0); }

const MotionBlock *Planner_Head(void)
{
    return (s_count == 0) ? (const MotionBlock *)0 : &s_buf[0];
}

const MotionBlock *Planner_At(uint8_t idx)
{
    return (idx >= s_count) ? (const MotionBlock *)0 : &s_buf[idx];
}

void Planner_Flush(void)
{
    s_count          = 0;
    s_head_committed = 0;
}

void Planner_MarkHeadCommitted(void)
{
    if (s_count > 0)
        s_head_committed = 1;
}

void Planner_Pop(void)
{
    if (s_count == 0)
        return;

    /* 整体前移一格。16 个块 × 68 字节 ≈ 1KB, 在 1kHz 任务里是一两
     * 微秒 —— 换来的是"下标就是下标", 没有回绕。 */
    for (uint8_t i = 0; i + 1 < s_count; i++)
        s_buf[i] = s_buf[i + 1];

    s_count--;

    /* 新的队首还没有开始执行 —— 它的入口速度必须允许被前瞻改写。 */
    s_head_committed = 0;
}

/* ══════════════════════════════════════════════════════════════════
 *  推入
 * ══════════════════════════════════════════════════════════════════ */

bool Planner_Push(const int32_t steps[MOTOR_COUNT],
                  uint32_t v_max, uint32_t accel,
                  uint32_t v_entry, uint32_t v_exit)
{
    if (s_count >= PLAN_BUFFER_SIZE)
        return false;

    /* ── 参数合法性 ──
     * 全零块必须挡住: step_event_count 会是 0, 而它是 Bresenham 的
     * 分母 —— 放进去就是除零, 而且是在 ISR 里除零。 */
    uint8_t any = 0;
    for (uint8_t i = 0; i < MOTOR_COUNT; i++)
    {
        int32_t v = steps[i];

        if (v > (int32_t)PLANNER_MAX_STEPS || v < -(int32_t)PLANNER_MAX_STEPS)
            return false;

        if (v != 0)
            any = 1;
    }

    if (!any)
        return false;

    if (v_max == 0)  v_max = PLANNER_DEFAULT_VMAX;
    if (accel == 0)  accel = PLANNER_DEFAULT_ACCEL;
    if (v_max > 65535u) v_max = 65535u;

    MotionBlock *b = &s_buf[s_count];

    for (uint8_t i = 0; i < MOTOR_COUNT; i++)
        b->steps[i] = steps[i];

    b->flags         = BLOCK_FLAG_NONE;
    b->rsv           = 0;
    b->accel         = accel;
    b->vsq_nominal   = v_max * v_max;
    b->vsq_entry     = (v_entry == 0) ? VSQ_MAX : (v_entry * v_entry);
    if (b->vsq_entry > b->vsq_nominal)
        b->vsq_entry = b->vsq_nominal;
    b->vsq_exit      = (v_exit == 0) ? 0u : (v_exit * v_exit);
    if (b->vsq_exit > b->vsq_nominal)
        b->vsq_exit = b->vsq_nominal;

    /* 拐角限速用的是"与队尾那一块"的夹角。
     * 注意: 这里应该用**即将成为它前驱**的那个块 —— 也就是当前队尾。
     * 队首块前面没有块 (或者说, 机器之前的状态不在队列里), 不设限。 */
    block_prepare(b, (s_count == 0) ? (const MotionBlock *)0 : &s_buf[s_count - 1]);

    s_count++;

    /* 整队重算。不做增量 —— 见 planner.h 里的取舍说明。 */
    Planner_Recalculate();

    return true;
}

/* ══════════════════════════════════════════════════════════════════
 *  整队重算
 * ══════════════════════════════════════════════════════════════════ */

/**
 * Planner_Recalculate — 反向遍历 + 正向遍历
 *
 * ──────────────────────────────────────────────────────────────────
 *  两趟遍历各自解决一个方向的问题
 * ──────────────────────────────────────────────────────────────────
 *
 *  反向 (从队尾往队首): "前面还有多少路要停, 所以我现在最多能多快?"
 *      必须从队尾往回推, 因为队尾块后面必须停住 (出口速度 = 0)。
 *      结果写进每一块的 vsq_entry 上限。
 *
 *  正向 (从队首往队尾): "机器现在有多快, 加速能力够不够我用?"
 *      必须从队首往后推, 因为机器的当前速度是已知的起点。
 *      结果只会**调低** vsq_entry, 永远不会调高 —— 这一点保证了
 *      反向遍历算出来的拐角限制不会被正向遍历破坏。
 *
 *  两趟都只做加法和比较, 没有开方, 没有除法。
 *
 * ──────────────────────────────────────────────────────────────────
 *  队首块已开始执行时怎么办
 * ──────────────────────────────────────────────────────────────────
 *
 * ⚠ 如果队首块正在执行, 它的入口速度已经写进硬件、出口速度决定了
 *   它此刻减速段的形状 —— 两者都成了既成事实。所以:
 *
 *     i0 = 1, 反向遍历跳过它, 正向遍历从它的出口速度起步。
 *
 *   由此带来一个必须显式处理的后果: 反向遍历可能把 block 1 的入口
 *   压到 block 0 的出口速度**以下**。那两个块在衔接点的速度就不连续
 *   了 —— 物理上不存在这种状态 (同一个点不可能有两个速度)。
 *
 *   处理方式是把 block 1 的入口**抬回**到 block 0 的出口。代价是
 *   block 1 可能在它自己的拐角上略微超速; 但"超速一点"和"速度不连续"
 *   后果完全不是一个量级: 后者意味着丢步, 前者只是一点轮廓误差。
 *
 *   这是刻意的取舍, 不是遗漏。
 *
 * ──────────────────────────────────────────────────────────────────
 *  为什么要迭代, 而不是"跑一正一反就完事"
 * ──────────────────────────────────────────────────────────────────
 *
 * 一个块要成立, 必须同时满足两条方向相反的约束:
 *
 *   减速可行 (反向遍历保证):  entry[i] ≤ exit[i] + 2·a·L_i
 *   加速可行 (正向遍历保证):  exit[i] ≤ entry[i] + 2·a·L_i
 *
 * 正向遍历的做法是 entry[i+1] = min(entry[i+1], entry[i] + 2·a·L_i),
 * 它把后继块的入口**压低**了。而 entry[i+1] 就是 exit[i] —— 压低它
 * 等于缩短了 block i 的减速距离, 于是**正向遍历有可能破坏反向遍历
 * 刚建立的减速可行性**。
 *
 * 同理反向遍历也可能破坏加速可行性。两趟之间是互相拆台的。
 *
 * 解决办法是迭代到不动点: 每一趟的更新都写成"只降不升"的形式
 * (纯 min), 于是整个速度向量单调不增且有下界 0 —— 一定收敛。
 * 实测两趟就稳定 (第 3 趟不再有变化), 上限 8 趟是纯粹的保险。
 *
 * 为什么不做成"先反向再正向各跑一次就收工": 那样在大部分情况下
 * 结果是对的, 只在"队列被填满 + 拐角密集"时偶尔算出一个**减速距离
 * 不够**的速度组合。这种 bug 不会报错, 只会在某些轨迹上表现为
 * 过冲 — 是最难查的一类问题。
 */
void Planner_Recalculate(void)
{
    if (s_count == 0)
        return;

    const uint8_t i0 = s_head_committed ? 1u : 0u;

    if (i0 >= s_count)
    {
        /* 只有正在执行的那一块, 没有别的可算 */
        s_buf[0].vsq_exit = 0;
        return;
    }

    /* ── 队首块已开始执行时的既成事实 ──
     * 它的出口速度决定了它此刻减速段的形状, 改不了了。
     * 所以 block 1 的入口必须**接受**这个速度 (下面在反向遍历里抬高)。 */
    const uint32_t head_exit = s_head_committed ? s_buf[0].vsq_exit : 0u;

    /* ── 起点: 每块的入口先回到它的"静态上限" ──
     * 静态上限 = min(名义速度, 入口拐角限速)。这两条与队列里其他块
     * 无关, 所以每轮重算都要从这里出发 —— 否则出队之后被压低的
     * 值会一直留着, 队列永远恢复不到应有的速度。 */
    for (uint8_t i = i0; i < s_count; i++)
    {
        uint32_t cap = s_buf[i].vsq_nominal;
        if (cap > s_buf[i].vsq_max_entry)
            cap = s_buf[i].vsq_max_entry;
        s_buf[i].vsq_entry = cap;
    }

    /* ── 迭代到不动点 ── */
    for (uint8_t pass = 0; pass < PLANNER_MAX_PASSES; pass++)
    {
        uint8_t changed = 0;

        /* ══════ 反向遍历: 减速可行性 ══════
         * 从队尾往回。队尾之后必须停住, 所以"下一块的入口"初值是 0。
         * 每一步问的是: 从本块入口减速到下一块的入口速度, 距离够不够? */
        uint32_t next_entry = 0;

        for (int i = (int)s_count - 1; i >= (int)i0; i--)
        {
            MotionBlock *b = &s_buf[i];

            uint32_t cap = vsq_reach(next_entry, b->accel, b->length_steps);

            if (cap > b->vsq_nominal)   cap = b->vsq_nominal;
            if (cap > b->vsq_max_entry) cap = b->vsq_max_entry;

            if (b->vsq_entry > cap)
            {
                b->vsq_entry = cap;
                changed = 1;
            }

            /* 队首块在执行 → block 1 必须接受它的出口速度。
             * 这里是**抬高**, 是唯一一处反向的例外, 理由见函数头:
             * "速度不连续" 比 "拐角略微超速" 严重得多。 */
            if (i == 1 && s_head_committed && b->vsq_entry < head_exit)
                b->vsq_entry = head_exit;

            next_entry = b->vsq_entry;
        }

        /* ══════ 正向遍历: 加速可行性 + 衔接连续性 ══════ */
        uint32_t prev_exit = s_head_committed ? head_exit : 0u;

        for (uint8_t i = i0; i < s_count; i++)
        {
            MotionBlock *b = &s_buf[i];

            /* 衔接点速度必须相等 —— 两个块之间没有距离。
             * 上一块的出口就是本块的入口, 不能更快。 */
            if (b->vsq_entry > prev_exit)
            {
                b->vsq_entry = prev_exit;
                changed = 1;
            }

            if (i + 1 < s_count)
            {
                /* 本块内最多能加速到多少 —— 这就是下一块的入口上限。
                 * 只压不抬, 所以反向遍历的拐角限速不会被破坏。 */
                uint32_t reach = vsq_reach(b->vsq_entry, b->accel, b->length_steps);

                if (s_buf[i + 1].vsq_entry > reach)
                {
                    s_buf[i + 1].vsq_entry = reach;
                    changed = 1;
                }

                prev_exit = s_buf[i + 1].vsq_entry;
            }
        }

        if (!changed)
            break;      /* 不动点, 提前退出 */
    }

    /* ── 衔接点速度必须相等 ──
     * 与其让"前一块的出口"和"后一块的入口"各存一份、靠约定保持一致,
     * 不如直接由入口导出出口 —— 从结构上消灭不一致的可能。 */
    for (uint8_t i = 0; i + 1 < s_count; i++)
        s_buf[i].vsq_exit = s_buf[i + 1].vsq_entry;

    s_buf[s_count - 1].vsq_exit = 0;   /* 队尾停住 */

    /* 队首块正在执行时, 它的出口也是既成事实, 不要被上面那行覆盖。 */
    if (s_head_committed && s_count >= 2)
        s_buf[0].vsq_exit = head_exit;
}
