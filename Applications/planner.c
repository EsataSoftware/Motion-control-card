/**
 * @file    planner.c
 * @brief   运动块队列 + 前瞻速度规划
 *
 * 全部在 1kHz 任务里调用，不进 ISR。
 */

#include "include.h"


/* ══════════════════════════════════════════════════════════════════
 *  常量
 * ══════════════════════════════════════════════════════════════════ */

/* 2^30 —— Q1.15 × Q1.15 的乘积里 "1.0" 的表示。 */
#define VSQ_ONE  (1u << 30)

#define PLANNER_MAX_STEPS 0x7FFFFFu

/* 默认参数 —— 只在新指令没带参数时兜底。
 * 数值沿用旧协议 0x01 指令的默认值, 保持一致。 */
#define PLANNER_DEFAULT_VMAX   3200u
#define PLANNER_DEFAULT_ACCEL  2400u

#define UNIT_ONE 32767

/* ══════════════════════════════════════════════════════════════════
 *  内部状态
 * ══════════════════════════════════════════════════════════════════ */

static MotionBlock s_buf[PLAN_BUFFER_SIZE];
static uint8_t     s_count;

/* 队首已开始执行：入口/出口速度已写进硬件，重算不能改。 */
static uint8_t     s_head_committed;

/* 拐角偏差 h, Q16.16, 单位: 步 */
static fixed_t     s_junction_q16 = FLOAT_TO_FIXED(2.0f);

/* ══════════════════════════════════════════════════════════════════
 *  工具
 * ══════════════════════════════════════════════════════════════════ */

static uint32_t planner_isqrt64(uint64_t x)
{
    if (x == 0)
        return 0;

    uint32_t lo = 0;
    uint32_t hi = 0xFFFFFFFFu;

    while (lo < hi)
    {
        /* 避免 (lo+hi+1)/2 溢出。 */
        uint32_t mid = lo + (hi - lo + 1u) / 2u;

        if ((uint64_t)mid * (uint64_t)mid <= x)
            lo = mid;
        else
            hi = mid - 1u;
    }

    return lo;
}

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

/* vsq_max = a*h*s/(1-s), s=sin(theta/2)。cos=-dot：直行不限速，折返必须停。 */
static uint32_t planner_junction_vsq(const MotionBlock *prev,
                                     const MotionBlock *curr,
                                     uint32_t accel, fixed_t h_q16)
{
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

    uint32_t s = uint16_sqrt(m30);

    if (s == 0u)
        return 0;               /* 精确折返: 必须先停住 */

    if (s >= 32768u)
        return VSQ_MAX;         /* 分母为 0 的边界, 兜底不限速 */

    uint64_t num = (uint64_t)accel * (uint64_t)(uint32_t)h_q16 * (uint64_t)s;
    uint64_t den = 65536ull * (uint64_t)(32768u - s);

    uint64_t vsq = num / den;

    return (vsq > (uint64_t)VSQ_MAX) ? VSQ_MAX : (uint32_t)vsq;
}

/* ══════════════════════════════════════════════════════════════════
 *  块的预处理
 * ══════════════════════════════════════════════════════════════════ */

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

/* 反向保减速可行，正向保加速可行；两趟互相影响，迭代到不动点。
 * 队首已执行时其入口/出口视为既成事实。 */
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
