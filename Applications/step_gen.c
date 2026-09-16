/**
 * @file    step_gen.c
 * @brief   块引擎 — Bresenham 多轴插补 + 脉冲输出
 *
 * ISR: 换段 / Bresenham / 写 BSRR。1kHz: 取块、切段、填缓冲。
 */

#include "include.h"


/* ══════════════════════════════════════════════════════════════════
 *  引脚映射
 * ══════════════════════════════════════════════════════════════════ */

/* 端口序号: 0=A, 1=B, 2=C。 */
#define PORT_A 0u
#define PORT_B 1u
#define PORT_C 2u

static uint8_t  s_axis_port[MOTOR_COUNT];   /* 每轴在哪个端口 */
static uint32_t s_axis_bit [MOTOR_COUNT];   /* 每轴的 BSRR 位 */
static uint32_t s_port_mask[3];             /* 每个端口上所有 STEP 脚的位或 */
static uint8_t  s_pinmap_ok;                /* 映射表是否全部认得出来 */

/* ══════════════════════════════════════════════════════════════════
 *  单时基 (TIM6)
 * ══════════════════════════════════════════════════════════════════ */

static TIM_HandleTypeDef s_tim;
static uint8_t           s_acquired;

bool StepGen_IsAcquired(void) { return s_acquired != 0; }

bool StepGen_OwnsTimer(TIM_HandleTypeDef *htim)
{
    return (htim == &s_tim) ? true : false;
}

/* 段环形缓冲：1kHz 生产 / ISR 消费，无锁 SPSC。 */
typedef struct
{
    uint16_t arr;          /* 本段的定时器 ARR */
    uint8_t  new_block;    /* 1 = 本段是新块的第一个段 */
    uint8_t  rsv;
    uint32_t events;       /* 本段包含多少个事件 */

    uint32_t block_events;        /* 仅 new_block 段有效 */
} StepSegment;

static StepSegment      s_ring[SEG_RING_SIZE];
static volatile uint8_t s_ring_head;    /* ISR 消费位置 */
static volatile uint8_t s_ring_tail;    /* 任务生产位置 */

static inline uint8_t ring_empty(void)
{
    return (s_ring_head == s_ring_tail) ? 1u : 0u;
}

static inline uint8_t ring_full(void)
{
    return ((uint8_t)((s_ring_tail + 1u) & (SEG_RING_SIZE - 1u)) == s_ring_head)
           ? 1u : 0u;
}

/* DDA 描述符 FIFO：跨块预取时 ISR 与任务不打架。 */
typedef struct
{
    uint32_t steps[MOTOR_COUNT];    /* |steps[i]|, Bresenham 的步进量 */
    int8_t   sign [MOTOR_COUNT];    /* +1 / −1, 逻辑位置累加用 */
    uint32_t N;                     /* step_event_count */

    uint32_t dir_set[3];            /* ISR 换块时写 DIR，不能任务预取时写 */
    uint32_t dir_clr[3];            /* 该拉低的 DIR 位 */
} DdaDesc;

static DdaDesc          s_pend[PLAN_BUFFER_SIZE];
static volatile uint8_t s_pend_head;
static volatile uint8_t s_pend_tail;

#define PEND_MASK ((uint8_t)(PLAN_BUFFER_SIZE - 1u))

static inline uint8_t pend_empty(void) { return (s_pend_head == s_pend_tail) ? 1u : 0u; }
static inline uint8_t pend_full(void)
{
    return ((uint8_t)((s_pend_tail + 1u) & PEND_MASK) == s_pend_head) ? 1u : 0u;
}

/* ══════════════════════════════════════════════════════════════════
 *  ISR 侧状态 (只有 ISR 读写)
 * ══════════════════════════════════════════════════════════════════ */

static uint32_t s_dda_steps [MOTOR_COUNT];
static int32_t  s_dda_count [MOTOR_COUNT];
static int32_t  s_dda_sign  [MOTOR_COUNT];
static uint32_t s_dda_N;

static uint32_t s_seg_left;               /* 当前段还剩多少个事件 */
static uint32_t s_events_left;            /* 当前块还剩多少事件 */

static volatile uint32_t s_underrun;
static volatile uint32_t s_done_count;    /* 已跑完的块数 (任务会来收) */

/* 定时器是否在跑。ISR 和任务都会写, uint8 单字节读写是原子的。
 * 任务靠它判断"要不要启动", ISR 靠它维护。 */
static volatile uint8_t  s_running;

static volatile uint8_t  s_killed;   /* 急停锁死，Acquire 才解锁 */

/* ══════════════════════════════════════════════════════════════════
 *  任务侧状态 (只有 1kHz 任务读写)
 * ══════════════════════════════════════════════════════════════════ */

static uint8_t  s_have_cur;     /* 是否正在为某个块产段 */
static uint8_t  s_rel;          /* 该块相对队首的偏移 */
static uint8_t  s_dda_pushed;   /* 该块的 DDA 是否已推入 FIFO */
static uint32_t s_pos;          /* 该块内已产出的事件数 */

/* 该块的梯形参数 (自包含 —— 不持有指向 planner 队列的指针,
 * 因为出队时队列会被 memmove 整体前移) */
static uint32_t s_N, s_Na, s_Nc, s_Nd;
static uint32_t s_vsq_a, s_vsq_p, s_vsq_x;

static uint32_t s_last_underrun;

/* ══════════════════════════════════════════════════════════════════
 *  引脚与时钟
 * ══════════════════════════════════════════════════════════════════ */

/* 端口 → 序号。认不出返回 0xFF。 */
static uint8_t port_index(GPIO_TypeDef *p)
{
    if (p == GPIOA) return PORT_A;
    if (p == GPIOB) return PORT_B;
    if (p == GPIOC) return PORT_C;
    return 0xFFu;
}

static void build_pinmap(void)
{
    s_pinmap_ok = 1;

    for (uint8_t p = 0; p < 3u; p++)
        s_port_mask[p] = 0;

    for (uint8_t i = 0; i < MOTOR_COUNT; i++)
    {
        GPIO_TypeDef *p = step_ports[i + 1];       /* 映射表是 1 起始的 */
        uint16_t      b = step_pins[i + 1];

        uint8_t pi = port_index(p);
        if (pi == 0xFFu) { s_pinmap_ok = 0; pi = PORT_A; }
        s_axis_port[i] = pi;

        s_axis_bit[i] = (uint32_t)b;
        s_port_mask[s_axis_port[i]] |= (uint32_t)b;
    }
}

static void pins_set_mode(uint32_t mode)
{
    GPIO_InitTypeDef gi = {0};

    gi.Mode  = mode;
    gi.Pull  = GPIO_NOPULL;
    gi.Speed = GPIO_SPEED_FREQ_HIGH;

    if (s_port_mask[PORT_A] != 0u) { gi.Pin = s_port_mask[PORT_A]; HAL_GPIO_Init(GPIOA, &gi); }
    if (s_port_mask[PORT_B] != 0u) { gi.Pin = s_port_mask[PORT_B]; HAL_GPIO_Init(GPIOB, &gi); }
    if (s_port_mask[PORT_C] != 0u) { gi.Pin = s_port_mask[PORT_C]; HAL_GPIO_Init(GPIOC, &gi); }
}

/* STEP 引脚改为普通推挽输出 (块引擎用) */
static void pins_to_gpio(void)
{
    pins_set_mode(GPIO_MODE_OUTPUT_PP);
}

/* 还原 STEP 为定时器复用，必须含 TIM2 部分重映射（轴3 PB10）。 */
static void pins_to_af(void)
{
    __HAL_AFIO_REMAP_TIM2_PARTIAL_2();
    pins_set_mode(GPIO_MODE_AF_PP);
}

static void pins_all_low(void)
{
    GPIOA->BRR = s_port_mask[PORT_A];
    GPIOB->BRR = s_port_mask[PORT_B];
    GPIOC->BRR = s_port_mask[PORT_C];
}

static void timer_init(void)
{
    __HAL_RCC_TIM6_CLK_ENABLE();

    s_tim.Instance               = TIM6;
    s_tim.Init.Prescaler         = 72u - 1u;   /* 72MHz / 72 = 1MHz, 1 计数 = 1µs */
    s_tim.Init.CounterMode       = TIM_COUNTERMODE_UP;
    s_tim.Init.Period            = 65535u;
    s_tim.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;

    s_tim.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;

    HAL_TIM_Base_Init(&s_tim);

    HAL_NVIC_SetPriority(TIM6_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(TIM6_IRQn);
}

/* ══════════════════════════════════════════════════════════════════
 *  初始化
 * ══════════════════════════════════════════════════════════════════ */

void StepGen_Init(void)
{
    build_pinmap();

    s_ring_head = s_ring_tail = 0;
    s_pend_head = s_pend_tail = 0;
    s_have_cur  = 0;
    s_rel       = 0;
    s_acquired  = 0;
    s_running   = 0;
    s_killed    = 0;

    /* 注意: 这里**不打开 TIM6、也不动引脚**。
     * 开机默认还是老的六定时器路径, 一切照旧。 */
}

/* ══════════════════════════════════════════════════════════════════
 *  接管 / 交还
 * ══════════════════════════════════════════════════════════════════ */

bool StepGen_Acquire(void)
{
    if (s_acquired)
    {
        s_killed = 0;
        return true;
    }

    if (!s_pinmap_ok)
        return false;                   /* 映射表里有认不出的端口 */

    if (Motor_AnyRunning())
        return false;

    if (Homing_IsBusy())
        return false;

    if (!Planner_IsEmpty())
        return false;

    timer_init();
    pins_all_low();
    pins_to_gpio();

    s_ring_head = s_ring_tail = 0;
    s_pend_head = s_pend_tail = 0;
    s_have_cur  = 0;
    s_rel       = 0;
    s_seg_left  = 0;
    s_events_left = 0;
    s_done_count  = 0;
    s_underrun    = 0;
    s_last_underrun = 0;
    s_running     = 0;

    /* 解锁急停。放在最后 —— 前面所有检查都通过了才说明这次接管是
     * 真的成立, 提前解锁会让"接管失败"和"解锁"这两件事脱节。 */
    s_killed = 0;

    s_acquired = 1;
    return true;
}

bool StepGen_Release(void)
{
    if (!s_acquired)
        return true;

    if (Motor_AnyRunning())
        return false;

    HAL_TIM_Base_Stop_IT(&s_tim);
    s_running = 0;

    pins_all_low();
    pins_to_af();

    s_acquired = 0;
    return true;
}

/* ══════════════════════════════════════════════════════════════════
 *  梯形规划与切段 (1kHz 任务侧)
 * ══════════════════════════════════════════════════════════════════ */

static uint32_t vsq_at(uint32_t pos)
{
    if (pos < s_Na)
    {
        /* 加速段: vsq_a → vsq_p */
        return s_vsq_a + (uint32_t)(((uint64_t)(s_vsq_p - s_vsq_a) * pos) / s_Na);
    }

    if (pos < s_Na + s_Nc)
        return s_vsq_p;                 /* 匀速段 */

    /* 减速段: vsq_p → vsq_x, 按"还剩多少事件"插值 */
    {
        uint32_t left = s_N - pos;
        return s_vsq_x + (uint32_t)(((uint64_t)(s_vsq_p - s_vsq_x) * left) / s_Nd);
    }
}

static void load_block(const MotionBlock *b)
{
    s_N = b->step_event_count;

    uint64_t two_aL = 2ull * (uint64_t)b->accel * (uint64_t)b->length_steps;

    uint32_t vsq_p;
    if (two_aL == 0)
    {
        /* 加速度或长度为 0 —— 没法加减速, 只能按入口速度匀速走完。 */
        vsq_p = b->vsq_entry;
    }
    else
    {
        uint64_t s = ((uint64_t)b->vsq_entry + (uint64_t)b->vsq_exit + two_aL) >> 1;
        if (s > (uint64_t)b->vsq_nominal)
            s = b->vsq_nominal;
        vsq_p = (uint32_t)s;
    }

    /* 峰值不能低于两端 —— 否则会算出负的加速距离。 */
    if (vsq_p < b->vsq_entry) vsq_p = b->vsq_entry;
    if (vsq_p < b->vsq_exit)  vsq_p = b->vsq_exit;

    s_vsq_a = b->vsq_entry;
    s_vsq_p = vsq_p;
    s_vsq_x = b->vsq_exit;

    if (two_aL == 0)
    {
        s_Na = 0;
        s_Nd = 0;
    }
    else
    {
        s_Na = (uint32_t)(((uint64_t)s_N * (vsq_p - s_vsq_a)) / two_aL);
        s_Nd = (uint32_t)(((uint64_t)s_N * (vsq_p - s_vsq_x)) / two_aL);
    }

    /* 整数取整可能让两段之和略微超过 N。直接截断, 退化成三角形 ——
     * 宁可少一段匀速, 也不要让 Nc 变成负数 (无符号下是个天文数字)。 */
    if (s_Na > s_N) s_Na = s_N;
    if (s_Na + s_Nd > s_N) s_Nd = s_N - s_Na;

    s_Nc = s_N - s_Na - s_Nd;

    s_pos        = 0;
    s_dda_pushed = 0;

    /* ── 使能与方向 ──
     * 使能可以立刻给 (驱动器提前通电只是保持位置, 无害)。
     * 方向不行 —— 见 build_dda_desc() 的说明。 */
    for (uint8_t i = 0; i < MOTOR_COUNT; i++)
    {
        if (b->steps[i] == 0)
            continue;

        Motor[i + 1].en = ENABLE;

        Motor[i + 1].mode = Constant_step;
        HAL_GPIO_WritePin(en_ports[i + 1], en_pins[i + 1], GPIO_PIN_SET);
    }
}

static void build_dda_desc(DdaDesc *d, const MotionBlock *b)
{
    for (uint8_t p = 0; p < 3u; p++)
    {
        d->dir_set[p] = 0;
        d->dir_clr[p] = 0;
    }

    for (uint8_t i = 0; i < MOTOR_COUNT; i++)
    {
        int32_t v = b->steps[i];

        d->steps[i] = (v < 0) ? (uint32_t)(-v) : (uint32_t)v;
        d->sign[i]  = (v < 0) ? (int8_t)-1 : (int8_t)1;

        if (v == 0)
            continue;

        uint8_t pi = port_index(dir_port[i + 1]);
        if (pi == 0xFFu)
            continue;                   /* 认不出的端口: 不写方向, 只走脉冲 */

        if (v < 0) d->dir_set[pi] |= dir_pins[i + 1];
        else       d->dir_clr[pi] |= dir_pins[i + 1];
    }

    d->N = b->step_event_count;
}

static void produce(void)
{
    while (!ring_full())
    {
        /* ── 当前没有在产段的块 → 从队列里找一个 ── */
        if (!s_have_cur)
        {
            const MotionBlock *b = 0;

            while (s_rel < Planner_UsedSlots())
            {
                b = Planner_At(s_rel);
                if (b != 0) break;
                s_rel++;
            }

            if (b == 0)
                return;                 /* 队列空了, 没得产 */

            load_block(b);
            s_have_cur = 1;
        }

        const MotionBlock *cb = Planner_At(s_rel);
        if (cb == 0)
        {
            /* 队列被清空了 (急停/中止) —— 与上面 b == 0 同理。 */
            s_have_cur = 0;
            return;
        }

        /* ── DDA 描述符: 每个块只推一次, 且必须在本块第一个段之前 ──
         * 顺序很重要: ISR 是先读到 new_block 段、再照着这个描述符切
         * 换步进量的。所以描述符必须先入队, 段才能入队。 */
        if (!s_dda_pushed)
        {
            if (pend_full())
                return;                 /* 背压: 等 ISR 消费 */

            build_dda_desc(&s_pend[s_pend_tail], cb);

            /* 发布屏障 —— 见下面段缓冲里同样的说明 */
            __DMB();
            s_pend_tail = (uint8_t)((s_pend_tail + 1u) & PEND_MASK);
            s_dda_pushed = 1;
        }

        /* ── 本块产出完毕 → 换下一个 ── */
        if (s_pos >= s_N)
        {
            s_have_cur = 0;
            s_rel++;
            continue;
        }

        uint32_t pos = s_pos;

        uint32_t v = uint16_sqrt(vsq_at(pos));
        if (v == 0) v = 1;

        uint32_t de = (uint32_t)(((uint64_t)v * SEG_MAX_DUR_US) / 1000000u);
        if (de == 0) de = 1;
        if (de > s_N - pos) de = s_N - pos;

        /* 段内用**中点速度**作为恒定速率。
         * 段内的事件数是固定的, 所以位置不会累积误差 —— 段内速率的
         * 近似只造成速度纹波, 不造成轮廓误差。 */
        uint32_t mid = pos + de / 2u;
        uint32_t v_mid = uint16_sqrt(vsq_at(mid));
        if (v_mid == 0) v_mid = 1;

        uint32_t arr = TIMER_CLK_HZ / v_mid;
        if (arr > 0u) arr -= 1u;
        if (arr > 0xFFFFu) arr = 0xFFFFu;
        if (arr < 2u) arr = 2u;

        StepSegment *sg = &s_ring[s_ring_tail];
        sg->arr          = (uint16_t)arr;
        sg->events       = de;
        sg->new_block    = (pos == 0u) ? 1u : 0u;   /* 本块第一个段 */
        sg->rsv          = 0;
        sg->block_events = s_N;                     /* 只在 new_block 段上有效 */

        __DMB();
        s_ring_tail = (uint8_t)((s_ring_tail + 1u) & (SEG_RING_SIZE - 1u));

        if (s_rel == 0u && pos == 0u)
            Planner_MarkHeadCommitted();

        s_pos += de;
    }
}

/* ══════════════════════════════════════════════════════════════════
 *  ISR
 * ══════════════════════════════════════════════════════════════════ */

void StepGen_IsrTick(void)
{
    /* ── 1. 换段 ── */
    if (s_seg_left == 0u)
    {
        if (ring_empty())
        {
            HAL_TIM_Base_Stop_IT(&s_tim);
            s_running = 0;
            pins_all_low();
            s_underrun++;
            s_done_count++;
            return;
        }

        const StepSegment *sg = &s_ring[s_ring_head];

        s_seg_left = sg->events;
        __HAL_TIM_SET_AUTORELOAD(&s_tim, sg->arr);

        if (sg->new_block)
        {
            /* ── 本块的总事件数 ──
             * 这是"这一块开始了"的唯一标志, 所以在这里置。 */
            s_events_left = sg->block_events;

            if (!pend_empty())
            {
                /* 切换 DDA。计数器归零是**正确的**, 不是偷懒:
                 * 由 Bresenham 不变式, 跑满 N 拍后 counter 必然回到 0,
                 * 所以块交界处本来就没有余数需要保留。 */
                const DdaDesc *d = &s_pend[s_pend_head];
                for (uint8_t i = 0; i < MOTOR_COUNT; i++)
                {
                    s_dda_steps[i] = d->steps[i];
                    s_dda_sign [i] = d->sign[i];
                    s_dda_count[i] = 0;
                }
                s_dda_N = d->N;

                GPIOA->BSRR = d->dir_set[PORT_A];
                GPIOB->BSRR = d->dir_set[PORT_B];
                GPIOC->BSRR = d->dir_set[PORT_C];
                GPIOA->BRR  = d->dir_clr[PORT_A];
                GPIOB->BRR  = d->dir_clr[PORT_B];
                GPIOC->BRR  = d->dir_clr[PORT_C];

                s_pend_head = (uint8_t)((s_pend_head + 1u) & PEND_MASK);
            }
        }

        s_ring_head = (uint8_t)((s_ring_head + 1u) & (SEG_RING_SIZE - 1u));
    }

    if (s_dda_N == 0u)
        return;

    uint32_t m[3] = {0u, 0u, 0u};
    const uint32_t N = s_dda_N;

    for (uint8_t i = 0; i < MOTOR_COUNT; i++)
    {
        int32_t c = s_dda_count[i] + (int32_t)s_dda_steps[i];

        if (c > 0)
        {
            c -= (int32_t)N;
            m[s_axis_port[i]] |= s_axis_bit[i];

            /* 逻辑位置累加 (回零的定位基准)。
             * 不走 Homing_IsrTick() 是因为那是**每轴一次函数调用**,
             * 六轴就是六次 —— 在只有 ~40 个周期预算的循环里负担不起。 */
            Motor[i + 1].abs_pos += s_dda_sign[i];
        }

        s_dda_count[i] = c;
    }

    /* ── 3. 上升沿 ──
     * 写 0 是无害的 (BSRR 写 0 位不改变任何引脚), 所以不需要分支。 */
    GPIOA->BSRR = m[PORT_A];
    GPIOB->BSRR = m[PORT_B];
    GPIOC->BSRR = m[PORT_C];

    for (volatile uint32_t d = 0; d < STEP_MIN_HIGH_CYCLES / 4u; d++)
    {
        /* 空转: 每次循环约 4 个周期 */
    }

    /* ── 5. 下降沿 ── */
    GPIOA->BRR = m[PORT_A];
    GPIOB->BRR = m[PORT_B];
    GPIOC->BRR = m[PORT_C];

    /* ── 6. 簿记 ──
     * 放在脉冲之后: 这几条指令就算再慢, 也不影响已经发出的上升沿位置。 */
    s_seg_left--;
    s_events_left--;

    if (s_events_left == 0u)
    {
        s_done_count++;

        if (ring_empty())
        {
            HAL_TIM_Base_Stop_IT(&s_tim);
            s_running = 0;
            pins_all_low();
        }
    }
}

/* ══════════════════════════════════════════════════════════════════
 *  中断入口
 * ══════════════════════════════════════════════════════════════════ */

void TIM6_IRQHandler(void)
{
    HAL_TIM_IRQHandler(&s_tim);
}

/* ══════════════════════════════════════════════════════════════════
 *  1 kHz 任务
 * ══════════════════════════════════════════════════════════════════ */

void StepGen_Task_1kHz(void)
{
    if (!s_acquired)
        return;

    if (s_killed)
        return;

    if (s_underrun != s_last_underrun)
    {
        s_last_underrun = s_underrun;
        StepGen_Abort();
        return;
    }

    /* ── 回收已完成的块 ── */
    while (s_done_count > 0u)
    {
        s_done_count--;
        Planner_Pop();

        if (s_rel > 0u)
            s_rel--;
        else
            s_have_cur = 0;             /* 正在产段的那个块就是刚完成的 */
    }

    /* 出队会把 s_head_committed 清掉。但如果任务已经预取过新队首的段,
     * 那它其实已经在跑了 —— 补一次标记, 否则前瞻会以为还能改它的
     * 入口速度。 */
    if (s_have_cur && s_rel == 0u && s_pos > 0u)
        Planner_MarkHeadCommitted();

    /* ── 供段 ── */
    produce();

    /* ── 启动 ──
     * 只有缓冲里真的有段了才开跑, 否则第一拍就是欠载。
     * 事件的装载由 ISR 在读到 new_block 段时完成, 这里不需要预置。 */
    if (!s_running && !ring_empty())
    {
        s_running = 1;
        HAL_TIM_Base_Start_IT(&s_tim);
    }
}

/* ══════════════════════════════════════════════════════════════════
 *  查询 / 中止
 * ══════════════════════════════════════════════════════════════════ */

bool StepGen_IsBusy(void)
{
    if (!s_acquired)
        return false;

    return (s_running || !ring_empty() || !Planner_IsEmpty()) ? true : false;
}

uint32_t StepGen_Underruns(void)
{
    return s_underrun;
}

void StepGen_Abort(void)
{
    if (!s_acquired)
        return;

    HAL_TIM_Base_Stop_IT(&s_tim);
    s_running = 0;
    pins_all_low();

    /* 关掉所有轴的使能, 与 Motor_EmergencyStop 的约定一致 */
    for (uint8_t i = 1; i <= MOTOR_COUNT; i++)
    {
        Motor[i].mode = STOP_mode;
        Motor[i].en   = 0;
        Motor[i].hz   = 0;
        HAL_GPIO_WritePin(en_ports[i], en_pins[i], GPIO_PIN_RESET);
    }

    /* 清空所有队列。顺序无所谓 —— 全部清干净就对了。 */
    s_ring_head = s_ring_tail = 0;
    s_pend_head = s_pend_tail = 0;
    s_have_cur  = 0;
    s_rel       = 0;
    s_pos       = 0;
    s_seg_left  = 0;
    s_events_left = 0;
    s_done_count  = 0;
    s_dda_N       = 0;

    Planner_Flush();
}

void StepGen_EmergencyStop(void)
{
    /* 先置锁死, 再 Abort —— 顺序不能反。反过来的话, 两者之间那一瞬间
     * 若 1kHz 任务正好跑完 produce(), 它会把定时器重新启动。 */
    s_killed = 1;
    StepGen_Abort();
}
