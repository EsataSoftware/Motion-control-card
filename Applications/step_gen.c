/**
 * @file    step_gen.c
 * @brief   块引擎 — Bresenham 多轴插补 + 脉冲输出
 *
 * 职责划分 (与 homing.c 的三层划分同构):
 *
 *   ┌────────────┬────────────────────────────────────────────────┐
 *   │ ISR        │ 只做三件事: 换段、Bresenham 判决、写 BSRR。    │
 *   │            │ 没有开方、没有除法、没有 64 位运算。           │
 *   ├────────────┼────────────────────────────────────────────────┤
 *   │ 1 kHz 任务 │ 取块、梯形规划、切段速率、填环形缓冲。         │
 *   │            │ 所有需要 sqrt 和除法的计算都在这里。           │
 *   ├────────────┼────────────────────────────────────────────────┤
 *   │ planner    │ 块队列 + 前瞻。见 planner.c。                  │
 *   └────────────┴────────────────────────────────────────────────┘
 *
 * ISR 之所以能这么薄, 是因为**速度曲线被提前离散化成了段**。
 * 这正是 AMASS 那一类做法的核心思想: 把"连续的速度函数"换成
 * "一串恒定速率的区间", 于是 ISR 退化成"取下一个数、写进寄存器"。
 * 代价是 1kHz 任务要一直供段 (每秒约 100 段)。
 */

#include "include.h"

/* ══════════════════════════════════════════════════════════════════
 *  引脚映射
 * ══════════════════════════════════════════════════════════════════ */

/* ⚠ STEP 引脚在全仓库里**没有任何具名宏** —— 它们只在 Core/Src/tim.c 的
 *   HAL_TIM_MspPostInit() 里以字面量出现 (TIM1_CH1→PA8, TIM8_CH2→PC7,
 *   TIM2_CH3→PB10, TIM3_CH3→PB0, TIM5_CH4→PA3, TIM4_CH2→PB7)。
 *   所以这里必须从 include.c 的映射表推导, 不能自己再写一份 ——
 *   两份引脚定义迟早会不一致, 而那种 bug 的表现是"某个轴不动",
 *   排查起来毫无线索。 */

/* 端口序号: 0=A, 1=B, 2=C。为了在 ISR 里能用小数组索引而不用比较链。 */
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

/* ══════════════════════════════════════════════════════════════════
 *  段环形缓冲 (单生产者: 1kHz 任务 / 单消费者: ISR)
 *
 *  8 位下标 + 2 的幂长度 → 下标回绕靠 & 掩码, 天然原子。
 *  规则: 生产者在写下标之前先写数据, 消费者在读下标之后再读数据。
 *  这是无锁 SPSC 队列的标准写法, 不需要关中断。
 * ══════════════════════════════════════════════════════════════════ */

typedef struct
{
    uint16_t arr;          /* 本段的定时器 ARR */
    uint8_t  new_block;    /* 1 = 本段是新块的第一个段 */
    uint8_t  rsv;
    uint32_t events;       /* 本段包含多少个事件 */

    /* 本块一共多少事件 —— **只在 new_block 段上有意义**。
     *
     * 为什么不放在模块级的单独变量里: ISR 需要在"开始执行这一块"的
     * 那一刻知道总事件数, 而那一刻正好就是它取到 new_block 段的时刻。
     * 把数据挂在触发它的那个段上, 就不需要任务侧另外维护一份"当前
     * 执行块的 N"、也就不存在两份状态不同步的可能。 */
    uint32_t block_events;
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

/* ══════════════════════════════════════════════════════════════════
 *  DDA 描述符 FIFO (单生产者: 任务 / 单消费者: ISR)
 *
 *  为什么需要一个 FIFO, 而不是"任务直接写 ISR 正在用的那组变量":
 *   因为要**跨块预取** —— 任务会把下一个块的段提前塞进环形缓冲,
 *   以消除块交界处的停顿。所以它必须在 ISR 还在跑上一块的时候,
 *   就把下一块的 DDA 参数准备好并且不打架。
 *   双缓冲也能做, 但队列更直白, 而且块数可以多于两个。
 * ══════════════════════════════════════════════════════════════════ */

typedef struct
{
    uint32_t steps[MOTOR_COUNT];    /* |steps[i]|, Bresenham 的步进量 */
    int8_t   sign [MOTOR_COUNT];    /* +1 / −1, 逻辑位置累加用 */
    uint32_t N;                     /* step_event_count */

    /* ── DIR 引脚的端口掩码 ──
     *
     * ⚠ DIR 必须和 DDA 在**同一时刻**切换, 这一点很容易漏掉:
     *   任务会跨块预取 —— 上一块还在跑的时候, 下一块的段就已经排进
     *   队列了。如果任务在预取时就写 DIR, 方向会在上一块**运动途中**
     *   翻转, 那一块的剩余脉冲全部走反 → 静默丢步, 位置寄存器当场
     *   就对不上, 而且没有任何报错。
     *
     *   所以 DIR 不能在任务侧写。放进描述符, 由 ISR 在读到 new_block
     *   段的那一刻用寄存器直写 (6 次存储, 约 12 周期, 每块一次)。
     *
     * 按端口预先算好掩码, 是为了 ISR 里能直接用 BSRR/BRR 而不是
     * 调 6 次 HAL_GPIO_WritePin。 */
    uint32_t dir_set[3];            /* 该拉高的 DIR 位 */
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

/* 急停锁死标志。见 StepGen_EmergencyStop()。
 * 只要置上, StepGen_Task_1kHz() 就永久不再启动定时器, 直到下一次
 * StepGen_Acquire() 显式解锁。存在的理由: 急停是从中断上下文调用的,
 * 它可能打断正在执行的 1kHz 任务, 而那个任务手里还攥着半批算好的段。 */
static volatile uint8_t  s_killed;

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

/**
 * build_pinmap — 从 include.c 的映射表推导"每轴在哪个端口的哪一位"
 *
 * 认不出来的引脚直接置 s_pinmap_ok = 0, 由 StepGen_Acquire() 拒绝接管。
 * 宁可"功能不可用并明确报错", 也不要"接管了一半、有几个轴不动"。
 */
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

/**
 * pins_set_mode — 按映射表把六个 STEP 脚整体设成指定模式
 *
 * 逐端口一次 HAL_GPIO_Init, 引脚掩码由表算出 —— 不在任何地方重复
 * 写引脚字面量。多写一份的代价是"改硬件时只改了一处", 而那种 bug
 * 的表现是某个轴不动, 且没有任何线索指向引脚表。
 */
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

/* STEP 引脚还原为定时器复用推挽 (旧引擎用)
 *
 * ⚠ 必须复刻 tim.c 里 HAL_TIM_MspPostInit() 做的事, 其中**包括
 *   TIM2 的部分重映射** —— 轴 3 的 STEP 在 PB10 上, 而 PB10 复位后
 *   并不是 TIM2_CH3, 靠 __HAL_AFIO_REMAP_TIM2_PARTIAL_2() 才接过去。
 *   漏掉这一句的表现是"切回旧引擎之后轴 3 再也不动了", 而轴 3 的
 *   定时器、通道、NVIC 全都是好的 —— 排查会从完全错误的方向开始。 */
static void pins_to_af(void)
{
    __HAL_AFIO_REMAP_TIM2_PARTIAL_2();
    pins_set_mode(GPIO_MODE_AF_PP);
}

/**
 * 把六个 STEP 脚全部拉低。
 * 停机时必须做 —— 否则最后一个脉冲可能停在高电平, 而 TMC2209 认的是
 * 上升沿, 那个高电平会在下次启动时白送一个脉冲。
 */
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

    /* ── ARPE = 1 (自动重装预装载) ──
     * 意义: 写 ARR 先进影子寄存器, 到下一个更新事件才生效。
     *
     * 代价是"新速率比预期晚一个事件生效"。听起来像缺陷, 但反过来
     * (关闭预装载、直接写活动寄存器) 有一个更糟的坑: 计数器此刻可能
     * 已经越过了新写入的 ARR 值, 那一次更新事件就被整个跳过, 要等到
     * 计数器绕完 65536 个计数才再触发一次 —— 在 1MHz 下是 65 ms 的
     * 空档, 表现为"电机突然卡一下"。
     *
     * 一个事件的速率滞后 vs 65ms 的随机空档, 选前者。 */
    s_tim.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;

    HAL_TIM_Base_Init(&s_tim);

    /* HAL_TIM_Base_MspInit 在本工程里没有用户实现 (走 HAL 的空弱函数),
     * 所以时钟和 NVIC 必须在这里自己配。
     *
     * 优先级 0: 与六个轴定时器相同。它们不会同时运行 (块引擎接管时
     * 旧引擎已停), 所以同优先级不构成"谁压谁"的问题; 取 0 是为了
     * 保证脉冲中断不被调度器或串口打断。 */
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
        /* ── 已经接管: 幂等返回, 但必须顺带解锁急停 ──
         * 急停(掉电 / 链路看门狗)不会解除接管 —— 引脚还在 GPIO 模式,
         * s_acquired 仍是 1。所以急停之后再发一条轨迹, 走的就是这个
         * 分支。如果这里不解锁 s_killed, StepGen_Task_1kHz() 会一直
         * 早退: 块入队了、0x30 回了 accepted=01, 但电机一步不动 ——
         * 一个"回成功但没动"的静默失败, 比直接报错难查得多。
         *
         * 引脚模式不用重设: 急停只停脉冲, 没动过引脚模式。 */
        s_killed = 0;
        return true;
    }

    if (!s_pinmap_ok)
        return false;                   /* 映射表里有认不出的端口 */

    /* ── 为什么必须等所有运动停下来 ──
     * 切换引脚模式会让正在输出的脉冲凭空消失, 而控制器并不知道。
     * 那是一次静默丢步 —— 位置寄存器和实际位置从此对不上, 而且
     * 没有任何可观测的迹象。 */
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

/**
 * vsq_at — 本块第 pos 个事件处的速度²
 *
 * 梯形三段的 vsq 都是 pos 的**一次函数**, 所以用线性插值就够了,
 * 不需要任何三角函数或开方。
 */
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

/**
 * load_block — 为一个块算出梯形参数
 *
 * DDA 参数不在这里推 —— 那需要访问 planner 队列里的块, 由调用方
 * 在拿到块指针时一并处理。
 */
static void load_block(const MotionBlock *b)
{
    s_N = b->step_event_count;

    /* ── 峰速: v_p² = (v_e² + v_x² + 2·a·L)/2 ──
     * 推导: 加速段走 d1 (v_p²−v_e² = 2a·d1), 减速段走 d2
     * (v_p²−v_x² = 2a·d2), d1+d2 = L。两式相加消掉 d1/d2 即得。
     *
     * 结果的物理含义: 在"刚好不用匀速段"的临界点上, 峰值速度是多少。
     * 如果它超过了名义速度, 说明加速能力还有富余 → 中间会有一段匀速。 */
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

        /* ── 同时写 legacy 的 mode 字段, 这不是多余的 ──
         * Motor_AnyRunning() 的判据是 "en == ENABLE && mode != STOP_mode",
         * 而链路看门狗(Loop_1000Hz → LinkWatchdog_Tick)靠它决定"是否
         * 需要保护"。块引擎跑的时候若 mode 还是 STOP_mode, 看门狗会认为
         * 机器空闲, TCP 断线时**不会停机** —— 轨迹会一路跑到底。
         *
         * Constant_step 是个"有完成概念"的模式, 用它表示"本轴由块引擎
         * 驱动且正在动"语义上是对的。真正决定脉冲的是 s_dda_* 数组,
         * 这个字段只被"是否在动"的判断读取, 不会被旧 ISR 拿去跑 ——
         * 旧 ISR 只处理 motor_tim[] 里的六个定时器, 不含 TIM6。 */
        Motor[i + 1].mode = Constant_step;
        HAL_GPIO_WritePin(en_ports[i + 1], en_pins[i + 1], GPIO_PIN_SET);
    }
}

/**
 * build_dda_desc — 把一个块编译成 ISR 能直接用的形式
 *
 * 方向极性 (这是一个**没有客观对错、只有约定**的选择):
 *     步数为正 → DIR 引脚拉低
 *     步数为负 → DIR 引脚拉高
 *
 * 哪边是"正"取决于电机接线和丝杠旋向, 固件不可能知道。如果某个轴
 * 整体走反了, 改这一处 (或者把该轴电机的任一根线圈对调) —— 不要靠
 * 在 steps[] 里统一加负号来绕过, 那会让所有轨迹定义都跟着反。
 */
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

/**
 * produce — 尽力往环形缓冲里塞段, 塞满或塞完为止
 *
 * 会依次处理多个块: 当前块产出完毕且缓冲还有空间时, 立刻开始产下一个块。
 * **这一步是前瞻真正生效的关键** —— 如果等到块执行完再准备下一块,
 * 每个交界处都会停一拍 (最多 1ms), 前瞻省下来的时间会全部还回去。
 */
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

        /* ── 切一段 ──
         * 段长按**时长**定, 不按速度变化百分比定。
         * 原因见 step_gen.h 里 SEG_MAX_DUR_US 的说明: 百分比准则在
         * 从静止起步时会退化成"一个事件一段", 段表瞬间耗尽。 */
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

        /* ── 发布屏障 ──
         * 这是一个"先写数据、后推进下标"的单生产者队列: ISR 看到
         * tail 前移, 就认为 sg 指向的那一段已经写好了。
         *
         * 但 sg->arr / events / new_block / block_events **都不是
         * volatile**, 而 s_ring_tail 是 —— C 标准只保证 volatile 访问
         * 之间不乱序, 不保证非 volatile 的写不会被编译器下沉到
         * volatile 写之后。一旦下沉, ISR 就会读到上一段的旧值:
         * 段长错一拍、arr 错一拍, 表现为偶发的丢步, 且无法复现。
         *
         * __DMB() 一条指令 (~2 周期), 每段只执行一次 (约 100 次/秒),
         * 代价可以忽略。不要因为它"看起来不会出问题"而删掉。 */
        __DMB();
        s_ring_tail = (uint8_t)((s_ring_tail + 1u) & (SEG_RING_SIZE - 1u));

        /* ── 队首块的第一个段已经进缓冲 → 它"开始执行"了 ──
         * 从这一刻起它的入口速度不可能再改 (ARR 已经排进队列), 必须
         * 告诉前瞻器, 否则下一次 Planner_Push 触发的重算会按"还没开始"
         * 去改它, 而改出来的值不会影响任何已经排队的段 —— 前瞻算出来
         * 的速度和实际执行的速度从此对不上。 */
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
            /* ── 段缓冲欠载 ──
             * 1kHz 任务没供上段。这里选择**停脉冲**, 而不是"沿用上一段的
             * 速率继续跑": 后者位置是对的但速度是错的, 而且没有任何
             * 外部迹象 —— 机器看起来在正常运行, 实际上速度曲线已经完全
             * 失控。停下来至少是可见的。 */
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

                /* ── 方向切换 ──
                 * 必须在这里、而不是任务侧 —— 理由见 DdaDesc 的说明。
                 * 顺序也重要: 先写 DIR, 后出脉冲。本拍的脉冲在下面几步
                 * 之后才发, 所以 DIR 已经稳定。 */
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

    /* ── 2. Bresenham 判决 ──
     * 每轴: counter += |steps|; 若 > 0 则本拍走一步, 并减掉 N。
     * 不变式与正确性证明见 step_gen.h。
     *
     * N == 0 只可能出现在"定时器在跑但一个块都没装载"的状态, 正常
     * 流程到不了这里 (启动前必然先有 new_block 段)。挡一下是因为
     * 那种状态下 c 会一直大于 0, 每拍都出脉冲 —— 飞车。 */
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

    /* ── 4. 保证最小脉宽 ──
     * 上升沿之后必须保持足够长的高电平, 否则驱动器可能识别不到。
     * 放在这里而不是"入口置高、出口拉低", 是因为这样上升沿的位置
     * 是确定且靠前的 —— 六轴都在同一次中断里出脉冲, 相互之间零偏差,
     * 这正是 Bresenham 相对六个独立定时器的根本优势。 */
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
        /* ── 本块跑完 ──
         *
         * 这里**只在缓冲空了才停机**, 这是跨块预取能不能生效的分水岭:
         * 任务通常已经把下一块的段提前塞进来了, 此时若停机再启动,
         * 交界处就会多出一个 1kHz 量级的空档 —— 前瞻辛辛苦苦算出来的
         * 入口速度全部作废, 每个拐角都变成一次完整的启停。
         *
         * 缓冲非空时什么都不做: 下一拍换段逻辑会取到下一块的第一个段
         * (new_block = 1), 在那里切换 DDA 并续上事件计数。
         *
         * ⚠ 只有当下一段确实是 new_block 段时这个假设才成立。它成立
         *   是因为任务**永远从 pos == 0 开始产一个块**, 而这一个块一旦
         *   开始产就会一直产到把 new_block 段推进缓冲 —— 中间不会因为
         *   任何原因跳过。 */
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

/**
 * TIM6_IRQHandler — 覆盖启动文件里的弱别名
 *
 * ⚠ 为什么写在这里而不是 Core/Src/stm32f1xx_it.c:
 *   那个文件是 CubeMX 生成的。TIM6 不在 CubeMX 的配置里 (它是本模块
 *   自己初始化的), 所以 CubeMX 重新生成时不会保留这里的函数, 会直接
 *   把它删掉 —— 表现是"重新生成一次代码, 机器就不动了"。
 *   放在本文件里, 它与初始化代码同生共死。
 *
 * 走 HAL_TIM_IRQHandler 而不是直接读 SR/清标志: 这样能复用 HAL 的
 * 标志处理, 并且自动落到已经分流好的 HAL_TIM_PeriodElapsedCallback。
 * 代价是几十个周期的 HAL 开销 —— 对 40kHz 是本可观的占比, 但换来的是
 * 与旧引擎完全一致的调用路径, 第一条版本不值得为这点开销分叉。
 */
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

    /* ── 被急停锁死 ──
     * 见 StepGen_EmergencyStop()。这个检查必须在**最前面**, 因为
     * 急停是从中断上下文调用的, 它可能在本函数执行到一半时插进来 ——
     * 那时 produce() 已经按旧状态算好了一批段, 会在急停之后继续往
     * 环形缓冲里写。缓冲里有段、且定时器已停, 下面的启动逻辑就会
     * 把 TIM6 重新打开 —— 等于急停之后又自己跑起来了。
     * 锁死标志把这个窗口封死: 只要置上, 本函数永不再启动定时器。 */
    if (s_killed)
        return;

    /* ── 欠载是致命故障, 只能整体中止 ──
     * 一旦 ISR 因为缺段而停脉冲, 环形缓冲里剩下的段就**不再可信**:
     * 它们属于"已经停止的那一块", 但会被当成下一块的段消费掉。
     * 与其想办法挽救, 不如整体清空并明确报出来。 */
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
    /* ── 没接管过就什么都没发生过 ──
     * 必须挡在最前面: 未接管时 s_tim.Instance 还是 NULL (timer_init
     * 根本没跑过), 而 HAL_TIM_Base_Stop_IT 会直接解引用它 →
     * HardFault。0x30 的"轨迹号 0 = 中止"分支是无条件调用本函数的,
     * 于是"从没接管过、直接发中止"就是一个必然触发的崩溃路径。 */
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

/* ══════════════════════════════════════════════════════════════════
 *  StepGen_EmergencyStop — 中断上下文安全的急停
 *
 *  与 StepGen_Abort() 的唯一区别: 本函数会**锁死**引擎, 直到下一次
 *  StepGen_Acquire() 才解锁。Abort 是"这一条轨迹不跑了", 本函数是
 *  "现在立刻停, 不许自己恢复"。
 *
 *  ── 为什么需要一个单独的入口 ──
 *  Motor_EmergencyStop() 是 PVD 掉电保护和链路看门狗共用的停机函数,
 * 两者都是**外部异常**, 语义都是"停止一切"。但它内部只遍历 motor_tim[]
 * 那六个轴定时器, 而块引擎用的是 TIM6 —— 不在这张表里。于是:
 *    - 掉电时: 块引擎会继续出脉冲, 一直到单片机真的断电为止
 *    - TCP 断线时: 轨迹会一路跑到底, 正是链路看门狗存在的意义所在
 *  两者都是"保护没生效", 而且从外部完全看不出来 (看门狗的标志位
 *  置上了, 机器却还在动)。
 *
 *  ── 为什么必须锁死, 不能只 Abort ──
 *  两个调用者都在中断上下文: PVD 是 PWR 中断, 看门狗虽然在 1kHz 任务
 *  里调用, 但**任务是可能被中断打断的**。如果 StepGen_Abort() 恰好
 *  打断了一个正在执行 produce() 的任务, 那个任务手里的局部状态已经
 *  无效了, 但它会继续往下写段、写缓冲。缓冲非空 + 定时器已停, 下一次
 *  任务运行就会把定时器重新打开 —— 急停之后自己又跑起来了。
 *  锁死标志把这个窗口封死。
 *
 *  ── 为什么本函数可以放在中断里 ──
 *  全程只有寄存器写和计数器清零: HAL_TIM_Base_Stop_IT 改 DIER/NVIC,
 *  StepGen_Abort 里的其余部分是对 SRAM 的赋值。没有循环等待、没有
 *  串口、没有 HAL_Delay。掉电后可用时间取决于母线电容, 这里不能有
 *  任何阻塞操作。
 * ══════════════════════════════════════════════════════════════════ */

void StepGen_EmergencyStop(void)
{
    /* 先置锁死, 再 Abort —— 顺序不能反。反过来的话, 两者之间那一瞬间
     * 若 1kHz 任务正好跑完 produce(), 它会把定时器重新启动。 */
    s_killed = 1;
    StepGen_Abort();
}
