/**
 * @file    homing.c
 * @brief   回零实现 —— 见 homing.h 的设计说明
 */

#include "include.h"

/* ══════════════════════════════════════════════════════════════════
 *  ★★★  配 置 表  ★★★
 *
 *  这里有**必须按你的机器实际情况修改**的参数。默认值只是"能安全跑起来"
 *  的保守估计, 不是我推荐的工作参数。
 *
 *  改之前先把 homing.h 顶部的状态机图读一遍。
 * ══════════════════════════════════════════════════════════════════ */

typedef struct
{
    uint8_t  input_num;      /* 限位开关接在第几路输入 (1..8)             */
    uint8_t  active_level;   /* 触发时的电平: 1=高有效, 0=低有效          */
    uint8_t  dir_toward;     /* 朝限位运动的方向 (0 或 1)                 */
    uint8_t  pulloff_dir;    /* 脱离方向, 通常与 dir_toward 相反          */
    uint16_t fast_rate;      /* 快速寻位速度 steps/s                      */
    uint16_t slow_rate;      /* 慢速精定位速度 steps/s                    */
    uint16_t backoff_rate;   /* 脱离限位时的速度 steps/s                  */
    uint16_t pulloff_steps;  /* 触发后反向脱离的步数                      */
    uint16_t accel;          /* 梯形加速度 steps/s²                       */
    uint32_t max_steps;      /* 单向最大行程 (安全上限)                   */
    uint32_t timeout_ms;     /* 单状态墙钟兜底超时                        */
} HomingAxisConfig;

/*  ⚠⚠⚠  第一次上机前必须做的三件事  ⚠⚠⚠
 *
 *   1. fast_rate 先保持 200 或更低。回零是唯一会主动撞限位的动作。
 *   2. max_steps 改成**实际行程的 1.2 倍**。现在的 20000 只是个占位数,
 *      它决定了"找不到开关时电机最多走多远"。设大了等于没保护。
 *   3. 手放在急停上, 不装工件、不装刀、空载先跑一遍。
 *
 *  ⚠ 电平极性: 8 路输入在 gpio.c 里都是 GPIO_PULLUP。所以开关闭合
 *    (把引脚拉到 GND) 时读数为 0, 即 **低有效 → active_level = 0**。
 *    若你的限位是常闭 (NC) 接法, 逻辑相反, 要改成 1。
 *    填错极性的后果是: 回零一开始就认为"已经碰到限位", 直接跳到
 *    脱离步骤 —— 不会撞机, 但也不会动到真正的零点。
 *
 *  ⚠ 限位输入号默认按轴号一一对应 (轴 1 → INPUT1 … 轴 6 → INPUT6),
 *    这只是个方便猜的默认值。你的机器上不一定这么接, 必须核对原理图。
 */
static const HomingAxisConfig homing_cfg[MOTOR_COUNT + 1] =
{
    /* [0] 占位, 不使用 */
    { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 },

    /* 轴1 */ { 1, 0, 0, 1, 200, 50, 200, 200,  800, 20000u, 30000u },
    /* 轴2 */ { 2, 0, 0, 1, 200, 50, 200, 200,  800, 20000u, 30000u },
    /* 轴3 */ { 3, 0, 0, 1, 200, 50, 200, 200,  800, 20000u, 30000u },
    /* 轴4 */ { 4, 0, 0, 1, 200, 50, 200, 200,  800, 20000u, 30000u },
    /* 轴5 */ { 5, 0, 0, 1, 200, 50, 200, 200,  800, 20000u, 30000u },
    /* 轴6 */ { 6, 0, 0, 1, 200, 50, 200, 200,  800, 20000u, 30000u },
};

/* ══════════════════════════════════════════════════════════════════
 *  运行时状态
 * ══════════════════════════════════════════════════════════════════ */

HomingRuntime homing_rt[MOTOR_COUNT + 1];

/* 还没轮到启动的轴 (Homing_Start 收到多轴掩码时用来排队) */
static uint8_t s_pending_mask;

/* ══════════════════════════════════════════════════════════════════
 *  内部: 限位读取
 * ══════════════════════════════════════════════════════════════════ */

/**
 * Homing_LimitTriggered — 该轴的限位开关是否处于触发态
 *
 * 直接读 IDR 而不是调 HAL_GPIO_ReadPin(): 前者省掉一次函数调用。
 * HAL 的实现本来就是 `(port->IDR & pin) != 0`, 语义完全一致。
 * 这个函数会在 ISR 的每个脉冲上被调用, 省下的调用开销是实打实的。
 */
static bool Homing_LimitTriggered(uint8_t axis)
{
    uint8_t  idx = homing_cfg[axis].input_num;
    uint32_t idr;
    uint8_t  lvl;

    if (idx < 1u || idx > 8u)
        return false;                 /* 配置非法, 当作未触发 */

    idr = (uint32_t)input_ports[idx]->IDR;
    lvl = ((idr & input_pins[idx]) != 0u) ? 1u : 0u;

    return (lvl == homing_cfg[axis].active_level);
}

/* ══════════════════════════════════════════════════════════════════
 *  内部: 状态迁移
 * ══════════════════════════════════════════════════════════════════ */

static void Homing_Fail(uint8_t axis, uint8_t err)
{
    HomingRuntime *h = &homing_rt[axis];

    /* 出错时停脉冲并关使能。理由是: 电机很可能正顶在硬限位上, 持续
     * 通电流只会发热甚至损坏, 而停机观察是此时唯一该做的事。
     *
     * ⚠ 必须用 Motor_Disable() 而不是手写 `Motor[axis].en = 0` ——
     *   后者只改软件状态, **EN 引脚上的电平不会变** (引脚只在
     *   Motor_SetSpeed() 里被写过), 驱动器会继续通电流。
     *
     * ⚠ 如果这条轴是竖直的、靠电机力矩悬停, 关使能会让它掉下来 ——
     *   那种场合请改回 Motor_StopPulse(axis), 并另加机械抱闸。 */
    Motor_Disable(axis);

    h->check_limit = 0;
    h->event       = HOME_EV_NONE;
    h->err         = err;
    h->state       = HOME_ERROR;
}

/* 开始朝限位快速寻位 */
static void Homing_EnterSeekFast(uint8_t axis)
{
    HomingRuntime          *h = &homing_rt[axis];
    const HomingAxisConfig *c = &homing_cfg[axis];

    Motor_StopPulse(axis);
    Motor_ClearDoneFlag(axis);

    h->trav_steps  = 0;
    h->state_ms    = HAL_GetTick();
    h->phase_limit = c->max_steps;
    h->check_limit = 1;                 /* ISR 开始盯限位       */
    h->event       = HOME_EV_NONE;
    h->state       = HOME_SEEK_FAST;

    /* 恒速模式: 一直走, 直到 ISR 判到限位把它停下来。
     * 这正是"唯一会跑到撞为止"的模式, 所以 max_steps 必须在 ISR 里兜底。 */
    Motor_Set(axis, Constant_speed, (GPIO_PinState)c->dir_toward,
              c->fast_rate, 0, 0, 0);
}

/* 撞到限位后反向脱离一段固定距离 */
static void Homing_EnterPulloff(uint8_t axis)
{
    HomingRuntime          *h = &homing_rt[axis];
    const HomingAxisConfig *c = &homing_cfg[axis];

    Motor_StopPulse(axis);
    Motor_ClearDoneFlag(axis);

    h->trav_steps  = 0;
    h->state_ms    = HAL_GetTick();
    /* 脱离段的保护上限: 正常只需 pulloff_steps, 留 2 倍余量 */
    h->phase_limit = (uint32_t)c->pulloff_steps * 2u + 200u;
    h->check_limit = 0;                 /* ⚠ 关键: 脱离过程中开关还压着,
                                         *   不能拿限位当停止条件 */
    h->event       = HOME_EV_NONE;
    h->state       = HOME_PULLOFF;

    /* 定步模式: 走完 pulloff_steps 会自动停, 并置 done 标志 */
    Motor_Set(axis, Constant_step, (GPIO_PinState)c->pulloff_dir,
              c->pulloff_steps, c->slow_rate, c->backoff_rate, c->accel);
}

/* 慢速再找一次, 提高重复定位精度 */
static void Homing_EnterSeekSlow(uint8_t axis)
{
    HomingRuntime          *h = &homing_rt[axis];
    const HomingAxisConfig *c = &homing_cfg[axis];

    Motor_StopPulse(axis);
    Motor_ClearDoneFlag(axis);

    h->trav_steps  = 0;
    h->state_ms    = HAL_GetTick();
    /* 慢速寻位的行程很短 (刚脱离的距离), 用 pulloff 的余量就够 */
    h->phase_limit = (uint32_t)c->pulloff_steps * 2u + 200u;
    h->check_limit = 1;
    h->event       = HOME_EV_NONE;
    h->state       = HOME_SEEK_SLOW;

    Motor_Set(axis, Constant_speed, (GPIO_PinState)c->dir_toward,
              c->slow_rate, 0, 0, 0);
}

static void Homing_EnterSetZero(uint8_t axis)
{
    HomingRuntime *h = &homing_rt[axis];

    Motor_StopPulse(axis);

    h->trav_steps  = 0;
    h->state_ms    = HAL_GetTick();
    h->check_limit = 0;
    h->event       = HOME_EV_NONE;
    h->state       = HOME_SET_ZERO;
}

/* 启动单轴回零 (排队机制已经把掩码拆成了单轴) */
static void Homing_StartOne(uint8_t axis)
{
    HomingRuntime          *h = &homing_rt[axis];
    const HomingAxisConfig *c = &homing_cfg[axis];

    h->err         = HOME_ERR_NONE;
    h->event       = HOME_EV_NONE;
    h->trav_steps  = 0;
    h->state_ms    = HAL_GetTick();
    /* 本状态的超程上限。脱离正常情况下只需要 pulloff_steps 步, 这里给
     * 4 倍 + 400 步的余量 —— 走到这个上限还没脱离, 说明开关根本没松开。 */
    h->phase_limit = (uint32_t)c->pulloff_steps * 4u + 400u;
    h->check_limit = 0;

    if (Homing_LimitTriggered(axis))
    {
        /* 开机时滑台常常正停在限位上 —— 这是正常现象, 不是错误。
         * 先反方向脱离, 让它离开开关, 再开始正式寻位。
         * 若一直脱离不开, ISR 的逐脉冲超程检查会置 HOME_EV_TRAVEL,
         * 状态机在 PRE_PULLOFF 下把它翻译成 HOME_ERR_STUCK ——
         * "恒读触发"通常意味着**开关断线**(输入全上拉)。 */
        h->state = HOME_PRE_PULLOFF;
        Motor_Set(axis, Constant_speed, (GPIO_PinState)c->pulloff_dir,
                  c->backoff_rate, 0, 0, 0);
    }
    else
    {
        Homing_EnterSeekFast(axis);
    }
}

/* 从待办掩码里取下一个轴启动; 没有则什么都不做 */
static void Homing_StartNextPending(void)
{
    for (uint8_t a = 1; a <= MOTOR_COUNT; a++)
    {
        uint8_t bit = (uint8_t)(1u << (a - 1u));
        if (s_pending_mask & bit)
        {
            s_pending_mask &= (uint8_t)~bit;
            Homing_StartOne(a);
            return;
        }
    }
}

/* 某轴走到终态时调用, 推进排队 */
static void Homing_OnAxisFinished(uint8_t axis)
{
    (void)axis;
    Homing_StartNextPending();
}

/* ══════════════════════════════════════════════════════════════════
 *  对外 API
 * ══════════════════════════════════════════════════════════════════ */

void Homing_Init(void)
{
    for (uint8_t a = 0; a <= MOTOR_COUNT; a++)
    {
        homing_rt[a].state       = HOME_IDLE;
        homing_rt[a].err         = HOME_ERR_NONE;
        homing_rt[a].check_limit = 0;
        homing_rt[a].event       = HOME_EV_NONE;
        homing_rt[a].trav_steps  = 0;
        homing_rt[a].state_ms    = 0;
        homing_rt[a].phase_limit = 0;
    }
    s_pending_mask = 0;
}

bool Homing_IsAxisActive(uint8_t axis)
{
    if (axis == 0u || axis > MOTOR_COUNT)
        return false;

    uint8_t s = homing_rt[axis].state;
    return (s != HOME_IDLE && s != HOME_DONE && s != HOME_ERROR);
}

bool Homing_IsBusy(void)
{
    if (s_pending_mask != 0u)
        return true;

    for (uint8_t a = 1; a <= MOTOR_COUNT; a++)
    {
        if (Homing_IsAxisActive(a))
            return true;
    }
    return false;
}

bool Homing_Start(uint8_t axis_mask)
{
    /* ── 掩码合法性 ── */
    if (axis_mask == 0u || (axis_mask & (uint8_t)~0x3Fu) != 0u)
    {
        for (uint8_t a = 1; a <= MOTOR_COUNT; a++)
        {
            if (axis_mask & (uint8_t)(1u << (a - 1u)))
                homing_rt[a].err = HOME_ERR_BAD_AXIS;
        }
        return false;
    }

    /* ── 回零期间拒绝新的回零 ── */
    if (Homing_IsBusy())
    {
        for (uint8_t a = 1; a <= MOTOR_COUNT; a++)
        {
            if (axis_mask & (uint8_t)(1u << (a - 1u)))
                homing_rt[a].err = HOME_ERR_BUSY;
        }
        return false;
    }

    /* ── 逐轴预检: 配置合法 + 轴处于停止态 ──
     * 任何一项不过就整体拒绝, 不做"部分启动"。理由: 部分启动会让上位机
     * 以为自己发的整组回零生效了, 而实际只有一部分轴在动 —— 这种
     * 半执行状态比干脆失败更难排查。 */
    for (uint8_t a = 1; a <= MOTOR_COUNT; a++)
    {
        if (!(axis_mask & (uint8_t)(1u << (a - 1u))))
            continue;

        if (homing_cfg[a].input_num < 1u || homing_cfg[a].input_num > 8u)
        {
            homing_rt[a].err = HOME_ERR_BAD_CONFIG;
            return false;
        }

        if (homing_cfg[a].fast_rate < 16u || homing_cfg[a].slow_rate < 16u)
        {
            /* 见 H_Tmc2209.c 的 arr_from_hz(): 速度低于 16 steps/s 时
             * ARR 会溢出 uint16 被钳位, 实际速度与设定值不符。 */
            homing_rt[a].err = HOME_ERR_BAD_CONFIG;
            return false;
        }

        if (Motor[a].en == ENABLE && Motor[a].mode != STOP_mode)
        {
            homing_rt[a].err = HOME_ERR_BUSY;
            return false;
        }
    }

    /* ── 接受 ── */
    s_pending_mask = axis_mask;

    for (uint8_t a = 1; a <= MOTOR_COUNT; a++)
    {
        if (axis_mask & (uint8_t)(1u << (a - 1u)))
        {
            homing_rt[a].err   = HOME_ERR_NONE;
            homing_rt[a].state = HOME_IDLE;
        }
    }

    Homing_StartNextPending();
    return true;
}

void Homing_Abort(uint8_t axis_mask)
{
    if (axis_mask == 0u)
        axis_mask = 0x3Fu;              /* 空掩码 = 全部中止 */

    s_pending_mask &= (uint8_t)~axis_mask;

    for (uint8_t a = 1; a <= MOTOR_COUNT; a++)
    {
        if (!(axis_mask & (uint8_t)(1u << (a - 1u))))
            continue;

        if (!Homing_IsAxisActive(a))
            continue;

        /* 立即停脉冲并关使能, 不做减速 —— 中止是操作者的主动意图,
         * 越快停越好。见 Homing_Fail() 里关于必须用 Motor_Disable()
         * 而不是手写 en = 0 的说明。 */
        Motor_Disable(a);

        homing_rt[a].check_limit = 0;
        homing_rt[a].event       = HOME_EV_NONE;
        homing_rt[a].state       = HOME_IDLE;
    }

    /* 被中止的轴可能本来是"排着队还没轮到"的那一个, 它一退场, 后面
     * 的轴就没人推进了 —— 所以这里必须补一次推进。
     * 例如一次启动 6 轴, 轴 1 在动、轴 2~6 排队; 此时中止轴 1,
     * 若不补这一句, 轴 2~6 会永远停在 IDLE 且 s_pending_mask 非 0,
     * 导致 Homing_IsBusy() 恒为 true —— 整块板再也接不了回零指令。
     * s_pending_mask 为 0 时本调用是空操作。 */
    Homing_StartNextPending();
}

uint8_t Homing_GetState(uint8_t axis)
{
    if (axis == 0u || axis > MOTOR_COUNT)
        return HOME_IDLE;
    return homing_rt[axis].state;
}

uint8_t Homing_GetError(uint8_t axis)
{
    if (axis == 0u || axis > MOTOR_COUNT)
        return HOME_ERR_BAD_AXIS;
    return homing_rt[axis].err;
}

int32_t Homing_GetAbsPos(uint8_t axis)
{
    if (axis == 0u || axis > MOTOR_COUNT)
        return 0;

    int32_t p;
    __disable_irq();
    p = Motor[axis].abs_pos;
    __enable_irq();
    return p;
}

void Homing_ResetAxis(uint8_t axis)
{
    if (axis == 0u || axis > MOTOR_COUNT)
        return;

    if (Homing_IsAxisActive(axis))
        return;                          /* 正在跑就别动它 */

    homing_rt[axis].state = HOME_IDLE;
    homing_rt[axis].err   = HOME_ERR_NONE;
    homing_rt[axis].event = HOME_EV_NONE;
}

/* ══════════════════════════════════════════════════════════════════
 *  ISR 回调 —— 每个脉冲一次
 * ══════════════════════════════════════════════════════════════════ */

bool Homing_IsrTick(uint8_t axis)
{
    HomingRuntime *h = &homing_rt[axis];

    /* ── 1. 逻辑位置累计 ──
     * 所有模式、所有时刻都要做, 否则 abs_pos 会漏计恒速段的步数,
     * 回零置零之后就再也没法用它了。 */
    Motor[axis].abs_pos += (Motor[axis].dir == GPIO_PIN_SET) ? 1 : -1;

    /* ── 2. 非回零期间没有别的事 ── */
    if (h->state == HOME_IDLE || h->state == HOME_DONE || h->state == HOME_ERROR)
        return false;

    h->trav_steps++;

    /* ── 3. 限位 (只有状态机允许时才检查) ──
     * 脱离段 PULLOFF 期间开关还压着, 那时 check_limit 是 0。 */
    if (h->check_limit && Homing_LimitTriggered(axis))
    {
        h->event = HOME_EV_LIMIT;
        Motor_StopPulse(axis);           /* 保持使能: 停在原地等状态机处理 */
        return true;
    }

    /* ── 4. 超程兜底 ──
     * 这一条是**主保护**, 不是可有可无的。它不依赖调度器、不依赖
     * HAL_GetTick()、不依赖任何任务是否还活着 —— 哪怕主循环整个卡死,
     * 电机也不会无休止地走下去。 */
    if (h->trav_steps > h->phase_limit)
    {
        h->event = HOME_EV_TRAVEL;
        Motor_StopPulse(axis);
        return true;
    }

    return false;
}

/* ══════════════════════════════════════════════════════════════════
 *  1 kHz 状态机
 * ══════════════════════════════════════════════════════════════════ */

void Homing_Task_1kHz(void)
{
    for (uint8_t a = 1; a <= MOTOR_COUNT; a++)
    {
        HomingRuntime          *h = &homing_rt[a];
        const HomingAxisConfig *c = &homing_cfg[a];
        uint32_t                now;

        if (h->state == HOME_IDLE || h->state == HOME_DONE || h->state == HOME_ERROR)
            continue;

        now = HAL_GetTick();

        /* ══ ISR 事件优先于一切 ══ */
        if (h->event != HOME_EV_NONE)
        {
            uint8_t ev = h->event;
            h->event = HOME_EV_NONE;

            if (ev == HOME_EV_TRAVEL)
            {
                /* 超程的**含义**取决于当前在哪一段:
                 *   - PRE_PULLOFF: 开关一直不释放 → 断线/极性接反
                 *   - SEEK_*:      走完 max_steps 还没碰到开关
                 * 分开报码, 学弟照着错误码就能直接定位问题在哪一侧。
                 *
                 * ⚠ 这里必须按状态分派, 不能在 PRE_PULLOFF 分支里再写
                 *   一个独立的步数判据 —— ISR 的检查是**逐脉冲**的, 一定
                 *   比 1 kHz 任务先到, 那样写出来的判据永远不会命中。 */
                uint8_t code = (h->state == HOME_PRE_PULLOFF)
                             ? HOME_ERR_STUCK
                             : HOME_ERR_MAX_STEPS;

                Homing_Fail(a, code);
                Homing_OnAxisFinished(a);
                continue;
            }

            /* ev == HOME_EV_LIMIT —— 撞到限位了, 按当前状态决定下一步 */
            switch (h->state)
            {
            case HOME_SEEK_FAST:
                Homing_EnterPulloff(a);
                break;

            case HOME_SEEK_SLOW:
                Homing_EnterSetZero(a);
                break;

            default:
                /* PRE_PULLOFF 期间不该收到限位事件 (check_limit = 0),
                 * 真收到了说明配置或引脚有问题, 判失败而不是继续猜。 */
                Homing_Fail(a, HOME_ERR_BAD_CONFIG);
                Homing_OnAxisFinished(a);
                break;
            }
            continue;
        }

        /* ══ 墙钟兜底超时 (第二道防线) ══ */
        if ((uint32_t)(now - h->state_ms) > c->timeout_ms)
        {
            Homing_Fail(a, HOME_ERR_TIMEOUT);
            Homing_OnAxisFinished(a);
            continue;
        }

        /* ══ 各状态的非中断推进条件 ══ */
        switch (h->state)
        {
        case HOME_PRE_PULLOFF:
            /* 等开关释放。这里是 1 ms 轮询, 而 backoff_rate 默认 200
             * steps/s, 即每毫秒才 0.2 步 —— 轮询精度绰绰有余。
             *
             * 一直不释放的情况**不在这里判**: 它由 ISR 的逐脉冲超程
             * 检查兜住, 再在上面的 HOME_EV_TRAVEL 分支里报成
             * HOME_ERR_STUCK。那种情形通常是开关断线 (输入全上拉,
             * 断线时恒读高) 或常闭/常开接法接反。 */
            if (!Homing_LimitTriggered(a))
            {
                Homing_EnterSeekFast(a);
            }
            break;

        case HOME_PULLOFF:
            /* 脱离段是定步运动, 走完由 ISR 置 done 标志。
             * 不能用限位判断 —— 这一段开始时开关还压着。 */
            if (Motor_TakeDoneFlag(a))
            {
                Homing_EnterSeekSlow(a);
            }
            break;

        case HOME_SET_ZERO:
            /* 到了这一步才真正"置零"。
             * 做成独立的一拍而不是在 EnterSetZero() 里顺手做掉, 是为了
             * 让状态序列可以通过 0x22 观察到 —— 调试时能看清停在了哪一步。 */
            Motor[a].abs_pos = 0;
            Motor[a].mode    = STOP_mode;   /* 轴不再"运动中"         */
            /* 使能保持: 回零后驱动器继续通电流把机构锁在零点。
             * 竖直轴如果不想一直通电, 在这里改成 Motor[a].en = 0 ——
             * 但那样它会在重力下缓慢下滑。 */
            h->state         = HOME_DONE;
            h->check_limit   = 0;
            h->trav_steps    = 0;
            Homing_OnAxisFinished(a);
            break;

        default:
            break;
        }
    }
}
