/**
 * @file    homing.c
 * @brief   回零实现
 */

#include "include.h"


/* 按实际机器修改。输入上拉：开关闭合读 0 → active_level=0。
 * 第一次上机: fast_rate 保持低速，max_steps 设为行程 1.2 倍，手放急停。
 */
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
        h->state = HOME_PRE_PULLOFF;   /* 已压限位则先脱离 */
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
            /* hz < 16 时 ARR 会被钳位。 */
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

        Motor_Disable(a);

        homing_rt[a].check_limit = 0;
        homing_rt[a].event       = HOME_EV_NONE;
        homing_rt[a].state       = HOME_IDLE;
    }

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
            if (!Homing_LimitTriggered(a))
            {
                Homing_EnterSeekFast(a);
            }
            break;

        case HOME_PULLOFF:
            /* 脱离段开始时开关还压着，只能等定步完成。 */
            if (Motor_TakeDoneFlag(a))
            {
                Homing_EnterSeekSlow(a);
            }
            break;

        case HOME_SET_ZERO:
            Motor[a].abs_pos = 0;
            Motor[a].mode    = STOP_mode;   /* 轴不再"运动中"         */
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
