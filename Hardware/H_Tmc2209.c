/**
 * @file    H_Tmc2209.c
 * @brief   步进电机控制 (TMC2209)
 *
 * Constant_speed=1, Constant_step=2, STOP_mode=3, SCurve_step=4
 */

#include "include.h"


/* ══════════════════════════════════════════════════════════════════
 *  内部工具
 * ══════════════════════════════════════════════════════════════════ */

/* arr = TIMER_CLK_HZ / hz - 1。hz==0 或过小则钳位。 */
static uint16_t arr_from_hz(uint16_t hz)

{
    uint32_t arr;

    if (hz == 0)
        return 0xFFFFu;

    arr = (uint32_t)TIMER_CLK_HZ / (uint32_t)hz;
    if (arr > 0u)
        arr -= 1u;
    if (arr > 0xFFFFu)
        arr = 0xFFFFu;
    if (arr < 2u)               /* 占空比取 arr/2, 必须 ≥ 1 个计数 */
        arr = 2u;

    return (uint16_t)arr;
}

/* ══════════════════════════════════════════════════════════════════
 *  全局变量
 * ══════════════════════════════════════════════════════════════════ */

MotorStruct Motor[MOTOR_COUNT + 1] = {0};  /* [0] 占位 */

/* ══════════════════════════════════════════════════════════════════
 *  stepper_init — 梯形加减速初始化 (兼容旧接口)
 * ══════════════════════════════════════════════════════════════════ */

void stepper_init(MotorStruct *motor, uint16_t v_start, uint16_t v_max,
                  uint16_t acc, uint16_t steps)
{
    motor->velocity.v_start     = v_start;
    motor->velocity.v_max       = v_max;
    motor->velocity.acc         = acc;
    motor->velocity.total_steps = motor->target_step = steps;
    motor->steps                = calc_trapezoid_profile(motor->velocity);
    motor->current_step         = 0;
    motor->profile_type         = PROFILE_TRAPEZOID;
}

/* ══════════════════════════════════════════════════════════════════
 *  scurve_stepper_init — S 曲线初始化
 * ══════════════════════════════════════════════════════════════════ */

static void scurve_stepper_init(MotorStruct *motor, uint16_t v_start,
                                uint16_t v_max, uint16_t v_end,
                                uint16_t a_max, uint16_t j_max,
                                uint16_t steps)
{
    motor->scurve_cfg.v_start     = v_start;
    motor->scurve_cfg.v_max       = v_max;
    motor->scurve_cfg.v_end       = v_end;
    motor->scurve_cfg.a_max       = a_max;
    motor->scurve_cfg.j_max       = j_max;
    motor->scurve_cfg.total_steps = steps;

    motor->target_step = steps;
    motor->current_step = 0;
    motor->profile_type = PROFILE_SCURVE;

    if (!calc_scurve_profile(&motor->scurve_cfg, &motor->scurve_plan))
    {
        /* S 曲线规划失败 → 降级为梯形 */
        stepper_init(motor, v_start, v_max, a_max, steps);
        return;
    }

    scurve_state_init(&motor->scurve_plan, &motor->scurve_state);
    motor->hz = motor->scurve_state.current_hz;
}

void Motor_Set(uint8_t num, uint8_t mode, GPIO_PinState dir, uint16_t hz,
               uint16_t vstart, uint16_t vmax, uint16_t vacc)
{
    if (num == 0 || num > MOTOR_COUNT)
        return;

    Motor[num].en = ENABLE;

    switch (mode)
    {
    case Constant_speed:
        Motor[num].mode = Constant_speed;
        Motor[num].hz   = hz;
        break;

    case Constant_step:
        Motor[num].mode = Constant_step;
        stepper_init(&Motor[num], vstart, vmax, vacc, hz);
        Motor[num].hz = get_step_speed(Motor[num].current_step,
                                       Motor[num].steps,
                                       Motor[num].velocity);
        break;

    case SCurve_step:
        /* S 曲线模式: vacc = jerk (加加速度), 减速度使用 acc=2400 默认 */
        Motor[num].mode = SCurve_step;
        if (vacc < 100) vacc = 500;  /* jerk 下限保护 */
        scurve_stepper_init(&Motor[num], vstart, vmax, 0,  /* v_end=0 */
                            2400,        /* a_max 暂用固定值 */
                            vacc,        /* j_max = vacc 参数复用 */
                            hz);         /* hz = 步数 */
        break;

    case STOP_mode:
        Motor[num].mode = STOP_mode;
        Motor[num].en   = 0;
        Motor[num].hz   = 0;
        HAL_TIM_Base_Stop_IT(motor_tim[num]);
        HAL_TIM_PWM_Stop(motor_tim[num], motor_channel[num]);
        return;

    default:
        break;
    }

    if (Motor[num].hz == 0)   /* hz=0 若不拦，ARR 截断后会变成约 59Hz */
    {
        Motor[num].mode = STOP_mode;
        Motor[num].en   = 0;
        HAL_TIM_Base_Stop_IT(motor_tim[num]);
        HAL_TIM_PWM_Stop(motor_tim[num], motor_channel[num]);
        return;
    }

    Motor[num].dir = dir;
    Motor[num].arr = arr_from_hz(Motor[num].hz);

    Motor_SetSpeed(num);
}

void Motor_SetSpeed(uint8_t num)
{
    if (num == 0 || num > MOTOR_COUNT)
        return;

    /* 使能和方向 */
    HAL_GPIO_WritePin(en_ports[num], en_pins[num],
                      (Motor[num].en == ENABLE) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(dir_port[num], dir_pins[num], Motor[num].dir);

    /* STEP 边沿触发，占空比固定 50%。 */
    __HAL_TIM_SET_AUTORELOAD(motor_tim[num], Motor[num].arr);
    __HAL_TIM_SET_COMPARE(motor_tim[num], motor_channel[num],
                          (uint16_t)(Motor[num].arr / 2u));
    __HAL_TIM_SET_COUNTER(motor_tim[num], 0);

    /* 启动 PWM 和中断 */
    HAL_TIM_PWM_Start(motor_tim[num], motor_channel[num]);
    HAL_TIM_Base_Start_IT(motor_tim[num]);
}

/* ══════════════════════════════════════════════════════════════════
 *  Motor_GetStep — 获取电机当前步数
 * ══════════════════════════════════════════════════════════════════ */

uint16_t Motor_GetStep(uint8_t num)
{
    switch (num)
    {
    case 1:  return Motor[1].current_step;
    case 2:  return Motor[2].current_step;
    case 3:  return Motor[3].current_step;
    case 4:  return Motor[4].current_step;
    case 5:  return Motor[5].current_step;
    case 6:  return Motor[6].current_step;
    default: return 0;
    }
}

/* ══════════════════════════════════════════════════════════════════
 *  Motor_StopPulse — 只停脉冲, 不动 mode/en/abs_pos
 * ══════════════════════════════════════════════════════════════════ */

void Motor_StopPulse(uint8_t num)
{
    if (num == 0 || num > MOTOR_COUNT)
        return;

    HAL_TIM_Base_Stop_IT(motor_tim[num]);
    HAL_TIM_PWM_Stop(motor_tim[num], motor_channel[num]);
}

void Motor_Disable(uint8_t num)
{
    if (num == 0 || num > MOTOR_COUNT)
        return;

    Motor_StopPulse(num);

    Motor[num].mode = STOP_mode;
    Motor[num].en   = 0;
    Motor[num].hz   = 0;

    /* 与 Motor_SetSpeed() 的约定一致: ENABLE → SET, 关闭 → RESET */
    HAL_GPIO_WritePin(en_ports[num], en_pins[num], GPIO_PIN_RESET);
}

/* ══════════════════════════════════════════════════════════════════
 *  运动完成事件
 * ══════════════════════════════════════════════════════════════════ */

static volatile uint8_t s_motor_done[MOTOR_COUNT + 1] = {0};

bool Motor_TakeDoneFlag(uint8_t num)
{
    if (num == 0 || num > MOTOR_COUNT)
        return false;

    bool f = (s_motor_done[num] != 0);
    s_motor_done[num] = 0;
    return f;
}

void Motor_ClearDoneFlag(uint8_t num)
{
    if (num == 0 || num > MOTOR_COUNT)
        return;

    s_motor_done[num] = 0;
}

bool Motor_AnyRunning(void)
{
    for (uint8_t i = 1; i <= MOTOR_COUNT; i++)
    {
        if (Motor[i].en == ENABLE && Motor[i].mode != STOP_mode)
            return true;
    }
    return false;
}

void Motor_EmergencyStop(void)
{
    StepGen_EmergencyStop();  /* TIM6 不在 motor_tim[] 里 */

    for (uint8_t i = 1; i <= MOTOR_COUNT; i++)
    {
        /* 1. 先切断脉冲输出，避免电源跌落期间电机继续走步 */
        HAL_TIM_Base_Stop_IT(motor_tim[i]);
        HAL_TIM_PWM_Stop(motor_tim[i], motor_channel[i]);

        /* 2. 复位软件运行状态 */
        Motor[i].mode = STOP_mode;
        Motor[i].en   = 0;
        Motor[i].hz   = 0;

        /* 3. 关闭驱动器使能 */
        HAL_GPIO_WritePin(en_ports[i], en_pins[i], GPIO_PIN_RESET);
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    uint32_t prof_t0 = DWT_Profiler_Enter();

    if (StepGen_OwnsTimer(htim))
    {
        StepGen_IsrTick();
        DWT_Profiler_Exit(prof_t0);
        return;
    }

    for (int i = 1; i <= MOTOR_COUNT; i++)
    {
        if (htim != motor_tim[i]) continue;

        if (Homing_IsrTick(i))   /* 必须在恒速早退之前 */
            break;

        /* ── 恒速模式: 无需处理 ── */
        if (Motor[i].mode == Constant_speed)
            break;

        /* ── 停止模式: 安全关闭 ── */
        if (Motor[i].mode == STOP_mode)
        {
            HAL_TIM_Base_Stop_IT(motor_tim[i]);
            HAL_TIM_PWM_Stop(motor_tim[i], motor_channel[i]);
            break;
        }

        /* ── 检查是否已到目标 ── */
        if (Motor[i].current_step >= Motor[i].target_step)
        {
            Motor[i].current_step = 0;
            Motor[i].target_step  = 0;
            HAL_TIM_Base_Stop_IT(motor_tim[i]);
            HAL_TIM_PWM_Stop(motor_tim[i], motor_channel[i]);
            s_motor_done[i] = 1;      /* 通知回零状态机: 本段走完 */
            break;
        }

        /* ── 递增步数 ── */
        Motor[i].current_step++;

        /* ── 根据曲线类型计算下一步速度 ── */
        uint16_t next_hz;

        if (Motor[i].profile_type == PROFILE_SCURVE
            && Motor[i].mode == SCurve_step)
        {
            /* ★ S 曲线: 纯定点运算, ISR 安全 ★ */
            next_hz = scurve_step_update(&Motor[i].scurve_plan,
                                         &Motor[i].scurve_state);

            if (Motor[i].scurve_state.finished)
            {
                /* S 曲线运动完成 */
                Motor[i].current_step = 0;
                Motor[i].target_step  = 0;
                HAL_TIM_Base_Stop_IT(motor_tim[i]);
                HAL_TIM_PWM_Stop(motor_tim[i], motor_channel[i]);
                s_motor_done[i] = 1;      /* 通知回零状态机: 本段走完 */
                break;
            }
        }
        else
        {
            /* ★ 梯形: 保留原浮点逻辑 (兼容) ★ */
            next_hz = get_step_speed(Motor[i].current_step,
                                     Motor[i].steps,
                                     Motor[i].velocity);
        }

        Motor[i].hz = next_hz;

        /* ── 更新定时器 ──
         * arr_from_hz() 内部已处理 hz 极小时 uint16_t 截断的问题,
         * 无需在此重复钳位。占空比恒 50%, 理由见 Motor_SetSpeed()。 */
        uint16_t arr = arr_from_hz(next_hz);

        __HAL_TIM_SET_AUTORELOAD(motor_tim[i], arr);
        __HAL_TIM_SET_COMPARE(motor_tim[i], motor_channel[i],
                              (uint16_t)(arr / 2u));
        __HAL_TIM_SET_COUNTER(motor_tim[i], 0);

        break;
    }

    /* ── 探针出口 ── */
    DWT_Profiler_Exit(prof_t0);
}
