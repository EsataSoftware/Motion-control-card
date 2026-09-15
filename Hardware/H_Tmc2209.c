/**
 * @file    H_Tmc2209.c
 * @brief   步进电机控制 (TMC2209 驱动)
 *
 * 支持三种运动模式:
 *   Constant_speed (1): 恒速
 *   Constant_step  (2): 梯形加减速定步 (兼容旧协议)
 *   SCurve_step    (4): 七段 S 曲线定步 (新协议)
 *   STOP_mode      (3): 停止
 *
 * 特性:
 *   - S 曲线模式采用 Q16.16 定点数, ISR 中零浮点运算
 *   - 梯形模式沿用浮点 sqrtf 路径 (见 trapezoid.h)
 *
 * ⚠ 关于"最高脉冲频率":
 *   本文件早期版本声称"最高 40kHz 6 轴并行脉冲输出"。该数字**未经实测**,
 *   且静态分析表明不可达 —— 六轴各有独立的定时器中断, 且 NVIC 优先级
 *   全部相同 (同为 0), 因此彼此无法抢占, 只能串行执行: 一个轴的 ISR
 *   在跑时, 其他五个轴的脉冲都会被推迟。六轴同时高速运行会互相阻塞。
 *   在拿到实测数据前, 不要在任何文档或答辩材料里引用 40kHz 这个数字。
 */

#include "include.h"

/* ══════════════════════════════════════════════════════════════════
 *  内部工具
 * ══════════════════════════════════════════════════════════════════ */

/**
 * arr_from_hz — 把脉冲频率 (steps/s) 换算成定时器 ARR 值
 *
 *   arr = TIMER_CLK_HZ / hz - 1
 *
 * 推导: 向上计数模式下定时器每 (ARR + 1) 个计数产生一次更新事件, 所以
 *       脉冲周期 = (ARR + 1) / TIMER_CLK_HZ  →  ARR = TIMER_CLK_HZ / f - 1
 *
 * ⚠ 本函数修正了一个 off-by-one: 原实现写的是 `TIMER_CLK_HZ/(hz+1) - 1`,
 *   代回去得到的是 **hz + 1** Hz 而不是 hz Hz。高速时只差 0.1% 看不出来,
 *   低速时很明显 —— 要求 10 steps/s 实际走 11 steps/s, 误差 10%。
 *
 * 两个边界必须处理, 否则会静默算出错误频率:
 *
 *   1. hz == 0  → 除零。调用方应保证 hz ≥ 1, 这里兜底返回最大值(最慢)。
 *   2. hz 很小  → TIMER_CLK_HZ/1 - 1 = 999999, 超过 uint16_t 上限,
 *                 直接转换会截断成 16959 (约 59 Hz)。
 *
 * hz 取 16..65535 时精确; hz ≤ 15 被钳到 ARR = 65535, 即约 15.3 Hz:
 *   hz = 65535 → arr = 14      (最快约 66.7 kHz)
 *   hz = 16    → arr = 62499   (精确 16 Hz)
 *   hz ≤ 15    → arr = 65535   (钳位, 约 15.3 Hz)
 */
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

/* 下标约定为 1..MOTOR_COUNT, 元素 [0] 仅作占位。
 * 因此只需要 MOTOR_COUNT + 1 个元素 —— 早期版本写成 10, 白白多占
 * 3 × 232 字节的 SRAM 且掩盖了越界访问。 */
MotorStruct Motor[MOTOR_COUNT + 1] = {0};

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

/* ══════════════════════════════════════════════════════════════════
 *  Motor_Set — 设置电机运行参数
 *
 *  参数:
 *    num    : 电机编号 (1~6)
 *    mode   : 运动模式 (1=恒速, 2=梯形定步, 3=停止, 4=S曲线定步)
 *    dir    : 方向
 *    hz     : 恒速模式=速度, 定步模式=步数
 *    vstart : 起始速度 (steps/s)
 *    vmax   : 最大速度 (steps/s)
 *    vacc   : 加速度 (steps/s²) / 或 jerk (steps/s³) 取决于模式
 * ══════════════════════════════════════════════════════════════════ */

void Motor_Set(uint8_t num, uint8_t mode, GPIO_PinState dir, uint16_t hz,
               uint16_t vstart, uint16_t vmax, uint16_t vacc)
{
    /* ── 轴号合法性校验 ──
     * num 直接来自串口帧数据 (0x01 / 0x03 指令)，取值 0~255 不受协议约束。
     * 若不校验，下方所有 Motor[num] / motor_tim[num] 访问都会越界：
     *   - Motor[] 只有 10 个元素，num 在 10~245 之间会静默破坏 SRAM 中的其他全局变量
     *   - num 再大则越过 SRAM 末尾 → HardFault
     *   - STOP 分支的 motor_tim[num] 会把任意内存当指针解引用
     * 本校验必须位于函数内所有数组访问之前。 */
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

    /* ── 速度为 0 视为停机 ──
     * 若继续往下走, ARR = TIMER_CLK_HZ/(0+1) - 1 = 999999, 赋给 uint16_t
     * 会截断成 16959 (约 59 Hz) —— 一个和"停止"毫无关系的速度。
     * 协议 `0x01` 恒速模式下主机发 hz=0 是合法输入, 必须在这里拦住。 */
    if (Motor[num].hz == 0)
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

/* ══════════════════════════════════════════════════════════════════
 *  Motor_SetSpeed — 应用速度设置到硬件
 *
 *  设置 EN/DIR 引脚, 更新定时器 ARR 和比较值, 启动 PWM 和中断。
 * ══════════════════════════════════════════════════════════════════ */

void Motor_SetSpeed(uint8_t num)
{
    if (num == 0 || num > MOTOR_COUNT)
        return;

    /* 使能和方向 */
    HAL_GPIO_WritePin(en_ports[num], en_pins[num],
                      (Motor[num].en == ENABLE) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(dir_port[num], dir_pins[num], Motor[num].dir);

    /* ── 脉冲占空比固定 50% (PWM_DUTY_PERCENT) ──
     * STEP 是边沿触发信号, TMC2209 只认上升沿, 占空比本身不影响电机
     * 行为 —— 只要每个周期产生一个上升沿即可。取 50% 是为了让高、低
     * 电平时间都远大于驱动器要求的最小脉宽。
     *
     * 这里写 arr/2 而不是 arr*PWM_DUTY_PERCENT/100: 两者等价 (宏就是 50),
     * 但除法比乘法-除常数快几个周期, 而本文件两处都要在 ISR 热路径上跑。
     *
     * 比较值必须严格小于 ARR, 否则输出恒高、不再有上升沿、电机不动。
     * arr_from_hz() 已保证 ARR ≥ 2, 故 arr/2 ≥ 1 恒成立。 */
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

/* ══════════════════════════════════════════════════════════════════
 *  Motor_Disable — 停止该轴并关闭驱动器使能
 *
 *  ⚠ 存在的理由是修掉一个真 bug: 只写 `Motor[num].en = 0` 是**软件
 *    状态**, EN 引脚上的电平不会因此改变 —— 引脚只在 Motor_SetSpeed()
 *    里被写过。于是"关掉使能"的代码实际什么都没做, 驱动器继续通电流。
 *    本函数把软件状态和引脚电平一起改掉。
 * ══════════════════════════════════════════════════════════════════ */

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

/* ══════════════════════════════════════════════════════════════════
 *  Motor_AnyRunning — 是否有轴仍在运动
 *
 *  "运动"的定义: 该轴已使能, 且模式不是停止。
 *  恒速模式也算 —— 它没有"完成"的概念, 会一直跑到收到停止指令为止,
 *  正是最需要看门狗保护的情形。
 * ══════════════════════════════════════════════════════════════════ */

bool Motor_AnyRunning(void)
{
    for (uint8_t i = 1; i <= MOTOR_COUNT; i++)
    {
        if (Motor[i].en == ENABLE && Motor[i].mode != STOP_mode)
            return true;
    }
    return false;
}

/* ══════════════════════════════════════════════════════════════════
 *  Motor_EmergencyStop — 紧急停机 (中断上下文安全)
 *
 *  用途: 掉电检测 (PVD) 等必须立即停止所有运动的场合。
 *  约束: 不阻塞、不打印、不依赖调度器、不等待任何传输完成。
 *
 *  ⚠ EN / 输出的有效电平取决于板级电路，本函数沿用 Motor_SetSpeed()
 *    的约定 (ENABLE → GPIO_PIN_SET，故关闭 → GPIO_PIN_RESET)。
 *    上机前必须对照原理图确认，不能仅凭本函数推断外部负载状态。
 * ══════════════════════════════════════════════════════════════════ */

void Motor_EmergencyStop(void)
{
    /* ── 先停块引擎 ──
     * ⚠ 这一句必须存在, 而且必须在下面的循环**之前**。
     *   块引擎用的是 TIM6, 不在 motor_tim[] 里, 所以下面那个循环
     *   碰不到它。漏掉这一句的后果:
     *     - PVD 掉电: 块引擎继续出脉冲, 直到单片机真的断电
     *     - 链路看门狗超时: 轨迹一路跑到底 —— 正是看门狗要防的事
     *   两种情况下外部都看不出来: 错误标志置上了, 机器却还在动。
     *
     *   放在前面是因为本函数可能从 PVD 中断调用, 掉电后可用时间
     *   取决于母线电容, 优先停掉"还在产生脉冲"的那个源。 */
    StepGen_EmergencyStop();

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

/* ══════════════════════════════════════════════════════════════════
 *  HAL_TIM_PeriodElapsedCallback — 定时器更新中断回调
 *
 *  ISR 热路径 — 对性能敏感。已优化:
 *   - S 曲线: 纯定点运算 (无 sqrtf, 无浮点)
 *   - 梯形: 保留原浮点路径以兼容 (可配置切换到定点)
 *
 *  ⚠ 每个轴有独立的定时器中断, 且六轴 NVIC 优先级相同 (均为 0),
 *    彼此不能抢占 —— 一个轴的 ISR 执行期间, 其他轴的脉冲会被推迟。
 *    任何在 ISR 里新增的计算都会按轴数放大成抖动。
 * ══════════════════════════════════════════════════════════════════ */

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    /* ── 探针入口 ──
     * 计时从本回调的第一行开始, 到函数返回为止, 不含 HAL 在
     * IRQHandler 里判标志/清标志/查找回调的开销 (那部分另有几十周期)。
     * 所以读数是"回调本体"的耗时, 是整体负载的下界, 不是上界。
     * 详见 dwt_profiler.h。 */
    uint32_t prof_t0 = DWT_Profiler_Enter();

    /* ── 块引擎的单时基 ──
     * 块引擎和旧引擎**共用这一个 HAL 回调** —— HAL 只认定时器实例,
     * 不认谁"拥有"它, 所以必须在这里分流。
     *
     * 放在最前面 (而不是等下面的 for 循环跑完自然落到这里) 是因为两者
     * 的路径完全不同: 旧引擎是"找到自己是哪个轴、处理那个轴", 块引擎
     * 是"一次处理全部六个轴"。混在同一个循环里会让两边都读不懂。
     *
     * StepGen_OwnsTimer() 把"是不是 TIM6"这个知识封在 step_gen.c 里,
     * 本文件不需要认识具体是哪个定时器实例。 */
    if (StepGen_OwnsTimer(htim))
    {
        StepGen_IsrTick();
        DWT_Profiler_Exit(prof_t0);
        return;
    }

    for (int i = 1; i <= MOTOR_COUNT; i++)
    {
        if (htim != motor_tim[i]) continue;

        /* ── 位置累计 + 回零保护 ──
         * ⚠ 必须放在下面 Constant_speed 的早退**之前**。
         *   回零的寻位段用的正是恒速模式, 若放在后面, 恒速轴既不计位置
         *   也不检查限位 —— 而恒速模式恰恰是唯一"会一直跑到撞为止"的
         *   模式, 正是最需要保护的场合。
         *   返回 true 表示回零路径已强制停了脉冲, 本拍不再做任何处理。 */
        if (Homing_IsrTick(i))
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
