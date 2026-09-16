/**
 * @file    control.c
 * @brief   串口指令解析与执行
 *
 * 协议: 0xFF + CMD + DATA... + 0xFE
 * 限制: payload 含 0xFE 会截断帧；所有指令必须带 >=1 字节 DATA。
 *
 * 0x01 电机控制 [Motor][Mode][Dir][Pulse_H][Pulse_L]
 * 0x02 输出     [Bitmask]
 * 0x03 S曲线    [Motor][Mode][Dir][Steps_H][Steps_L][VStart_H][VStart_L][Jerk]
 *               Jerk 仅 1 字节，单位 100
 * 0x10 电机状态 [Motor]  -> AA Motor Mode CurH CurL TgtH TgtL SpdH SpdL Duty 55
 * 0x11 链路状态 [占位]    -> AA 11 LinkErr RejectH RejectL 55
 * 0x12 ISR负载  [Sub]     Sub=0 读取并清峰值, 1=全部复位
 * 0x20 启动回零 [AxisMask]
 * 0x21 中止回零 [AxisMask]  0=全部
 * 0x22 回零状态 [Motor]
 * 0x30 预置轨迹 [Traj]      0=交还旧引擎, 1..N=轨迹号
 * 0x31 块引擎   [Sub]       0=查询, 1=中止并交还
 *
 * 回零或块引擎接管期间，0x01 / 0x03 拒绝。
 */

#include "include.h"


/* 外部全局变量 */
extern MotorStruct Motor[];

/* ══════════════════════════════════════════════════════════════════
 *  统计
 * ══════════════════════════════════════════════════════════════════ */

static uint16_t s_reject_count;

static void Cmd_Reject(void)
{
    if (s_reject_count < 0xFFFFu)
        s_reject_count++;
}

static bool Cmd_RejectIfHoming(void)
{
    if (!Homing_IsBusy())
        return false;

    Cmd_Reject();
    Link_SetError(LINK_ERR_HOMING_BUSY);
    return true;
}

static bool Cmd_RejectIfBlockEngine(void)
{
    if (!StepGen_IsAcquired())
        return false;

    Cmd_Reject();
    Link_SetError(LINK_ERR_HOMING_BUSY);
    return true;
}

typedef struct
{
    int32_t  steps[MOTOR_COUNT];   /* 带符号步数, 下标 0 = 轴 1 */
    uint32_t v_max;                /* steps/s */
    uint32_t accel;                /* steps/s² */
} DemoMove;

typedef struct
{
    const char *name;              /* 仅供读代码的人 */
    uint8_t     first;             /* 在 s_demo_moves 里的起始下标 */
    uint8_t     count;             /* 本轨迹由几个块组成 */
} DemoTraj;

static const DemoMove s_demo_moves[] =
{
    { { 8000, 0, 0, 0, 0, 0 }, 3200u, 2400u },   /* 1. 单轴 */

    { { 6000, 6000, 0, 0, 0, 0 }, 3200u, 2400u },   /* 2. 45度斜线 */

    { {  3000,    0, 0, 0, 0, 0 }, 3200u, 2400u },   /* 3. 正方形 +X */
    { {     0, 3000, 0, 0, 0, 0 }, 3200u, 2400u },   /* 边 2: +Y */
    { { -3000,    0, 0, 0, 0, 0 }, 3200u, 2400u },   /* 边 3: −X */
    { {     0,-3000, 0, 0, 0, 0 }, 3200u, 2400u },   /* 边 4: −Y */

    { {  5000, 0, 0, 0, 0, 0 }, 3200u, 2400u },   /* 4. 往返 */
    { { -5000, 0, 0, 0, 0, 0 }, 3200u, 2400u },
};

static const DemoTraj s_demo_trajs[] =
{
    { "单轴 8000 步",        0, 1 },
    { "45度斜线 6000x6000",  1, 1 },
    { "正方形 3000x4",       2, 4 },
    { "往返 5000",           6, 2 },
};

#define DEMO_TRAJ_COUNT ((uint8_t)(sizeof(s_demo_trajs) / sizeof(s_demo_trajs[0])))

/* ══════════════════════════════════════════════════════════════════
 *  Command_Control — 串口指令分发 (由 Scheduler 1000Hz 调用)
 * ══════════════════════════════════════════════════════════════════ */

void Command_Control(void)
{
    uint8_t cmd;
    uint8_t data[SERIAL_RX_DATA_MAX];   /* 9 字节, 与解析器缓冲等宽 */
    uint8_t n;

    n = Serial3_GetFrame(&cmd, data, SERIAL_RX_DATA_MAX);
    if (n == 0) return;

    switch (cmd)
    {
    /* ── 0x01: 电机控制 (梯形/恒速, 兼容旧协议) ── */
    case 0x01:
        {
            if (n != 5) { Cmd_Reject(); break; }
            if (Cmd_RejectIfHoming()) break;
            if (Cmd_RejectIfBlockEngine()) break;

            uint8_t  motor  = data[0];                        /* 电机编号 1~6   */
            uint8_t  motion = data[1];                        /* 模式 1/2/3      */
            uint8_t  dir    = data[2];                        /* 方向 0/1        */
            uint16_t pulses = ((uint16_t)data[3] << 8) | data[4]; /* 脉冲数/速度 */

            /* 使用默认参数 (可通过 0x03 指令覆盖) */
            uint16_t vstart = 800;
            uint16_t vmax   = 3200;
            uint16_t vacc   = 2400;

            Motor_Set(motor, motion, (GPIO_PinState)dir,
                      pulses, vstart, vmax, vacc);
        }
        break;

    /* ── 0x02: 输出控制 ── */
    case 0x02:
        {
            if (n != 1) { Cmd_Reject(); break; }

            uint8_t output_mask = data[0];

            for (uint8_t i = 1; i <= 8; i++)
            {
                OUTPUT_control(i, (output_mask & (1 << (i - 1)))
                                  ? GPIO_PIN_SET : GPIO_PIN_RESET);
            }
        }
        break;

    /* ── 0x03: S 曲线电机控制 ── */
    case 0x03:
        {
            if (n != 8) { Cmd_Reject(); break; }
            if (Cmd_RejectIfHoming()) break;
            if (Cmd_RejectIfBlockEngine()) break;

            uint8_t  motor  = data[0];
            uint8_t  motion = data[1];                        /* 4=S曲线 或 2=梯形 */
            uint8_t  dir    = data[2];
            uint16_t steps  = ((uint16_t)data[3] << 8) | data[4];
            uint16_t vstart = ((uint16_t)data[5] << 8) | data[6];
            uint16_t jmax   = (uint16_t)data[7] * 100;        /* jerk = data[7] * 100 */

            if (vstart < 100) vstart = 100;
            if (jmax < 100)   jmax   = 500;

            if (motion == SCurve_step)
            {
                /* S 曲线: vmax 从内部默认, acc 固定 2400 */
                Motor_Set(motor, SCurve_step, (GPIO_PinState)dir,
                          steps, vstart, 3200, jmax);
            }
            else
            {
                /* 降级为梯形 */
                Motor_Set(motor, Constant_step, (GPIO_PinState)dir,
                          steps, vstart, 3200, 2400);
            }
        }
        break;

    /* ── 0x10: 读取电机状态 ── */
    case 0x10:
        {
            if (n != 1) { Cmd_Reject(); break; }

            uint8_t motor = data[0];

            if (motor >= 1 && motor <= MOTOR_COUNT)
            {
                uint16_t cur_step, tgt_step, cur_hz;
                __disable_irq();
                cur_step = Motor[motor].current_step;
                tgt_step = Motor[motor].target_step;
                cur_hz   = Motor[motor].hz;
                __enable_irq();

                Serial3_SendByte(0xAA);
                Serial3_SendByte(motor);
                Serial3_SendByte(Motor[motor].mode);

                /* 当前步数 (高8位 + 低8位) */
                Serial3_SendByte((uint8_t)(cur_step >> 8));
                Serial3_SendByte((uint8_t)(cur_step & 0xFF));

                /* 目标步数 */
                Serial3_SendByte((uint8_t)(tgt_step >> 8));
                Serial3_SendByte((uint8_t)(tgt_step & 0xFF));

                /* 当前速度 */
                Serial3_SendByte((uint8_t)(cur_hz >> 8));
                Serial3_SendByte((uint8_t)(cur_hz & 0xFF));

                /* 占空比恒 50，保留字节以免破坏上位机解析。 */
                Serial3_SendByte(PWM_DUTY_PERCENT);

                Serial3_SendByte(0x55);
            }
            else
            {
                Cmd_Reject();
            }
        }
        break;

    /* ── 0x11: 读取链路状态 ── */
    case 0x11:
        {
            if (n != 1) { Cmd_Reject(); break; }

            uint8_t link_err = Link_GetError();

            Serial3_SendByte(0xAA);
            Serial3_SendByte(0x11);
            Serial3_SendByte(link_err);
            Serial3_SendByte((uint8_t)(s_reject_count >> 8));
            Serial3_SendByte((uint8_t)(s_reject_count & 0xFF));
            Serial3_SendByte(0x55);

            /* 查询即清标志。 */
            Link_ClearError();
            s_reject_count = 0;
        }
        break;

    /* ── 0x12: 读取 ISR 负载 ── */
    case 0x12:
        {
            if (n != 1) { Cmd_Reject(); break; }

            uint8_t sub = data[0];

            if (sub == 1)
            {
                DWT_Profiler_Reset();
            }

            uint8_t  ready = DWT_Profiler_Ready() ? 0x01u : 0x00u;
            uint16_t peak  = (uint16_t)DWT_Profiler_Peak();
            uint16_t avg   = (uint16_t)DWT_Profiler_Avg();
            uint32_t cnt   = DWT_Profiler_Count();

            Serial3_SendByte(0xAA);
            Serial3_SendByte(0x12);
            Serial3_SendByte(ready);
            Serial3_SendByte((uint8_t)(peak >> 8));
            Serial3_SendByte((uint8_t)(peak & 0xFF));
            Serial3_SendByte((uint8_t)(avg >> 8));
            Serial3_SendByte((uint8_t)(avg & 0xFF));
            Serial3_SendByte((uint8_t)(cnt >> 24));
            Serial3_SendByte((uint8_t)(cnt >> 16));
            Serial3_SendByte((uint8_t)(cnt >> 8));
            Serial3_SendByte((uint8_t)(cnt & 0xFFu));
            Serial3_SendByte(0x55);

            DWT_Profiler_ClearPeak();
        }
        break;

    /* ── 0x20: 启动回零 ── */
    case 0x20:
        {
            if (n != 1) { Cmd_Reject(); break; }

            uint8_t mask  = data[0];
            uint8_t accepted;

            if (Cmd_RejectIfBlockEngine())
            {
                accepted = 0x00u;
            }
            else
            {
                accepted = Homing_Start(mask) ? 0x01u : 0x00u;
            }

            Serial3_SendByte(0xAA);
            Serial3_SendByte(0x20);
            Serial3_SendByte(accepted);
            Serial3_SendByte(mask);
            Serial3_SendByte(0x55);
        }
        break;

    /* ── 0x21: 中止回零 ── */
    case 0x21:
        {
            if (n != 1) { Cmd_Reject(); break; }

            uint8_t mask = data[0];

            Homing_Abort(mask);       /* mask == 0 → 全部中止 */

            Serial3_SendByte(0xAA);
            Serial3_SendByte(0x21);
            Serial3_SendByte(0x01);   /* 中止永远成功, 无失败路径 */
            Serial3_SendByte(mask);
            Serial3_SendByte(0x55);
        }
        break;

    /* ── 0x22: 查询回零状态 ── */
    case 0x22:
        {
            if (n != 1) { Cmd_Reject(); break; }

            uint8_t motor = data[0];

            if (motor < 1 || motor > MOTOR_COUNT)
            {
                Cmd_Reject();
                break;
            }

            uint8_t state = Homing_GetState(motor);
            uint8_t err   = Homing_GetError(motor);
            int32_t pos   = Homing_GetAbsPos(motor);
            uint32_t u    = (uint32_t)pos;

            Serial3_SendByte(0xAA);
            Serial3_SendByte(0x22);
            Serial3_SendByte(motor);
            Serial3_SendByte(state);
            Serial3_SendByte(err);
            Serial3_SendByte((uint8_t)(u >> 24));
            Serial3_SendByte((uint8_t)(u >> 16));
            Serial3_SendByte((uint8_t)(u >> 8));
            Serial3_SendByte((uint8_t)(u & 0xFFu));
            Serial3_SendByte(0x55);
        }
        break;

    /* ── 0x30: 执行预置轨迹 (块引擎) ── */
    case 0x30:
        {
            if (n != 1) { Cmd_Reject(); break; }

            uint8_t traj     = data[0];
            uint8_t accepted = 0x00u;
            uint8_t pushed   = 0;

            /* 回零期间不许动 —— 与 0x01 / 0x03 同一条互锁, 理由也一样:
             * 回零的寻位段是恒速模式, 中途被插补改写方向就是撞机。 */
            if (Cmd_RejectIfHoming())
            {
                Serial3_SendByte(0xAA);
                Serial3_SendByte(0x30);
                Serial3_SendByte(0x00u);
                Serial3_SendByte(traj);
                Serial3_SendByte(0);
                Serial3_SendByte(0x55);
                break;
            }

            if (traj == 0u)
            {
                StepGen_Abort();   /* 先 Abort 再 Release */
                accepted = StepGen_Release() ? 0x01u : 0x00u;
            }
            else if (traj <= DEMO_TRAJ_COUNT)
            {
                if (StepGen_Acquire())
                {
                    const DemoTraj *t = &s_demo_trajs[traj - 1u];

                    for (uint8_t i = 0; i < t->count; i++)
                    {
                        const DemoMove *m = &s_demo_moves[t->first + i];

                        if (!Planner_Push(m->steps, m->v_max, m->accel, 0, 0))
                            break;

                        pushed++;
                    }

                    if (pushed == t->count)
                    {
                        accepted = 0x01u;
                    }
                    else
                    {
                        Planner_Flush();   /* 半条轨迹整条丢掉 */
                        accepted = 0x00u;
                    }
                }
            }
            else
            {
                Cmd_Reject();
            }

            Serial3_SendByte(0xAA);
            Serial3_SendByte(0x30);
            Serial3_SendByte(accepted);
            Serial3_SendByte(traj);
            Serial3_SendByte(pushed);      /* 实际入队的块数 */
            Serial3_SendByte(0x55);
        }
        break;

    /* ── 0x31: 查询块引擎状态 / 中止 ── */
    case 0x31:
        {
            if (n != 1) { Cmd_Reject(); break; }

            uint8_t sub = data[0];

            if (sub == 1u && StepGen_IsAcquired())
            {
                StepGen_Abort();
                StepGen_Release();
            }

            uint32_t u = StepGen_Underruns();

            Serial3_SendByte(0xAA);
            Serial3_SendByte(0x31);
            Serial3_SendByte(StepGen_IsAcquired() ? 0x01u : 0x00u);
            Serial3_SendByte(StepGen_IsBusy()     ? 0x01u : 0x00u);
            Serial3_SendByte(Planner_FreeSlots());
            Serial3_SendByte(Planner_UsedSlots());
            Serial3_SendByte((uint8_t)(u >> 8));    /* 高字节 */
            Serial3_SendByte((uint8_t)(u & 0xFFu)); /* 低字节 */
            Serial3_SendByte(0x55);
        }
        break;

    default:
        Cmd_Reject();
        break;
    }
}
