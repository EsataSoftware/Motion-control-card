/**
 * @file    control.c
 * @brief   串口指令解析与执行
 *
 * 协议格式: 0xFF + [CMD] + [DATA...] + 0xFE
 *
 * ⚠ 两条协议本身的限制 (见 Serial.h 的详细说明):
 *   1. payload 里出现 0xFE 会提前截断帧 → 大范围参数不能走串口。
 *   2. 帧内只收到 1 字节时遇到 0xFE 会被当作数据 → **所有指令都必须
 *      携带 ≥1 字节 DATA**, 零载荷帧永远不会结束。
 *
 * 指令集 (括号内为实际数据字节数, 已逐一核对):
 *   0x01 — 电机控制 (兼容旧协议, 5 字节)
 *          数据: [Motor][Mode][Dir][Pulse_H][Pulse_L]
 *          Mode=1 时 Pulse 是速度(steps/s), Mode=2/4 时是步数。
 *
 *   0x02 — 输出控制 (1 字节)
 *          数据: [Output_Bitmask]
 *
 *   0x03 — S 曲线电机控制 (8 字节)
 *          数据: [Motor][Mode][Dir][Steps_H][Steps_L]
 *                [VStart_H][VStart_L][Jerk]
 *          注意 Jerk 只有 **1 字节**, 单位 100 (即 cmd[7]*100)。
 *          本文件早期注释写成 "Jerk_H][Jerk_L" 共 2 字节, 是错的。
 *
 *   0x10 — 读取电机状态 (1 字节)
 *          数据: [Motor]
 *          返回 10 字节: 0xAA + [Motor] + [Mode]
 *                + [CurrentStep_H:CurrentStep_L]
 *                + [TargetStep_H:TargetStep_L]
 *                + [Speed_H:Speed_L] + [PwmDuty] + 0x55
 *          PwmDuty 恒为 50 —— STEP 是边沿触发信号, 占空比不影响电机
 *          行为, 由 Motor_SetSpeed() 固定写死。这个字节早先承载"力矩
 *          补偿占空比", 但那个功能物理上不可能实现 (见 README), 已删除。
 *          保留该字节仅为**不破坏上位机解析**, 它的值不再变化。
 *
 *   0x11 — 读取链路状态 (1 字节)
 *          数据: [任意字节, 占位用]
 *          返回 5 字节: 0xAA + 0x11 + [LinkErr] + [RejectCount_H:RejectCount_L] + 0x55
 *
 *   0x20 — 启动回零 (1 字节)
 *          数据: [AxisMask]  bit0..bit5 = 轴 1..6
 *          返回 5 字节: 0xAA + 0x20 + [Accepted] + [AxisMask] + 0x55
 *          Accepted=1 已接受; =0 被拒绝, 原因由 0x22 查询。
 *
 *   0x21 — 中止回零 (1 字节)
 *          数据: [AxisMask]  0 = 中止全部
 *          返回 5 字节: 0xAA + 0x21 + 0x01 + [AxisMask] + 0x55
 *          ⚠ 载荷必须 ≥1 字节 —— 零载荷帧在 v1 协议下永远不会结束,
 *            见本文件头部陷阱 2 与 Serial.h。
 *
 *   0x22 — 查询回零状态 (1 字节)
 *          数据: [Motor] 1..6
 *          返回 10 字节: 0xAA + 0x22 + [Motor] + [State] + [Err]
 *                + [AbsPos 4 字节, 大端, 有符号] + 0x55
 *
 *          ⚠ 这个响应在 1 kHz 任务里**阻塞式**逐字节发出, 115200 baud 下
 *            10 字节 ≈ 870 µs, 占满一个 tick。它是给"发一次、看一眼"的
 *            诊断用途设计的, **不要在运动中高频轮询** —— 那样会挤掉
 *            Command_Control 和链路看门狗。0x10 的 10 字节响应同理。
 *
 * 已删除的指令:
 *   0x04 — 力矩补偿曲线配置  ← 物理无效, 见 README「为什么没有力矩补偿」
 *   0x05 — 力矩补偿使能/禁用 ← 同上
 *
 * 回零互锁:
 *   回零期间 0x01 / 0x03 一律拒绝 (包括其中的 mode=3 停止)。
 *   要停就发 0x21 —— 那是回零专属的中止通道, 会同时清掉状态机。
 *   拒绝不是静默的: 拒绝计数 +1, 且置 LINK_ERR_HOMING_BUSY, 两者
 *   都能立刻从 0x11 读到, 再配合 0x22 的轴状态定位是哪个轴在回零。
 */

#include "include.h"

/* 外部全局变量 */
extern MotorStruct Motor[];

/* ══════════════════════════════════════════════════════════════════
 *  统计
 * ══════════════════════════════════════════════════════════════════ */

/* 被拒绝的指令计数 (长度不符 / 参数非法)。
 * 通过 0x11 查询。这个计数器的意义在于把"静默丢弃"变成"可观测" ——
 * 上位机发错格式时能立刻看出来, 而不是对着不动的电机猜原因。 */
static uint16_t s_reject_count;

static void Cmd_Reject(void)
{
    if (s_reject_count < 0xFFFFu)
        s_reject_count++;
}

/**
 * Cmd_RejectIfHoming — 回零期间的运动指令互锁
 * 返回 true 表示"已被拒绝, 调用方不要再执行"。
 *
 * 为什么要拒绝而不是放行:
 *   回零的寻位段用的是恒速模式, 一旦被普通指令改写方向/速度, 状态机
 *   仍以为"正在朝限位走", 而轴实际在往别处跑 —— 这正是撞机的成因。
 *
 * 为什么用 0x21 而不是 0x01 mode=3 来停:
 *   0x01 mode=3 只停脉冲, 状态机不知道, 会一直等到墙钟超时 (30 s)
 *   才报 HOME_ERR_TIMEOUT。0x21 会立刻把该轴退回 IDLE, 语义清楚。
 *
 * 为什么不能静默忽略:
 *   上位机以为在动、实际没动, 是撞机隐患。所以这里同时做三件事:
 *     1. 拒绝计数 +1              → 0x11 可读
 *     2. 置 LINK_ERR_HOMING_BUSY  → 0x11 可读, 且是**锁存**的
 *     3. 各轴的 err / state       → 0x22 可读, 能定位是哪条轴
 */
static bool Cmd_RejectIfHoming(void)
{
    if (!Homing_IsBusy())
        return false;

    Cmd_Reject();
    Link_SetError(LINK_ERR_HOMING_BUSY);
    return true;
}

/* ══════════════════════════════════════════════════════════════════
 *  Command_Control — 串口指令分发 (由 Scheduler 1000Hz 调用)
 * ══════════════════════════════════════════════════════════════════ */

void Command_Control(void)
{
    uint8_t cmd;
    uint8_t data[SERIAL_RX_DATA_MAX];   /* 9 字节, 与解析器缓冲等宽 */
    uint8_t n;

    /* ── 原子取帧 ──
     * 用 Serial3_GetFrame() 而不是分两步取 CMD / DATA —— 后者会在两次
     * 调用之间被新帧插入, 拼出"A 的 CMD + B 的 DATA"。
     *
     * 返回 0 一定表示"没有新帧": 解析器只会交付 len ≥ 2 的帧
     * (len == 0 被丢弃, len == 1 因兼容约定不终止), 所以交付的帧
     * DATA 至少 1 字节。 */
    n = Serial3_GetFrame(&cmd, data, SERIAL_RX_DATA_MAX);
    if (n == 0) return;

    switch (cmd)
    {
    /* ── 0x01: 电机控制 (梯形/恒速, 兼容旧协议) ── */
    case 0x01:
        {
            if (n != 5) { Cmd_Reject(); break; }
            if (Cmd_RejectIfHoming()) break;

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

    /* 0x04 / 0x05 (力矩补偿) 已删除。
     * 硬件锁定在 STEP/DIR/EN 模式下, TMC2209 的相电流只由 VREF 电位器
     * 决定, MCU 侧没有任何手段影响力矩; 旧实现最终只是改 STEP 引脚的
     * PWM 占空比, 而驱动器只认上升沿 —— 是一段物理上不产生任何效果的
     * 代码。详见 README「为什么没有力矩补偿」。 */

    /* ── 0x10: 读取电机状态 ── */
    case 0x10:
        {
            if (n != 1) { Cmd_Reject(); break; }

            uint8_t motor = data[0];

            if (motor >= 1 && motor <= MOTOR_COUNT)
            {
                /* ── 原子快照 ──
                 * current_step / target_step / hz 会在该轴的定时器 ISR 中被更新。
                 * 若直接按高字节、低字节分两次读取，读取间隙被 ISR 打断会产生撕裂值：
                 * 例如 0x00FF → 0x0100 期间读取，会拼出 0x0000 这种不存在的值。
                 * 临界区仅 3 次 uint16 读取 (约十余个时钟周期)，对步进中断的抖动可忽略。 */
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

                /* PWM 占空比 —— 恒为 50, 见文件头 0x10 的说明。
                 * 保留这个字节只是为了不改变响应长度、不破坏上位机解析。 */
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

            /* 查询即复位: 让"读一次"同时充当"清标志"。
             * 顺带清掉链路错误锁存, 否则看门狗触发一次后会一直置位。 */
            Link_ClearError();
            s_reject_count = 0;
        }
        break;

    /* ── 0x20: 启动回零 ── */
    case 0x20:
        {
            if (n != 1) { Cmd_Reject(); break; }

            uint8_t mask     = data[0];
            uint8_t accepted = Homing_Start(mask) ? 0x01u : 0x00u;

            /* 无论成败都回同一形状的响应。理由: 回零是危险动作,
             * "没反应" 和 "被拒绝" 在上位机看来必须能区分开。 */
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

    default:
        /* 未知指令: 计入统计后忽略。
         * 不返回错误码是为了不污染那些只发不收的上位机 —— 它们可能
         * 把主动上报的响应当成新的输入数据。需要诊断时用 0x11 查询。 */
        Cmd_Reject();
        break;
    }
}
