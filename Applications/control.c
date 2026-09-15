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
 *   0x12 — 读取 ISR 负载 (1 字节)
 *          数据: [Sub]  0 = 读取 (并清峰值)  1 = 全部复位
 *          返回 12 字节: 0xAA + 0x12 + [Ready] + [Peak_H:Peak_L]
 *                + [Avg_H:Avg_L] + [Count 4 字节, 大端] + 0x55
 *          单位是 CPU 时钟周期 (72 MHz, 1 周期 ≈ 13.9 ns)。
 *          Ready=0 表示 DWT 没跑起来, 此时其余数字全部无意义。
 *          Avg 是**一阶 IIR 而不是算术平均**, 见 dwt_profiler.h。
 *          ⚠ 12 字节响应在 1 kHz 任务里阻塞发出, 115200 baud 下约 1.04 ms,
 *            会占满一个 tick —— 和 0x22 一样, 只适合"发一次看一眼"。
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
 *   0x30 — 执行预置轨迹 (块引擎, 1 字节)
 *          数据: [Traj]  0 = 中止并交还旧引擎, 1..4 = 轨迹号
 *          返回 6 字节: 0xAA + 0x30 + [Accepted] + [Traj] + [Pushed] + 0x55
 *          Pushed = 实际入队的块数, 正常等于该轨迹的块数。
 *
 *          ⚠ 步数向量**不能走串口** —— 24 字节里出现 0xFE 的概率约 9%,
 *            而 v1 的 payload 里出现 0xFE 会截断帧 (陷阱 1)。所以轨迹
 *            定义在 control.c 的 s_demo_trajs[] 表里, 串口只传索引。
 *            这与 P3-3 给回零参数做的选择是同一个道理。
 *            接 CAM 出 G 代码时这是第一个必须解决的限制。
 *
 *          ⚠ 首次调用会**接管 STEP 引脚** (从定时器复用切成普通推挽
 *            输出) 并启动 TIM6。接管要求当时没有轴在运动、没有轴在回零,
 *            否则直接返回 Accepted=0 —— 切换引脚模式会让正在输出的脉冲
 *            凭空消失, 那是静默丢步。
 *
 *   0x31 — 查询块引擎状态 / 中止 (1 字节)
 *          数据: [Sub]  0 = 只查询, 1 = 中止并交还旧引擎
 *          返回 9 字节: 0xAA + 0x31 + [Acquired] + [Busy]
 *                + [Free] + [Used] + [Underrun_H:Underrun_L] + 0x55
 *          Free/Used 是前瞻队列的空/占槽数, 上位机靠它做流控 ——
 *          队列满时 Planner_Push 会失败, 而失败意味着整条轨迹被丢弃
 *          (见 0x30 的处理), 所以主机应该在 Free 足够时才下发。
 *          Underrun 非 0 表示 1kHz 任务没供上段 —— 正常情况下永远为 0,
 *          一旦非 0 说明调度被长时间阻塞 (比如高频轮询 0x22 / 0x31)。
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

/**
 * Cmd_RejectIfBlockEngine — 块引擎接管期间的单轴指令互锁
 * 返回 true 表示"已被拒绝, 调用方不要再执行"。
 *
 * 为什么接管着就必须拒绝, 哪怕引擎此刻是空闲的:
 *   接管时六个 STEP 引脚被从"定时器复用功能"切成了"普通推挽输出"
 *   (见 step_gen.c 的 pins_to_gpio)。此时若放行 0x01, Motor_Set() 会
 *   照常启动轴定时器的 PWM —— 但定时器的输出**根本没接到引脚上**,
 *   电机一步都不会走, 而上位机收到的是执行成功。这是一个纯静默失败。
 *
 * 为什么运动中更不能放行:
 *   Motor_SetSpeed() 会重写 DIR 引脚。块引擎的 DDA 已经按原来的方向
 *   把整个块的步数分配好了, 中途翻 DIR 会让实际走的方向和累计的
 *   abs_pos 对不上 —— 位置静默错位, 且无法从任何状态里看出来。
 *
 * 正确做法是先用 `FF 30 00 FE` 显式交还引脚, 再发单轴指令。
 * 拒绝时置 LINK_ERR_HOMING_BUSY 是复用现成的"运动互锁"错误位 ——
 * 它的字面意思是"有更高优先级的运动正在进行中", 语义是对的;
 * 专门为块引擎加一个新错误位需要动链路状态字节的定义, 本轮不值得。
 */
static bool Cmd_RejectIfBlockEngine(void)
{
    if (!StepGen_IsAcquired())
        return false;

    Cmd_Reject();
    Link_SetError(LINK_ERR_HOMING_BUSY);
    return true;
}

/* ══════════════════════════════════════════════════════════════════
 *  块引擎的预置轨迹表 (P4)
 *
 *  ── 为什么轨迹定义在代码里, 而不是从串口收 ──
 *
 *  这是 v1 协议的硬限制, 不是设计偏好。一个多轴块需要 6 个带符号的
 *  32 位步数 (24 字节), 而:
 *
 *    1. 帧没有长度字段 —— payload 里出现 0xFE 会被当成帧尾, 提前截断。
 *       24 个任意字节里至少有一个 0xFE 的概率约 9%, 等于十次里有一次
 *       会静默地把指令切碎。
 *    2. 帧没有 CRC —— 被切碎之后没有任何校验能发现。
 *
 *  所以走串口传步数向量是**不可用**的, 不是"不太好"。这与 P3-3 给回零
 *  参数做的选择是同一个道理: 参数放代码里, 串口只传一个索引。
 *
 *  代价要说清楚: 上位机不能在下发时才决定走多远。要改轨迹就得改这张
 *  表重新编译。对一块教学卡这是可以接受的; 一旦要接 CAM 出 G 代码,
 *  这一条就是协议 v2 必须加长度字段 + CRC 的**首要理由**, 没有之一。
 *
 * ── 怎么用 ──
 *
 *  串口发 0x30 + [轨迹号] (1 字节, 取值 1..DEMO_TRAJ_COUNT)。
 *  轨迹号 0 是特殊值: 中止块引擎并交还给旧的六定时器路径。
 *  ⚠ 轨迹号不能是 0xFE —— 见文件头陷阱 1。可用的只有 1..N, N 很小,
 *    所以正常用法碰不到; 但填了 0xFE 会让解析器与上位机失步一帧。
 * ══════════════════════════════════════════════════════════════════ */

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
    /* 1. 单轴基线 —— 用来和旧引擎对照, 两者走的应该是同一段时间 */
    { { 8000, 0, 0, 0, 0, 0 }, 3200u, 2400u },

    /* 2. 45° 斜线 —— 验收标准之一: 两轴步数必须**精确相等**。
     *    Bresenham 的不变式保证这一点, 而旧的六定时器架构做不到:
     *    ARR 取整误差会让两轴差出好几步。 */
    { { 6000, 6000, 0, 0, 0, 0 }, 3200u, 2400u },

    /* 3. 正方形 —— 四个块连续推入, 这是**前瞻唯一有意义**的场景。
     *    沿 XY 平面走一个 3000 步的方框, 最后回到原点。
     *
     *    没有前瞻: 每条边走完都要停一次, 四个角 = 四次完整启停。
     *    有前瞻:   四个角只减速到 junction deviation 允许的速度。
     *    对比总耗时就能看出前瞻有没有生效 (验收标准之三)。
     *
     *    每个拐角都是 90°: cosθ = 0 → s = sin45° ≈ 0.707,
     *    在 a=2400、h=2 步时 vsq ≈ 2400·2·0.707/0.293 ≈ 11580,
     *    即 v ≈ 107 steps/s —— 拐角明显减速, 但不为零。 */
    { {  3000,    0, 0, 0, 0, 0 }, 3200u, 2400u },   /* 边 1: +X */
    { {     0, 3000, 0, 0, 0, 0 }, 3200u, 2400u },   /* 边 2: +Y */
    { { -3000,    0, 0, 0, 0, 0 }, 3200u, 2400u },   /* 边 3: −X */
    { {     0,-3000, 0, 0, 0, 0 }, 3200u, 2400u },   /* 边 4: −Y */

    /* 4. 往返 —— 180° 折返。前瞻在折返处的 s = 0, 必须减速到**完全停住**
     *    再反向。这条轨迹是用来验证前瞻**没有**在该停的地方放行 ——
     *    一个搞反的 junction 符号约定会让它全速撞过去 (那是丢步),
     *    而正确的实现会在这里停一下再走。 */
    { {  5000, 0, 0, 0, 0, 0 }, 3200u, 2400u },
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

    /* ── 0x12: 读取 ISR 负载 ── */
    case 0x12:
        {
            if (n != 1) { Cmd_Reject(); break; }

            uint8_t sub = data[0];

            if (sub == 1)
            {
                /* 全部复位。注意峰值也会被清掉, 所以复位后立刻读到的
                 * 峰值是"复位之后"的窗口, 不是从开机起的。 */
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

            /* 查询即清峰值: 让"读一次"拿到的是**自上次读以来**的最坏值,
             * 而不是开机以来被某一次偶发长中断永久顶住的数字。
             * 滑动平均和计数不清 —— 它们是趋势, 清了就没有意义了。
             * 要清全部, 用载荷 1。 */
            DWT_Profiler_ClearPeak();
        }
        break;

    /* ── 0x20: 启动回零 ── */
    case 0x20:
        {
            if (n != 1) { Cmd_Reject(); break; }

            uint8_t mask  = data[0];
            uint8_t accepted;

            /* ── 块引擎接管期间不许回零 ──
             * 回零同样走六个轴定时器, 而这些定时器的输出此刻**没有接到
             * 引脚上**(STEP 脚被切成普通推挽输出了)。放行的话电机会一步
             * 不走, 而回零状态机以为自己在寻位, 一直等到步数超程保护
             * 触发才报错 —— 用户看到的是"回零卡住然后报错", 真正的原因
             * 完全看不出来。
             * 注意不能只靠 Homing_Start() 里那条"轴必须处于停止态"的
             * 预检: 引擎已接管但还没跑过任何块时 en 仍是 0, 那条检查
             * 不会拦下来。 */
            if (Cmd_RejectIfBlockEngine())
            {
                accepted = 0x00u;
            }
            else
            {
                accepted = Homing_Start(mask) ? 0x01u : 0x00u;
            }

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
                /* ── 轨迹号 0: 中止并把 STEP 引脚交还给旧引擎 ──
                 * 先 Abort 再 Release: Abort 会把所有轴置为 STOP、
                 * 清零队列, 于是 Release 里那个"有轴在动就不放行"的
                 * 闸门必然通过。顺序反过来会失败。 */
                StepGen_Abort();
                accepted = StepGen_Release() ? 0x01u : 0x00u;
            }
            else if (traj <= DEMO_TRAJ_COUNT)
            {
                /* ── 接管 ──
                 * 失败只有两种可能: 有轴还在运动, 或有轴在回零。
                 * 两者都不能抢 —— 见 step_gen.c 里 Acquire 的说明。 */
                if (StepGen_Acquire())
                {
                    const DemoTraj *t = &s_demo_trajs[traj - 1u];

                    for (uint8_t i = 0; i < t->count; i++)
                    {
                        const DemoMove *m = &s_demo_moves[t->first + i];

                        /* v_entry / v_exit 都给 0:
                         *   入口 0 = 不限, 由前瞻决定 (这正是前瞻的意义)
                         *   出口 0 = 走完停住
                         * 块之间的衔接速度全部交给 Planner_Recalculate。 */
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
                        /* ── 只推进去一半 = 半个轨迹 ──
                         * 队列满时会出现。半个轨迹比没有轨迹更糟: 机器会
                         * 走到一个上位机没预期的位置停下, 而主机以为
                         * 整条轨迹都排上了。整个丢掉, 并且明确回失败。 */
                        Planner_Flush();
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
        /* 未知指令: 计入统计后忽略。
         * 不返回错误码是为了不污染那些只发不收的上位机 —— 它们可能
         * 把主动上报的响应当成新的输入数据。需要诊断时用 0x11 查询。 */
        Cmd_Reject();
        break;
    }
}
