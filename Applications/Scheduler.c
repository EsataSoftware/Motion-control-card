/**
 * @file    Scheduler.c
 * @brief   基于时间片轮询的多任务调度器
 *
 * 特性:
 *   - 8 个任务槽位, 频率覆盖 1000Hz ~ 2Hz
 *   - 基于 HAL_GetTick() 的协同式轮询
 *   - 支持动态添加任务
 *
 * 任务分配 (按实际实现, 非规划):
 *   1000Hz: 串口指令处理 (Command_Control)
 *           链路看门狗   (LinkWatchdog_Tick)
 *           回零状态机   (Homing_Task_1kHz)     ← 见下方说明
 *    500Hz: (空)
 *    200Hz: (空)  ← 早期注释说"预留给回零状态机", 实际落在了 1000Hz
 *    100Hz: (空)
 *     50Hz: (空)
 *     20Hz: (空)
 *     10Hz: 输入传感器数据发送 (Send_INPUT)
 *      2Hz: (空)
 *
 * ⚠ 8 个槽位里只有 2 个真正有代码。本文件早期版本的注释把 500/200/100Hz
 *   描述成"电机速度规划更新 / 力矩补偿更新 / 状态监控", 但对应函数体
 *   是空的 —— 那些能力从未存在。注释已按实际实现重写。
 *
 * ⚠ 回零为什么放在 1000Hz 而不是原本预留的 200Hz:
 *   回零的寻位段走恒速模式, ISR 撞到限位后置事件位、停脉冲, 由状态机
 *   接手。若状态机跑在 200Hz (5 ms), 那么"撞到限位"到"反向脱离"之间
 *   最多有 5 ms 的停顿 —— 这 5 ms 里电机是压在硬限位上的。
 *   放到 1000Hz 把这个窗口缩到 1 ms, 且这里本来就是调度器里最先执行
 *   的槽位, 延迟最确定。代价很小: 状态机在 IDLE 时是 6 次比较就返回。
 *
 *   保留空槽位而不是删掉, 是因为槽位本身有成本(几乎为零)而重排任务表的
 *   风险更大; 但**不要把空槽位当成已实现的功能写进文档或答辩材料**。
 */

#include "include.h"

/* ══════════════════════════════════════════════════════════════════
 *  任务函数实现
 * ══════════════════════════════════════════════════════════════════ */

/**
 * Loop_1000Hz — 1ms 周期 (最高优先级)
 * 串口指令处理: 解析 UART 数据包并执行运动指令
 * 链路看门狗: TCP 断线时主动停机 (见 Serial.h)
 * 回零状态机: 状态迁移与"启动下一段" (见 homing.h)
 * 块引擎供段: 取块 / 切段 / 填段缓冲 (见 step_gen.h)
 *
 * 顺序有意为之:
 *   1. Command_Control 先跑 —— 让 0x21 中止指令能最快生效
 *   2. LinkWatchdog_Tick 其次 —— 它是外部异常时的停机保护
 *   3. Homing_Task_1kHz 再其次 —— 它可能启动新的运动段
 *   4. StepGen_Task_1kHz 最后 —— 它是**实时性最敏感**的一个
 *
 * 为什么 StepGen 排最后: 它每次要往段缓冲里补约 100 段/秒, 一旦欠载
 * ISR 就会停脉冲 (见 step_gen.c 的欠载处理)。前面三个都可能阻塞发串口,
 * 把它们放在前面是为了让 StepGen 拿到的是"该做的都做完了"之后的
 * 剩余时间 —— 反过来说, 串口阻塞直接吃掉了段缓冲的安全余量。
 * 32 段 × 10 ms = 320 ms 的缓冲深度就是为这种抖动留的。
 *
 * ⚠ 前三个都会在 1 kHz 任务里**阻塞**发串口 (0x10 / 0x11 / 0x20~0x22
 *   的响应, 115200 baud 下每字节约 87 µs)。上位机若高频轮询状态,
 *   单单一个 10 字节响应就吃掉 870 µs, 会把本槽位撑爆。这是既有行为,
 *   不是本次改动引入的 —— 记在 README 的已知问题里。
 */
static void Loop_1000Hz(void)
{
    Command_Control();
    LinkWatchdog_Tick();
    Homing_Task_1kHz();
    StepGen_Task_1kHz();
}

/**
 * Loop_500Hz — 2ms 周期
 * (空)
 *
 * 原注释说"S 曲线速度预计算 …… 目前 ISR 中已足够快, 此处留空"。
 * "已足够快"这句是**未经实测的断言**, 已删除: 最后一次成功构建的 map
 * 早于 S 曲线提交, 也就是说当前 ISR 的 S 曲线路径从未在硬件上跑过,
 * 没有任何实测数据支持"足够快"。
 *
 * 在测出真实 ISR 周期数之前, 这个槽位保持为空且不做任何性能承诺。
 */
static void Loop_500Hz(void)
{
}

/**
 * Loop_200Hz — 5ms 周期
 * (空) 早期注释说"预留给回零状态机", 实际实现落在了 Loop_1000Hz ——
 * 理由见文件头。这里保持为空, 不再声称它属于任何功能。
 */
static void Loop_200Hz(void)
{
}

/**
 * Loop_100Hz — 10ms 周期
 * (空)
 */
static void Loop_100Hz(void)
{
}

/**
 * Loop_50Hz — 20ms 周期 (预留)
 */
static void Loop_50Hz(void)
{
}

/**
 * Loop_20Hz — 50ms 周期 (预留)
 */
static void Loop_20Hz(void)
{
}

/**
 * Loop_10Hz — 100ms 周期
 * 发送输入传感器状态到上位机
 */
static void Loop_10Hz(void)
{
    Send_INPUT();
}

/**
 * Loop_2Hz — 500ms 周期
 * 心跳/调试信息输出
 */
static void Loop_2Hz(void)
{
    // 调试输出预留
    // Serial3_SendByte(0xaa);
}

/* ══════════════════════════════════════════════════════════════════
 *  任务表定义
 * ══════════════════════════════════════════════════════════════════ */

static sched_task_t sched_tasks[] =
{
    {Loop_1000Hz, 1000, 0, 0},
    {Loop_500Hz,   500, 0, 0},
    {Loop_200Hz,   200, 0, 0},
    {Loop_100Hz,   100, 0, 0},
    {Loop_50Hz,     50, 0, 0},
    {Loop_20Hz,     20, 0, 0},
    {Loop_10Hz,     10, 0, 0},
    {Loop_2Hz,       2, 0, 0},
};

#define TASK_NUM (sizeof(sched_tasks) / sizeof(sched_task_t))

/* ══════════════════════════════════════════════════════════════════
 *  Scheduler_Setup — 初始化任务调度器
 *  计算每个任务的间隔 tick 数
 * ══════════════════════════════════════════════════════════════════ */

void Scheduler_Setup(void)
{
    for (uint8_t index = 0; index < TASK_NUM; index++)
    {
        sched_tasks[index].interval_ticks = TICK_PER_SECOND
                                          / sched_tasks[index].rate_hz;
        if (sched_tasks[index].interval_ticks < 1)
        {
            sched_tasks[index].interval_ticks = 1;
        }
    }
}

/* ══════════════════════════════════════════════════════════════════
 *  Scheduler_Run — 运行调度器 (在 main while(1) 中循环调用)
 * ══════════════════════════════════════════════════════════════════ */

void Scheduler_Run(void)
{
    for (uint8_t index = 0; index < TASK_NUM; index++)
    {
        uint32_t tnow = HAL_GetTick();

        if (tnow - sched_tasks[index].last_run >= sched_tasks[index].interval_ticks)
        {
            sched_tasks[index].last_run = tnow;
            sched_tasks[index].task_func();
        }
    }
}

/******************* (C) COPYRIGHT 2014 ANO TECH *****END OF FILE************/
