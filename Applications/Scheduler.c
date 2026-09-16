/**
 * @file    Scheduler.c
 * @brief   基于时间片轮询的多任务调度器
 *
 * 1000Hz: Command_Control / LinkWatchdog_Tick / Homing_Task_1kHz / StepGen_Task_1kHz
 * 10Hz:   Send_INPUT
 * 其余槽位为空。
 */

#include "include.h"


/* ══════════════════════════════════════════════════════════════════
 *  任务函数实现
 * ══════════════════════════════════════════════════════════════════ */

/* 1ms：先处理指令/保护，最后给块引擎供段。 */

{
    Command_Control();
    LinkWatchdog_Tick();
    Homing_Task_1kHz();
    StepGen_Task_1kHz();
}

static void Loop_500Hz(void)
{
}

static void Loop_200Hz(void)
{
}

static void Loop_100Hz(void)
{
}

static void Loop_50Hz(void)
{
}

static void Loop_20Hz(void)
{
}

/* 100ms：上报输入状态 */

{
    Send_INPUT();
}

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
