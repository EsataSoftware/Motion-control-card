/**
 * @file    step_gen.h
 * @brief   块引擎 — Bresenham 多轴插补 + 脉冲输出 (ISR 侧)
 *
 * 单时基用 TIM6（无输出通道）。TIM2 是轴 3 的 STEP 定时器，不能占用。
 */

#ifndef _STEP_GEN_H
#define _STEP_GEN_H

#include <stdint.h>
#include <stdbool.h>

#ifndef SEG_RING_SIZE
#define SEG_RING_SIZE 32          /* 必须是 2 的幂；约 320 ms 缓冲 */
#endif

#ifndef SEG_MAX_DUR_US
#define SEG_MAX_DUR_US 10000u     /* 段最大时长，约 100 段/秒 */
#endif

#ifndef STEP_MIN_HIGH_CYCLES
#define STEP_MIN_HIGH_CYCLES 36u  /* ~500 ns，满足 TMC2209 tSH */
#endif

void StepGen_Init(void);
bool StepGen_Acquire(void);       /* STEP 脚切 GPIO 并启动 TIM6 */
bool StepGen_Release(void);       /* 停 TIM6，STEP 脚交还定时器 */
bool StepGen_IsAcquired(void);
bool StepGen_OwnsTimer(TIM_HandleTypeDef *htim);
void StepGen_Task_1kHz(void);
void StepGen_IsrTick(void);
bool StepGen_IsBusy(void);
uint32_t StepGen_Underruns(void);
void StepGen_Abort(void);
void StepGen_EmergencyStop(void); /* 中断安全；未接管时为空操作 */

#endif /* _STEP_GEN_H */
