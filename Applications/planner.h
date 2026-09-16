/**
 * @file    planner.h
 * @brief   运动块队列 + 前瞻 (look-ahead) 速度规划
 *
 * 全程在 v² 空间计算，前瞻内无 sqrt。拐角限速用 junction deviation h。
 */

#ifndef _PLANNER_H
#define _PLANNER_H

#include <stdint.h>
#include <stdbool.h>
#include "fixed_math.h"

#ifndef PLAN_BUFFER_SIZE
#define PLAN_BUFFER_SIZE 16
#endif

#ifndef PLANNER_MAX_PASSES
#define PLANNER_MAX_PASSES 8
#endif

#define VSQ_MAX 0xF0000000u       /* vsq 饱和上限，防 uint32 回绕 */

#define BLOCK_FLAG_NONE      0x00u
#define BLOCK_FLAG_LAST      0x01u

typedef struct
{
    int32_t  steps[MOTOR_COUNT];  /* 各轴带符号目标步数 */
    int16_t  unit[MOTOR_COUNT];   /* Q1.15 单位向量 */

    uint8_t  axis_mask;           /* bit0 = 轴 1 */
    uint8_t  flags;
    uint16_t rsv;

    uint32_t vsq_entry;
    uint32_t vsq_exit;
    uint32_t vsq_max_entry;
    uint32_t vsq_nominal;
    uint32_t accel;               /* steps/s² */
    uint32_t step_event_count;    /* max|steps[i]| */
    uint32_t length_steps;        /* isqrt(Σ steps[i]²) */
} MotionBlock;

void Planner_Init(void);
void Planner_SetJunctionDeviation(fixed_t h_q16);
fixed_t Planner_GetJunctionDeviation(void);

bool Planner_Push(const int32_t steps[MOTOR_COUNT],
                  uint32_t v_max, uint32_t accel,
                  uint32_t v_entry, uint32_t v_exit);

uint8_t Planner_FreeSlots(void);
uint8_t Planner_UsedSlots(void);
const MotionBlock *Planner_Head(void);
const MotionBlock *Planner_At(uint8_t idx);   /* 指针在 Pop 后失效 */
void Planner_Pop(void);
void Planner_MarkHeadCommitted(void);
bool Planner_IsEmpty(void);
void Planner_Flush(void);
void Planner_Recalculate(void);

#endif /* _PLANNER_H */
