/**
 * @file    trapezoid.h
 * @brief   梯形加减速规划（兼容旧接口）
 *
 * 原名 math.h，会遮蔽标准库 <math.h>，已改名。
 * 浮点 sqrtf 仅用于梯形兼容模式，ISR 中请用 scurve_step_update()。
 */

#ifndef _TRAPEZOID_H
#define _TRAPEZOID_H

#include <stdint.h>
#include <stdbool.h>

typedef struct
{
    uint16_t v_start;
    uint16_t v_max;
    uint16_t acc;
    uint16_t total_steps;
} TrapezoidVelocity;

typedef struct
{
    uint16_t accel_steps;
    uint16_t decel_steps;
    uint16_t cruise_steps;
} MotionStep;

MotionStep calc_trapezoid_profile(TrapezoidVelocity profile);
uint16_t get_step_speed(int step_idx, MotionStep phase,
                        TrapezoidVelocity profile);

#endif /* _TRAPEZOID_H */
