/**
 * @file    trapezoid.h
 * @brief   梯形加减速规划
 *
 * 保留原有梯形加减速接口 (向后兼容)。
 * S 曲线的配置与规划结构在 scurve_profile.h。
 *
 * ⚠ 本文件原名为 math.h —— 那是个陷阱, 已改名, 原因值得记住:
 *
 *   编译命令里 -I../Applications 排在工具链系统目录之前, 所以源文件中
 *   `#include <math.h>` 会先命中本文件, 而本文件自己的包含卫士 `_MATH_H`
 *   已由上一行的 `#include "math.h"` 定义, 于是第二次包含被静默跳过 ——
 *   **真正的系统 <math.h> 从未被包含**。
 *
 *   后果: trapezoid.c 里的 sqrtf() 变成隐式声明。ARMCC 会回退到内建原型
 *   侥幸算对, 但换工具链、换 -I 顺序、或改掉包含卫士, 它就会静默按
 *   `int sqrtf(float)` 返回整数 —— 数值全错且不报错。
 *
 *   教训: 自定义头文件不要与标准库头文件重名。
 *
 * 注意: 这里的浮点 sqrtf 实现仅用于梯形兼容模式,
 * 新代码请使用 fixed_math.h 中的定点运算。
 */

#ifndef _TRAPEZOID_H
#define _TRAPEZOID_H

#include <stdint.h>
#include <stdbool.h>

/* ── 原有梯形加减速结构 (向后兼容) ──────────────────────────────── */

typedef struct
{
    uint16_t v_start;      /* 起始速度 (步/秒)                    */
    uint16_t v_max;        /* 最大速度 (步/秒)                    */
    uint16_t acc;          /* 加速度 (步/秒²)                     */
    uint16_t total_steps;  /* 总步数                              */
} TrapezoidVelocity;

typedef struct
{
    uint16_t accel_steps;   /* 加速段步数                         */
    uint16_t decel_steps;   /* 减速段步数                         */
    uint16_t cruise_steps;  /* 匀速段步数                         */
} MotionStep;

/* ── API ────────────────────────────────────────────────────────── */

/**
 * calc_trapezoid_profile — 计算梯形加减速规划 (原接口, 保持不变)
 */
MotionStep calc_trapezoid_profile(TrapezoidVelocity profile);

/**
 * get_step_speed — 根据当前步数获取对应速度 (原接口, 保持不变)
 *
 * 注意: 此函数内部使用 float sqrtf, 不推荐在 ISR 中调用。
 * 新代码建议使用 scurve_step_update() (纯定点运算)。
 */
uint16_t get_step_speed(int step_idx, MotionStep phase,
                        TrapezoidVelocity profile);

#endif /* _TRAPEZOID_H */
