/**
 * @file    homing.h
 * @brief   回零 (Homing) —— 两级寻位状态机
 *
 * 为什么回零值得单独做:
 *   它是**唯一会主动驱动机械撞向物理限位**的功能, 所以安全设计比功能
 *   本身更重要。这个模块也是"ISR / 主循环 / 配置表"三层职责划分的
 *   样板 —— 三层各管一件事, 谁都不越界:
 *
 *   ┌──────────┬───────────────────────────────────────────────────┐
 *   │ ISR      │ 只做"立即停脉冲"。读 IDR 判限位, 停 PWM/IT, 置事件 │
 *   │          │ 标志。不进状态机、不碰其他寄存器、不依赖调度器。  │
 *   ├──────────┼───────────────────────────────────────────────────┤
 *   │ 1 kHz    │ 状态迁移、"启动下一段"。所有易错的时序逻辑都在这里 │
 *   │ 任务     │ ——可读、可打断点、可打印。                        │
 *   ├──────────┼───────────────────────────────────────────────────┤
 *   │ 配置表   │ homing.c 里的 homing_cfg[]。学弟直接改代码。      │
 *   └──────────┴───────────────────────────────────────────────────┘
 *
 * 为什么参数走编译期配置表而不是串口:
 *   v1 协议里 payload 出现 0xFE 会提前截断帧, 而 max_steps /
 *   pulloff_steps 这类 32 位步数**几乎必然**在某个字节上等于 0xFE。
 *   走串口就得靠运气。配置表既绕开限制, 对教学也更直观 ——
 *   一张表比一串魔数报文清楚得多。
 *
 * 状态机 (两级寻位, 与 grbl 同构):
 *
 *   IDLE ──开始──> [PRE_PULLOFF] ──> SEEK_FAST ──> PULLOFF
 *                     │(开关未压着时跳过)              │
 *                     │                                v
 *                     └──> ERROR <──超时/超程──── SEEK_SLOW
 *                                                     │
 *                                                     v
 *                                                 SET_ZERO ──> DONE
 */

#ifndef __HOMING_H
#define __HOMING_H

#include <stdint.h>
#include <stdbool.h>
#include "H_Tmc2209.h"

/* ══════════════════════════════════════════════════════════════════
 *  状态
 * ══════════════════════════════════════════════════════════════════ */

typedef enum
{
    HOME_IDLE = 0,      /* 未在回零                                   */
    HOME_PRE_PULLOFF,   /* 启动时已压在限位上 → 先反方向脱离          */
    HOME_SEEK_FAST,     /* 快速朝限位找                              */
    HOME_PULLOFF,       /* 撞到后反向脱离一段固定距离                 */
    HOME_SEEK_SLOW,     /* 慢速再找一次, 提高重复精度                 */
    HOME_SET_ZERO,      /* 把该轴逻辑位置清零                        */
    HOME_DONE,          /* 完成                                      */
    HOME_ERROR          /* 出错, 见 err                              */
} HomingState;

/* ══════════════════════════════════════════════════════════════════
 *  错误码 (由 0x22 查询)
 * ══════════════════════════════════════════════════════════════════ */

#define HOME_ERR_NONE        0x00u   /* 无错误                        */
#define HOME_ERR_TIMEOUT     0x01u   /* 墙钟超时 (兜底保护)           */
#define HOME_ERR_MAX_STEPS   0x02u   /* 超过 max_steps 仍未碰到开关   */
#define HOME_ERR_STUCK       0x03u   /* 脱离后开关仍未释放            */
#define HOME_ERR_BAD_AXIS    0x04u   /* 轴号或轴掩码非法              */
#define HOME_ERR_BUSY        0x05u   /* 已有轴在回零 / 轴在运动中     */
#define HOME_ERR_BAD_CONFIG  0x06u   /* 配置表非法 (限位输入号越界)   */

/* ISR → 状态机 的事件 */
#define HOME_EV_NONE         0x00u
#define HOME_EV_LIMIT        0x01u   /* 撞到限位                      */
#define HOME_EV_TRAVEL       0x02u   /* 超出 max_steps                */

/* ══════════════════════════════════════════════════════════════════
 *  运行时状态 (ISR 与 1 kHz 任务共享)
 *
 *  直接暴露结构体而不是包一层访问函数, 是因为 ISR 里要按**每个脉冲**
 *  读写它 —— 一次函数调用在 6 轴 40 kHz 下会累积成可观的抖动。
 *  代价是调用方要自己守规矩: 除了下面标注为 ISR 的字段, 其他字段
 *  只允许 1 kHz 任务写。
 * ══════════════════════════════════════════════════════════════════ */

typedef struct
{
    uint8_t  state;         /* HomingState。1 kHz 任务写, ISR 只读      */
    uint8_t  err;           /* HOME_ERR_*。1 kHz 任务写                 */
    uint8_t  check_limit;   /* ISR 是否应检查限位。1 kHz 任务写          */
    uint8_t  event;         /* ISR 写, 1 kHz 任务读并清                  */
    uint32_t trav_steps;    /* ISR 累加, 1 kHz 任务清零                  */
    uint32_t state_ms;      /* 进入当前状态的时刻。1 kHz 任务写          */
    uint32_t phase_limit;   /* 本状态允许的最大步数, 来自配置表          */
} HomingRuntime;

extern HomingRuntime homing_rt[MOTOR_COUNT + 1];

/* ══════════════════════════════════════════════════════════════════
 *  API
 * ══════════════════════════════════════════════════════════════════ */

/** 开机初始化 */
void Homing_Init(void);

/**
 * Homing_Start — 启动回零
 * 参 数：axis_mask bit0..bit5 对应轴 1..6
 * 返回 值：true = 已接受；false = 被拒绝, 原因见各轴的 err
 *
 * 拒绝条件:
 *   - 掩码为 0 或含非法位
 *   - 已有任意轴在回零 (Homing_IsBusy)
 *   - 目标轴仍在运动中 (要求先 STOP_mode)
 *
 * 多轴策略: 接口收掩码, 但**默认每组一个轴依次归零** —— 并行归零时
 * 多轴同时撞限位有机械振动和电流冲击风险, 且代码量小一个量级。
 * 将来想 XY 并行, 只需把两个 bit 一起传进来, 接口不用改。
 */
bool Homing_Start(uint8_t axis_mask);

/** Homing_Abort — 中止回零 (走立即停脉冲, 不做减速) */
void Homing_Abort(uint8_t axis_mask);

/** 是否有任意轴在回零流程中 */
bool Homing_IsBusy(void);

/** 某轴是否在回零流程中 */
bool Homing_IsAxisActive(uint8_t axis);

uint8_t Homing_GetState(uint8_t axis);
uint8_t Homing_GetError(uint8_t axis);

/** 逻辑位置 (steps, 带符号)。回零完成时该轴被置 0。 */
int32_t Homing_GetAbsPos(uint8_t axis);

/** 清掉某轴的错误与完成状态, 回到 IDLE */
void Homing_ResetAxis(uint8_t axis);

/**
 * Homing_Task_1kHz — 状态机推进, 在 1 kHz 任务里调用
 */
void Homing_Task_1kHz(void);

/**
 * Homing_IsrTick — ISR 每脉冲回调
 * 参 数：axis 轴号 1..MOTOR_COUNT
 * 返回 值：true = 本次已强制停脉冲, 调用方应立即结束本拍处理
 *
 * 做两件事, 都是**每脉冲必须做**的:
 *   1. 累加逻辑位置 abs_pos
 *   2. 回零期间: 累加 trav_steps, 判限位 / 判超程, 命中就停脉冲
 *
 * 第 2 步刻意放在 ISR 而不是 1 kHz 任务里: 它是**主保护**。
 * 若调度器因为任何原因卡住, 靠 HAL_GetTick() 的墙钟超时就成了唯一
 * 防线, 而那正是最不可靠的一层。放在 ISR 里的保护不依赖任何人。
 */
bool Homing_IsrTick(uint8_t axis);

#endif /* __HOMING_H */
