#ifndef __H_TMC2209_H__
#define __H_TMC2209_H__

#include "gpio.h"
#include "trapezoid.h"
#include "scurve_profile.h"

typedef enum
{
    Constant_speed = 1, // 恒速模式
    Constant_step = 2,  // 定步模式
    STOP_mode = 3,      // 停止模式
    SCurve_step = 4     // S 曲线定步模式
} MotorMode;

typedef enum
{
    PROFILE_TRAPEZOID = 0,  // 梯形加减速 (原算法)
    PROFILE_SCURVE   = 1    // 七段 S 曲线 (新算法)
} ProfileType;

typedef struct
{
    uint8_t  mode;
    uint8_t  en;
    GPIO_PinState dir;
    uint16_t hz;            // 当前速度 (steps/s)
    uint16_t current_step;
    uint16_t target_step;
    uint16_t arr;            // 定时器自动重装值

    /* ── 逻辑位置 (steps, 带符号) ──
     * 由 ISR 在每个脉冲上累加: 正向 +1, 反向 -1。
     * 与 current_step 的区别: current_step 是"本段已走多少步",
     * 走完一段就被清零; abs_pos 是**累计位置**, 跨段保留, 回零时归零。
     * 没有它, "回到零点"就只是个动作, 没有任何可查询的结果。 */
    int32_t  abs_pos;

    /* ── 梯形 profile (兼容旧接口) ── */
    MotionStep steps;
    TrapezoidVelocity velocity;

    /* ── S 曲线 profile ── */
    ProfileType profile_type;    // 当前使用的曲线类型
    SCurveConfig scurve_cfg;     // S 曲线配置参数
    SCurvePlan  scurve_plan;     // S 曲线预计算结果
    SCurveState scurve_state;    // S 曲线运行时状态
} MotorStruct;

// 外部声明全局数组
extern MotorStruct Motor[];        // 轴运行时状态, 定义在 H_Tmc2209.c
extern GPIO_TypeDef *en_ports[];
extern uint16_t en_pins[];
extern GPIO_TypeDef *dir_port[];
extern uint16_t dir_pins[];
extern TIM_HandleTypeDef *motor_tim[];
extern uint32_t motor_channel[];

// 如果未定义 MOTOR_COUNT，则定义为 6
#ifndef MOTOR_COUNT
#define MOTOR_COUNT 6
#endif

// 定时器计数频率：72 MHz 主频 / 预分频 72 = 1 MHz（即 1 个计数 = 1 µs）
// 详见 Core/Src/tim.c 中各定时器的 Prescaler = 72-1
#define TIMER_CLK_HZ 1000000u

// STEP 脉冲的 PWM 占空比（百分比）
// STEP 是边沿触发信号，TMC2209 只认上升沿，占空比不影响电机行为；
// 取 50% 是为了让高低电平时间都远大于驱动器要求的最小脉宽。
#define PWM_DUTY_PERCENT 50u

void stepper_init(MotorStruct *Motor, uint16_t v_start, uint16_t v_max, uint16_t acc, uint16_t steps);

void Motor_Set(uint8_t num, uint8_t mode, GPIO_PinState dir, uint16_t hz, uint16_t vstart, uint16_t vmax, uint16_t acc);
void Motor_SetSpeed(uint8_t num);

uint16_t Motor_GetStep(uint8_t num);

/* 只停脉冲输出, 不改 mode/en/abs_pos。
 * 给回零用: 撞到限位时要立刻停脉冲, 但"轴仍然在回零流程中"这个事实
 * 必须保留, 由状态机决定下一步。 */
void Motor_StopPulse(uint8_t num);

/* 停脉冲 + 关驱动器使能 (会真正驱动 EN 引脚, 不只是改软件状态)。
 * 给回零出错/中止用。 */
void Motor_Disable(uint8_t num);

/* ── 运动完成事件 ──
 * ISR 在"定步走完"或"S 曲线结束"时置位。
 * 回零状态机靠它判断 PULLOFF 段是否走完 —— 那一段不能用限位判断,
 * 因为脱离动作开始时开关还压着。 */
bool Motor_TakeDoneFlag(uint8_t num);   /* 读取并清除 */
void Motor_ClearDoneFlag(uint8_t num);

/* 是否有任意轴仍在运动 (恒速 / 定步 / S 曲线)。
 * 链路看门狗用它来区分"空闲"与"应该停机" —— 空闲时主机不发指令是正常的。 */
bool Motor_AnyRunning(void);

/* 紧急停机: 停止全部轴脉冲输出并关闭驱动器使能 (中断上下文安全) */
void Motor_EmergencyStop(void);

#endif /* __H_TMC2209_H__ */