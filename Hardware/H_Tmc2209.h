#ifndef __H_TMC2209_H__
#define __H_TMC2209_H__

#include "gpio.h"
#include "trapezoid.h"
#include "scurve_profile.h"

typedef enum
{
    Constant_speed = 1,
    Constant_step = 2,
    STOP_mode = 3,
    SCurve_step = 4
} MotorMode;

typedef enum
{
    PROFILE_TRAPEZOID = 0,
    PROFILE_SCURVE   = 1
} ProfileType;

typedef struct
{
    uint8_t  mode;
    uint8_t  en;
    GPIO_PinState dir;
    uint16_t hz;
    uint16_t current_step;
    uint16_t target_step;
    uint16_t arr;

    int32_t  abs_pos;            /* ISR 逐脉冲累加，回零时归零 */

    MotionStep steps;
    TrapezoidVelocity velocity;

    ProfileType profile_type;
    SCurveConfig scurve_cfg;
    SCurvePlan  scurve_plan;
    SCurveState scurve_state;
} MotorStruct;

extern MotorStruct Motor[];
extern GPIO_TypeDef *en_ports[];
extern uint16_t en_pins[];
extern GPIO_TypeDef *dir_port[];
extern uint16_t dir_pins[];
extern TIM_HandleTypeDef *motor_tim[];
extern uint32_t motor_channel[];

#ifndef MOTOR_COUNT
#define MOTOR_COUNT 6
#endif

#define TIMER_CLK_HZ 1000000u    /* 72 MHz / 72，1 count = 1 µs */
#define PWM_DUTY_PERCENT 50u     /* STEP 边沿触发，占空比不影响电机 */

void stepper_init(MotorStruct *Motor, uint16_t v_start, uint16_t v_max, uint16_t acc, uint16_t steps);

void Motor_Set(uint8_t num, uint8_t mode, GPIO_PinState dir, uint16_t hz, uint16_t vstart, uint16_t vmax, uint16_t acc);
void Motor_SetSpeed(uint8_t num);

uint16_t Motor_GetStep(uint8_t num);

void Motor_StopPulse(uint8_t num);   /* 只停脉冲，不改 mode/en/abs_pos */
void Motor_Disable(uint8_t num);     /* 停脉冲并关 EN 引脚 */

bool Motor_TakeDoneFlag(uint8_t num);
void Motor_ClearDoneFlag(uint8_t num);

bool Motor_AnyRunning(void);
void Motor_EmergencyStop(void);

#endif /* __H_TMC2209_H__ */
