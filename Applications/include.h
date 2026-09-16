/**
 * @file    include.h
 * @brief   全局头文件
 */

#ifndef _INCLUDE_H
#define _INCLUDE_H

#include "stm32f1xx_hal.h"
#include "stm32f1xx_hal_tim.h"
#include "main.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

#include "Scheduler.h"
#include "control.h"
#include "trapezoid.h"
#include "fixed_math.h"
#include "scurve_profile.h"
#include "dwt_profiler.h"

#include "H_Tmc2209.h"
#include "Serial.h"
#include "INPUT.h"
#include "OUTPUT.h"
#include "PVD.h"

#include "homing.h"
#include "planner.h"
#include "step_gen.h"

extern TIM_HandleTypeDef *motor_tim[];
extern uint32_t motor_channel[];
extern GPIO_TypeDef *en_ports[];
extern uint16_t en_pins[];
extern GPIO_TypeDef *dir_port[];
extern uint16_t dir_pins[];
extern GPIO_TypeDef *step_ports[];
extern uint16_t step_pins[];
extern GPIO_TypeDef *input_ports[];
extern uint16_t input_pins[];
extern GPIO_TypeDef *output_ports[];
extern uint16_t output_pins[];

#endif /* _INCLUDE_H */
