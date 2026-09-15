/**
 * @file    include.h
 * @brief   全局头文件 — 所有应用模块的统一入口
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

/* ── 应用层模块 ── */
#include "Scheduler.h"
#include "control.h"
#include "trapezoid.h"        /* 梯形加减速 (原 math.h, 因遮蔽标准库而改名) */
#include "fixed_math.h"
#include "scurve_profile.h"

/* ── 硬件层模块 ──
 * 注意大小写: 文件名是 Serial.h / INPUT.h / OUTPUT.h / PVD.h。
 * Windows 文件系统不区分大小写, 写错也能过; Linux (交叉编译 CI) 会直接
 * 报找不到头文件。这里按真实文件名书写。 */
#include "H_Tmc2209.h"
#include "Serial.h"
#include "INPUT.h"
#include "OUTPUT.h"
#include "PVD.h"

/* ── 应用层: 回零 ──
 * 放在 H_Tmc2209.h 之后, 因为它依赖 MotorStruct / MOTOR_COUNT。 */
#include "homing.h"

/* ── 硬件映射数组 (定义在 include.c) ── */

extern TIM_HandleTypeDef *motor_tim[];
extern uint32_t motor_channel[];
extern GPIO_TypeDef *en_ports[];
extern uint16_t en_pins[];
extern GPIO_TypeDef *dir_port[];
extern uint16_t dir_pins[];
extern GPIO_TypeDef *input_ports[];
extern uint16_t input_pins[];
extern GPIO_TypeDef *output_ports[];
extern uint16_t output_pins[];

#endif /* _INCLUDE_H */
