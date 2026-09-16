/**
 * @file    homing.h
 * @brief   回零 — 两级寻位状态机
 *
 * IDLE → [PRE_PULLOFF] → SEEK_FAST → PULLOFF → SEEK_SLOW → SET_ZERO → DONE
 * 参数走 homing.c 配置表：v1 协议 payload 遇 0xFE 会截断，32 位步数不能走串口。
 */

#ifndef __HOMING_H
#define __HOMING_H

#include <stdint.h>
#include <stdbool.h>
#include "H_Tmc2209.h"

typedef enum
{
    HOME_IDLE = 0,
    HOME_PRE_PULLOFF,   /* 启动时已压限位，先反方向脱离 */
    HOME_SEEK_FAST,
    HOME_PULLOFF,
    HOME_SEEK_SLOW,
    HOME_SET_ZERO,
    HOME_DONE,
    HOME_ERROR
} HomingState;

#define HOME_ERR_NONE        0x00u
#define HOME_ERR_TIMEOUT     0x01u
#define HOME_ERR_MAX_STEPS   0x02u
#define HOME_ERR_STUCK       0x03u
#define HOME_ERR_BAD_AXIS    0x04u
#define HOME_ERR_BUSY        0x05u
#define HOME_ERR_BAD_CONFIG  0x06u

#define HOME_EV_NONE         0x00u
#define HOME_EV_LIMIT        0x01u
#define HOME_EV_TRAVEL       0x02u

typedef struct
{
    uint8_t  state;         /* HomingState；1 kHz 写，ISR 只读 */
    uint8_t  err;
    uint8_t  check_limit;   /* ISR 是否检查限位 */
    uint8_t  event;         /* ISR 写，1 kHz 读并清 */
    uint32_t trav_steps;    /* ISR 累加 */
    uint32_t state_ms;
    uint32_t phase_limit;
} HomingRuntime;

extern HomingRuntime homing_rt[MOTOR_COUNT + 1];

void Homing_Init(void);
bool Homing_Start(uint8_t axis_mask);
void Homing_Abort(uint8_t axis_mask);
bool Homing_IsBusy(void);
bool Homing_IsAxisActive(uint8_t axis);
uint8_t Homing_GetState(uint8_t axis);
uint8_t Homing_GetError(uint8_t axis);
int32_t Homing_GetAbsPos(uint8_t axis);
void Homing_ResetAxis(uint8_t axis);
void Homing_Task_1kHz(void);
bool Homing_IsrTick(uint8_t axis);  /* true = 本拍已强制停脉冲 */

#endif /* __HOMING_H */
