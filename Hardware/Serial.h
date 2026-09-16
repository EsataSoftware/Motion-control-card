#ifndef __SERIAL_H
#define __SERIAL_H

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>

/* v1 帧: FF | CMD | DATA[0..N-1] | FE
 * 缓冲 [0]=CMD，容量 10 = 1 CMD + 9 DATA。
 * 陷阱:
 *   1) payload 里的 0xFE 会提前截断帧，大范围参数不能走串口。
 *   2) 帧内只收到 1 字节时 0xFE 当数据，故所有指令必须带 ≥1 字节 DATA。
 */

#define SERIAL_FRAME_HEAD   0xFFu
#define SERIAL_FRAME_TAIL   0xFEu

#define SERIAL_RX_BUF_SIZE  10u
#define SERIAL_RX_DATA_MAX  (SERIAL_RX_BUF_SIZE - 1u)

typedef struct
{
    uint8_t buf[SERIAL_RX_BUF_SIZE];
    uint8_t len;
    uint8_t state;      /* 0=等帧头, 1=帧内 */
    uint8_t overflow;
} SerialParser;

typedef enum
{
    SERIAL_FEED_NONE  = 0,
    SERIAL_FEED_FRAME = 1,
    SERIAL_FEED_DROP  = 2
} SerialFeedResult;

SerialFeedResult SerialParser_Feed(SerialParser *p, uint8_t byte);

#define LINK_WATCHDOG_ENABLE    1
#define LINK_WATCHDOG_MS        2000u

#define LINK_ERR_NONE           0x00u
#define LINK_ERR_TIMEOUT        0x01u
#define LINK_ERR_RX_OVERFLOW    0x02u
#define LINK_ERR_HOMING_BUSY    0x04u

void Serial_Init(void);
void Serial3_SendByte(uint8_t Byte);
void Serial3_SendArray(uint8_t *Array, uint16_t Length);
void Serial3_SendString(char *String);
void Serial3_SendNumber(uint32_t Number, uint8_t Length);
void Serial3_Printf(char *format, ...);

uint8_t Serial3_GetFrame(uint8_t *cmd, uint8_t *buf, uint8_t buf_size);

void     Link_NotifyFrame(void);
uint32_t Link_GetLastRxMs(void);
uint8_t  Link_GetError(void);
void     Link_ClearError(void);
void     Link_SetError(uint8_t bits);
void     LinkWatchdog_Tick(void);

#endif /* __SERIAL_H */
