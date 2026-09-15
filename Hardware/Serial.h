#ifndef __SERIAL_H
#define __SERIAL_H

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>

/* ══════════════════════════════════════════════════════════════════
 *  v1 帧格式  ——  本轮冻结, 不做任何字节级改动
 *
 *      FF | CMD | DATA[0..N-1] | FE
 *
 *  接收缓冲的布局是 [0]=CMD, [1..]=DATA, 所以容量 10 表示
 *  最多 1 字节 CMD + 9 字节 DATA。
 *
 *  ⚠ 两条必须知道的协议陷阱 (不是本代码引入的, 是协议本身如此):
 *
 *  1) payload 里出现 0xFE 会提前截断帧。
 *     因此 32 位步数这类几乎必然含 0xFE 的参数**不能走串口** ——
 *     回零行程等参数改为编译期配置表, 见 P3。
 *
 *  2) 帧内只收到 1 个字节时遇到 0xFE, 该 0xFE 被当作数据而非帧尾
 *     (原实现如此, 为兼容保留)。后果是 **"FF CMD FE" 这种零载荷帧
 *     永远不会结束**。所以: 所有指令, 包括新增的, 都必须携带
 *     ≥1 字节 DATA。新增零载荷指令前请先读这一段。
 * ══════════════════════════════════════════════════════════════════ */

#define SERIAL_FRAME_HEAD   0xFFu
#define SERIAL_FRAME_TAIL   0xFEu

#define SERIAL_RX_BUF_SIZE  10u                      /* CMD + 9 DATA */
#define SERIAL_RX_DATA_MAX  (SERIAL_RX_BUF_SIZE - 1u)

/* ══════════════════════════════════════════════════════════════════
 *  帧解析器 —— 纯函数, 不碰硬件、不碰全局
 *
 *  抽出来的目的有二:
 *    - 长度有上界, 永不越界写 (原来没有检查)
 *    - 可在 PC 上做穷举注入测试, 不需要硬件
 * ══════════════════════════════════════════════════════════════════ */

typedef struct
{
    uint8_t buf[SERIAL_RX_BUF_SIZE];  /* [0]=CMD, [1..]=DATA          */
    uint8_t len;                      /* 已收集字节数                 */
    uint8_t state;                    /* 0=等帧头, 1=帧内             */
    uint8_t overflow;                 /* 本帧是否已溢出               */
} SerialParser;

typedef enum
{
    SERIAL_FEED_NONE  = 0,   /* 还没成帧, 继续喂               */
    SERIAL_FEED_FRAME = 1,   /* 收到一个完整帧 (在 parser 里)  */
    SERIAL_FEED_DROP  = 2    /* 帧结束但被丢弃 (溢出/空帧)     */
} SerialFeedResult;

/**
 * SerialParser_Feed — 喂一个字节, 返回解析状态
 *
 * 语义刻意与原实现逐字节等价, 只增加了长度上界:
 *   - 0xFF 重置并开始新帧 (这也是半帧卡死时的重新同步点)
 *   - 帧内 0xFE 结束帧; 但若当前只收到 1 个字节则当作数据 (兼容原实现)
 *   - 超过缓冲容量的帧被标记溢出, 到帧尾时整帧丢弃
 *   - 空帧 (FF FE) 丢弃, 不产生携带残留数据的事件
 */
SerialFeedResult SerialParser_Feed(SerialParser *p, uint8_t byte);

/* ══════════════════════════════════════════════════════════════════
 *  链路看门狗
 *
 *  背景: 上位机 ──TCP──> 网口模块 ──串口──> USART3。
 *  TCP 断开时**单片机完全不知情**, 电机会按最后一条指令跑到行程终点。
 *  这里用一个纯本地超时判断补上这个缺口 —— 不改任何帧格式。
 * ══════════════════════════════════════════════════════════════════ */

/* 置 0 可整体关闭看门狗 (有些场景主机就是长时间不发指令) */
#define LINK_WATCHDOG_ENABLE    1

/* 无有效帧超过该时长且仍有轴在运动 → 紧急停机 */
#define LINK_WATCHDOG_MS        2000u

#define LINK_ERR_NONE           0x00u
#define LINK_ERR_TIMEOUT        0x01u   /* 看门狗触发过 */
#define LINK_ERR_RX_OVERFLOW    0x02u   /* 收到过超长/空帧 */
#define LINK_ERR_HOMING_BUSY    0x04u   /* 回零期间收到运动指令, 已拒绝 */

/* ══════════════════════════════════════════════════════════════════
 *  API
 * ══════════════════════════════════════════════════════════════════ */

void Serial_Init(void);
void Serial3_SendByte(uint8_t Byte);
void Serial3_SendArray(uint8_t *Array, uint16_t Length);
void Serial3_SendString(char *String);
void Serial3_SendNumber(uint32_t Number, uint8_t Length);
void Serial3_Printf(char *format, ...);

/**
 * Serial3_GetFrame — 原子地取出一整帧
 *
 * 参 数：cmd      输出, 帧的指令码
 * 参 数：buf      输出, 帧的 DATA
 * 参 数：buf_size buf 的容量
 * 返回 值：实际拷贝的 DATA 字节数；0 表示当前没有新帧
 *
 * **必须用这个函数而不是分两步取 CMD 和 DATA。**
 * 原实现是 `Serial3_GetRxData()` 取 CMD、再 `Serial3_GetRxPacket()` 取
 * DATA, 两次调用之间若有新帧到达, 会得到"A 帧的 CMD + B 帧的 DATA"
 * 这种拼接结果 —— 拿错误的参数去驱动电机是撞机隐患。
 *
 * 拷贝在临界区内完成 (约十余字节), 与 control.c 里读步数快照的
 * 做法一致。
 *
 * ⚠ 调用方**必须**把返回值与自己期望的长度比对, 不足即丢弃该指令。
 *   原实现无条件拷贝, 短帧时会读到上一帧的残留数据。
 */
uint8_t Serial3_GetFrame(uint8_t *cmd, uint8_t *buf, uint8_t buf_size);

/* ── 链路看门狗 ── */

/** 每收到一个完整帧时由接收路径调用 (内部使用) */
void    Link_NotifyFrame(void);

/** 上一次收到有效帧的时刻 (HAL_GetTick 单位) */
uint32_t Link_GetLastRxMs(void);

/** 链路错误位 (LINK_ERR_*) */
uint8_t Link_GetError(void);

/** 清除链路错误 (下一次收到有效帧也会自动清) */
void    Link_ClearError(void);

/** 置位指定的链路错误位 (LINK_ERR_*), 用于上报被拒绝的指令 */
void    Link_SetError(uint8_t bits);

/** 链路看门狗轮询 —— 在 1 kHz 任务里调用 */
void    LinkWatchdog_Tick(void);

#endif /* __SERIAL_H */
