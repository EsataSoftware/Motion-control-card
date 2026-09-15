#include "include.h"
#include "usart.h"
#include <stdio.h>
#include <stdarg.h>

/* ══════════════════════════════════════════════════════════════════
 *  接收状态 (本文件私有)
 * ══════════════════════════════════════════════════════════════════ */

static SerialParser      s_parser;         /* 帧解析器                */
static volatile uint8_t  s_rx_ready;       /* 有完整帧待取            */

uint8_t Serial3_RxData;                    /* DMA 落点, 每次 1 字节   */

/* ── 链路看门狗状态 ── */
static volatile uint32_t s_link_last_rx_ms;
static volatile uint8_t  s_link_err;

/* ══════════════════════════════════════════════════════════════════
 *  帧解析器 (纯函数)
 * ══════════════════════════════════════════════════════════════════ */

SerialFeedResult SerialParser_Feed(SerialParser *p, uint8_t byte)
{
    /* ── 帧头: 重置并开始新帧 ──
     * 这里**总是**重置 len, 即使原本已在帧内。这是刻意的:
     * 半帧卡死 (例如网口模块重连切断了字节流) 时, 下一个 0xFF
     * 就是重新同步点。原实现在这里不重置计数, 于是 len 会一直
     * 累加、越过 10 字节缓冲的边界写到相邻内存里。 */
    if (byte == SERIAL_FRAME_HEAD)
    {
        p->state    = 1;
        p->len      = 0;
        p->overflow = 0;
        return SERIAL_FEED_NONE;
    }

    /* 帧外的一切字节直接丢弃 */
    if (p->state != 1)
        return SERIAL_FEED_NONE;

    /* ── 帧尾 ── */
    if (byte == SERIAL_FRAME_TAIL)
    {
        /* 兼容原实现的特殊约定: 帧内只收到 1 个字节 (即只收到 CMD)
         * 时, 这个 0xFE 被当作**数据**而不是帧尾。
         * 后果是 "FF CMD FE" 这种零载荷帧不会结束 —— 见 Serial.h 陷阱 2。
         * 保留它是因为本轮协议冻结, 不能改变任何既有帧的解析结果。 */
        if (p->len == 1)
        {
            p->buf[p->len++] = byte;
            return SERIAL_FEED_NONE;
        }

        p->state = 0;

        /* 空帧 (FF FE) 或已溢出: 丢弃, 不产生携带残留数据的事件 */
        if (p->len == 0 || p->overflow)
        {
            p->len      = 0;
            p->overflow = 0;
            return SERIAL_FEED_DROP;
        }

        return SERIAL_FEED_FRAME;
    }

    /* ── 普通数据字节 ── */
    if (p->len >= SERIAL_RX_BUF_SIZE)
    {
        /* 满了。标记溢出但**不写** —— 继续吸收到帧尾再整帧丢弃,
         * 这样至少能保持与后续字节流的同步。 */
        p->overflow = 1;
        return SERIAL_FEED_NONE;
    }

    p->buf[p->len++] = byte;
    return SERIAL_FEED_NONE;
}

/* ══════════════════════════════════════════════════════════════════
 *  链路看门狗
 * ══════════════════════════════════════════════════════════════════ */

void Link_NotifyFrame(void)
{
    s_link_last_rx_ms = HAL_GetTick();

    /* 收到有效帧 → 清掉超时锁存, 恢复正常 */
    s_link_err &= (uint8_t)~LINK_ERR_TIMEOUT;
}

uint32_t Link_GetLastRxMs(void)
{
    return s_link_last_rx_ms;
}

uint8_t Link_GetError(void)
{
    return s_link_err;
}

void Link_ClearError(void)
{
    s_link_err = LINK_ERR_NONE;
}

void Link_SetError(uint8_t bits)
{
    s_link_err |= bits;
}

void LinkWatchdog_Tick(void)
{
#if LINK_WATCHDOG_ENABLE
    /* 已经触发过就不重复停机, 免得每毫秒刷一次 PWM 停止 */
    if (s_link_err & LINK_ERR_TIMEOUT)
        return;

    /* 没有轴在动就不管 —— 空闲时主机不发指令是完全正常的 */
    if (!Motor_AnyRunning())
        return;

    if ((uint32_t)(HAL_GetTick() - s_link_last_rx_ms) > LINK_WATCHDOG_MS)
    {
        Motor_EmergencyStop();
        s_link_err |= LINK_ERR_TIMEOUT;
    }
#endif
}

/* ══════════════════════════════════════════════════════════════════
 *  初始化
 * ══════════════════════════════════════════════════════════════════ */

void Serial_Init(void)
{
  /* 1. 停止DMA接收 */
  HAL_UART_DMAStop(&huart3);

  /* 2. 清除所有错误标志（防止因噪声、溢出等引发问题） */
  __HAL_UART_CLEAR_OREFLAG(&huart3); // 溢出错误
  __HAL_UART_CLEAR_NEFLAG(&huart3);  // 噪声错误
  __HAL_UART_CLEAR_FEFLAG(&huart3);  // 帧错误
  __HAL_UART_CLEAR_PEFLAG(&huart3);  // 奇偶校验错误

  /* 3. 读取并丢弃残留数据（如果有） */
  while (__HAL_UART_GET_FLAG(&huart3, UART_FLAG_RXNE))
  {
    volatile uint8_t temp = (uint8_t)(huart3.Instance->DR);
  }

  s_parser.len      = 0;
  s_parser.state    = 0;
  s_parser.overflow = 0;
  s_rx_ready        = 0;
  s_link_err        = LINK_ERR_NONE;

  /* 看门狗从"现在"起算, 避免上电后立刻误触发 */
  s_link_last_rx_ms = HAL_GetTick();

  HAL_UART_Receive_DMA(&huart3, &Serial3_RxData, 1); // 重启DMA接收
}

/* ══════════════════════════════════════════════════════════════════
 *  发送
 * ══════════════════════════════════════════════════════════════════ */

/**
 * 函数：串口发送一个字节
 * 参 数：Byte 要发送的一个字节
 * 返回 值：无
 */
void Serial3_SendByte(uint8_t Byte)
{
  HAL_UART_Transmit(&huart3, &Byte, 1, HAL_MAX_DELAY); // 阻塞直到发送完成
}

/**
 * 函数：串口发送一个数组
 * 参 数：Array 要发送数组的首地址
 * 参 数：Length 要发送数组的长度
 * 返回 值：无
 */
void Serial3_SendArray(uint8_t *Array, uint16_t Length)
{
  HAL_UART_Transmit_DMA(&huart3, Array, Length); // 使用HAL库发送整个数组
}

/**
 * 函数：串口发送一个字符串
 * 参 数：String 要发送字符串的首地址
 * 返回 值：无
 */
void Serial3_SendString(char *String)
{
  HAL_UART_Transmit_DMA(&huart3, (uint8_t *)String, strlen(String)); // 使用HAL库发送字符串
}

/**
 * 函数：次方函数（内部使用）
 * 返回 值：返回值等于X的Y次方
 */
uint32_t Serial3_Pow(uint32_t X, uint32_t Y)
{
  uint32_t Result = 1; // 设置结果初值为1
  while (Y--)          // 执行Y次
  {
    Result *= X; // 将X累乘到结果
  }
  return Result;
}

/**
 * 函数：串口发送数字
 * 参 数：Number 要发送的数字，范围：0~4294967295
 * 参 数：Length 要发送数字的长度，范围：0~10
 * 返回 值：无
 */
void Serial3_SendNumber(uint32_t Number, uint8_t Length)
{
  uint8_t i;
  for (i = 0; i < Length; i++) // 根据数字长度遍历数字的每一位
  {
    Serial3_SendByte(Number / Serial3_Pow(10, Length - i - 1) % 10 + '0'); // 依次调用Serial_SendByte发送每位数字
  }
}

/**
 * 函数：使用printf需要重定向的底层函数
 * 参 数：保持原始格式即可，无需变动
 * 返回 值：保持原始格式即可，无需变动
 */
int fputc3(int ch, FILE *f)
{
  Serial3_SendByte(ch); // 将printf的底层重定向到自己的发送字节函数
  return ch;
}

/**
 * 函数：自己封装的printf函数
 * 参 数：format 格式化字符串
 * 参 数：... 可变的参数列表
 * 返回 值：无
 */
void Serial3_Printf(char *format, ...)
{
  char String[100];              // 定义字符数组
  va_list arg;                   // 定义可变参数列表数据类型的变量arg
  va_start(arg, format);         // 从format开始，接收参数列表到arg变量
  vsprintf(String, format, arg); // 使用vsprintf打印格式化字符串和参数列表到字符数组中
  va_end(arg);                   // 结束变量arg
  Serial3_SendString(String);    // 串口发送字符数组（字符串）
}

/* ══════════════════════════════════════════════════════════════════
 *  接收
 * ══════════════════════════════════════════════════════════════════ */

/**
 * 函数：原子地取出一整帧
 * 参 数：cmd      输出, 帧的指令码
 * 参 数：buf      输出, 帧的 DATA
 * 参 数：buf_size buf 的容量
 * 返回 值：实际拷贝的 DATA 字节数；0 表示当前没有新帧
 *
 * 见 Serial.h 中关于"为什么不能分两步取 CMD 和 DATA"的说明。
 */
uint8_t Serial3_GetFrame(uint8_t *cmd, uint8_t *buf, uint8_t buf_size)
{
  uint8_t len, n, i;

  if (!s_rx_ready)
    return 0;

  /* ── 临界区 ──
   * 必须让 CMD 与 DATA 来自同一帧。若在此期间 ISR 又收到一帧,
   * 它只会把 s_rx_ready 重新置 1 (新数据留下, 下次再取),
   * 不会破坏本次已拷贝出去的内容。 */
  __disable_irq();
  s_rx_ready = 0;

  *cmd = s_parser.buf[0];
  len  = (s_parser.len > 0u) ? (uint8_t)(s_parser.len - 1u) : 0u;
  n    = (len < buf_size) ? len : buf_size;

  for (i = 0; i < n; i++)
  {
    buf[i] = s_parser.buf[i + 1u];
  }
  __enable_irq();

  return n;
}

/**
 * 函数：USART接收中断回调函数
 *
 * 只做两件事: 把字节喂给解析器、重启 DMA。
 * 不在 ISR 里做任何业务判断, 那些留给 1 kHz 的 Command_Control()。
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART3) // 确保是USART3的中断
  {
    SerialFeedResult r = SerialParser_Feed(&s_parser, Serial3_RxData);

    if (r == SERIAL_FEED_FRAME)
    {
      /* 只置标志。DATA 留在 s_parser.buf 里, 由 Serial3_GetFrame()
       * 在临界区内连同 CMD 一起拷走。 */
      s_rx_ready = 1;
      Link_NotifyFrame();
    }
    else if (r == SERIAL_FEED_DROP)
    {
      s_link_err |= LINK_ERR_RX_OVERFLOW;
    }

    HAL_UART_Receive_DMA(&huart3, &Serial3_RxData, 1); // 重新启动接收
  }

  if (huart->Instance == UART5) // 确保是UART5的中断
  {
    // 串口留给串口屏
  }
}
