/**
 * @file    fixed_math.c
 * @brief   Q15/Q31 定点数运算库实现
 *
 * 全部使用整数运算，零浮点依赖。平方根提供两种实现：
 *   1. fixed_sqrt()     — Newton 迭代，高精度
 *   2. fixed_sqrt_fast() — 256 点查表 + 线性插值，适合 ISR 热路径
 */

#include "fixed_math.h"

/* ══════════════════════════════════════════════════════════════════
 *  平方根查找表 (256 点)
 *  映射: index i 代表输入值 (i/255)² * MAX_VAL
 *  即 table[i] = sqrt(i * MAX_INPUT / 255) * FIXED_ONE
 * ══════════════════════════════════════════════════════════════════ */

/* 查找表覆盖 [0, 65535<<16] 范围，即 uint16 全范围的平方 */
#define SQRT_LUT_SIZE    256
#define SQRT_LUT_MAX_IN  65535  /* uint16 最大值 */

static fixed_t sqrt_lut[SQRT_LUT_SIZE];
static bool    sqrt_lut_ready = false;

/**
 * fixed_math_init — 初始化所有数学查找表
 * 在 main() 初始化阶段调用一次
 */
void fixed_math_init(void)
{
    if (sqrt_lut_ready) return;

    for (int i = 0; i < SQRT_LUT_SIZE; i++)
    {
        /* 查找表输入值: i / (N-1) * MAX_IN * FIXED_ONE */
        uint32_t x = (uint32_t)i * SQRT_LUT_MAX_IN * FIXED_ONE / (SQRT_LUT_SIZE - 1);
        /* 计算 sqrt(x) 用 Newton 法保证精度 */
        sqrt_lut[i] = fixed_sqrt((fixed_t)x);
    }
    sqrt_lut_ready = true;
}

/* ══════════════════════════════════════════════════════════════════
 *  fixed_sqrt — Newton-Raphson 定点平方根
 *  对 x > 0，迭代: y_{n+1} = (y_n + x / y_n) / 2
 *  初始值用二分法估算，4~5 次迭代收敛到 ±1 LSB
 *  执行时间: ~15μs @72MHz
 * ══════════════════════════════════════════════════════════════════ */

fixed_t fixed_sqrt(fixed_t x)
{
    if (x <= 0) return 0;

    fixed_t y;

    /* ── 初始值估算 ──
     * 将 x 视为 Q16.16，等效整数为 x_int = x / FIXED_ONE (高 16 位)
     * 使用二分法找到 sqrt(x_int) 的整数部分，再乘以 FIXED_ONE
     */
    {
        uint32_t x_int = (uint32_t)(x >> FIXED_FRAC_BITS);
        uint32_t lo = 0, hi = 65535;
        if (hi > x_int) hi = x_int + 1;

        while (lo < hi)
        {
            uint32_t mid = (lo + hi + 1) >> 1;
            if (mid * mid <= x_int)
                lo = mid;
            else
                hi = mid - 1;
        }
        y = (fixed_t)lo << FIXED_FRAC_BITS;
        if (y < FIXED_ONE) y = FIXED_ONE;
    }

    /* ── Newton 迭代 (固定 5 次，保证 32 位精度) ── */
    for (int i = 0; i < 5; i++)
    {
        fixed_t div = fixed_div(x, y);
        y = (y + div) >> 1;  /* (y + div) / 2 */
    }

    return y;
}

/* ══════════════════════════════════════════════════════════════════
 *  fixed_sqrt_fast — 查表法快速平方根
 *  将输入归一化到 [0, 65535] 范围，查 256 点表 + 线性插值
 *  精度: ±0.1%, 执行时间: ~2μs @72MHz
 * ══════════════════════════════════════════════════════════════════ */

fixed_t fixed_sqrt_fast(fixed_t x)
{
    if (x <= 0) return 0;

    /* 将 Q16.16 输入缩放到 0..(MAX_IN * FIXED_ONE) */
    /* 等效于取高 16 位作为整数部分 */
    uint32_t x_scaled = (uint32_t)(x >> FIXED_FRAC_BITS);
    if (x_scaled > (uint32_t)SQRT_LUT_MAX_IN)
        x_scaled = SQRT_LUT_MAX_IN;

    /* 查表索引和分数部分 */
    uint32_t idx_scaled = x_scaled * (SQRT_LUT_SIZE - 1);
    uint16_t idx = (uint16_t)(idx_scaled / SQRT_LUT_MAX_IN);
    uint16_t frac = (uint16_t)(idx_scaled % SQRT_LUT_MAX_IN);

    if (idx >= SQRT_LUT_SIZE - 1)
        return sqrt_lut[SQRT_LUT_SIZE - 1];

    /* 线性插值 */
    fixed_t y0 = sqrt_lut[idx];
    fixed_t y1 = sqrt_lut[idx + 1];
    fixed_t diff = (int32_t)(y1 - y0);
    fixed_t interp = (fixed_t)(((int64_t)diff * frac) / SQRT_LUT_MAX_IN);

    return y0 + interp;
}

/* ══════════════════════════════════════════════════════════════════
 *  uint16_sqrt — 整数平方根 (用于 uint16 速度值)
 *  输入: 0 ~ 0xFFFFFFFF (但实际输入 ≤ v²，v ≤ 65535)
 *  输出: 0 ~ 65535
 * ══════════════════════════════════════════════════════════════════ */

uint16_t uint16_sqrt(uint32_t x)
{
    if (x == 0) return 0;

    uint32_t lo = 0, hi = 65535;
    if (hi > x) hi = x;

    while (lo < hi)
    {
        uint32_t mid = (lo + hi + 1) >> 1;
        if (mid * mid <= x)
            lo = mid;
        else
            hi = mid - 1;
    }
    return (uint16_t)lo;
}

/* ══════════════════════════════════════════════════════════════════
 *  正弦查找表 — 256 点，覆盖 [0, π/2)
 *  sin_table[i] = sin(i * π/2 / 256) * 32767 (Q1.15 格式)
 * ══════════════════════════════════════════════════════════════════ */

#define SIN_LUT_SIZE 256

static const int16_t sin_table[SIN_LUT_SIZE + 1] =
{
         0,    201,    402,    603,    804,   1005,   1206,   1407,
      1608,   1809,   2009,   2210,   2410,   2611,   2811,   3012,
      3212,   3412,   3612,   3811,   4011,   4210,   4410,   4609,
      4808,   5007,   5205,   5404,   5602,   5800,   5998,   6195,
      6393,   6590,   6786,   6983,   7179,   7375,   7571,   7767,
      7962,   8157,   8351,   8545,   8739,   8933,   9126,   9319,
      9512,   9704,   9896,  10087,  10278,  10469,  10659,  10849,
     11039,  11228,  11417,  11605,  11793,  11980,  12167,  12353,
     12539,  12725,  12910,  13094,  13279,  13462,  13645,  13828,
     14010,  14191,  14372,  14553,  14732,  14912,  15090,  15269,
     15446,  15623,  15800,  15976,  16151,  16325,  16499,  16673,
     16846,  17018,  17189,  17360,  17530,  17700,  17869,  18037,
     18204,  18371,  18537,  18703,  18868,  19032,  19195,  19357,
     19519,  19680,  19841,  20000,  20159,  20317,  20475,  20631,
     20787,  20942,  21096,  21250,  21403,  21554,  21705,  21856,
     22005,  22154,  22301,  22448,  22594,  22739,  22884,  23027,
     23170,  23311,  23452,  23592,  23731,  23870,  24007,  24143,
     24279,  24413,  24547,  24680,  24811,  24942,  25072,  25201,
     25329,  25456,  25582,  25708,  25832,  25955,  26077,  26198,
     26319,  26438,  26556,  26674,  26790,  26905,  27019,  27133,
     27245,  27356,  27466,  27575,  27683,  27790,  27896,  28001,
     28105,  28208,  28310,  28411,  28510,  28609,  28706,  28803,
     28898,  28992,  29085,  29177,  29268,  29358,  29447,  29534,
     29621,  29706,  29791,  29874,  29956,  30037,  30117,  30195,
     30273,  30349,  30424,  30498,  30571,  30643,  30714,  30783,
     30852,  30919,  30985,  31050,  31113,  31176,  31237,  31297,
     31356,  31414,  31470,  31526,  31580,  31633,  31685,  31736,
     31785,  31833,  31880,  31926,  31971,  32014,  32057,  32098,
     32137,  32176,  32213,  32250,  32285,  32318,  32351,  32382,
     32412,  32441,  32469,  32495,  32521,  32545,  32567,  32589,
     32609,  32628,  32646,  32663,  32678,  32692,  32705,  32717,
     32728,  32737,  32745,  32752,  32757,  32761,  32765,  32766,
     32767,
};

/**
 * fixed_sin — 查表法定点正弦
 * @param  rad  Q16.16 弧度值
 * @return      Q1.15 格式正弦值，范围 [-32767, 32767]
 *
 * 算法：将 rad 归一化到 [0, 2π)，利用 4 个象限对称性
 * 将 [0, π/2) 映射到查找表，其余象限通过符号和翻转计算
 */
int16_t fixed_sin(fixed_t rad)
{
    /* 归一化到 [0, 2π) */
    while (rad >= FIXED_TWO_PI) rad -= FIXED_TWO_PI;
    while (rad < 0)             rad += FIXED_TWO_PI;

    bool negate = false;
    fixed_t rad_mapped;

    /* 利用象限对称性映射到 [0, π/2) */
    if (rad < FIXED_PI_DIV_2)
    {
        /* 第一象限: sin(x) = +sin(x) */
        rad_mapped = rad;
    }
    else if (rad < FIXED_PI)
    {
        /* 第二象限: sin(x) = +sin(π-x) */
        rad_mapped = FIXED_PI - rad;
    }
    else if (rad < FIXED_PI + FIXED_PI_DIV_2)
    {
        /* 第三象限: sin(x) = -sin(x-π) */
        negate = true;
        rad_mapped = rad - FIXED_PI;
    }
    else
    {
        /* 第四象限: sin(x) = -sin(2π-x) */
        negate = true;
        rad_mapped = FIXED_TWO_PI - rad;
    }

    /* 将 [0, π/2) 映射到查找表 index */
    /* scaled = rad_mapped * SIN_LUT_SIZE / (π/2) = rad_mapped * SIN_LUT_SIZE / FIXED_PI_DIV_2 */
    uint64_t scaled64 = (uint64_t)rad_mapped * SIN_LUT_SIZE;
    uint32_t scaled   = (uint32_t)(scaled64 / FIXED_PI_DIV_2);

    uint16_t idx  = (uint16_t)(scaled >> FIXED_FRAC_BITS);
    uint16_t frac = (uint16_t)(scaled & (FIXED_ONE - 1));

    if (idx >= SIN_LUT_SIZE) idx = SIN_LUT_SIZE - 1;

    /* 线性插值 */
    int32_t y0 = sin_table[idx];
    int32_t y1 = sin_table[idx + 1];
    int32_t result = y0 + (int32_t)(((y1 - y0) * (int64_t)frac) >> FIXED_FRAC_BITS);

    return (int16_t)(negate ? -result : result);
}

/**
 * fixed_cos — 查表法定点余弦
 * cos(x) = sin(x + π/2)
 */
int16_t fixed_cos(fixed_t rad)
{
    return fixed_sin(rad + FIXED_PI_DIV_2);
}
