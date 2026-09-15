#include "include.h"

uint8_t Read_INPUT(uint8_t num)
{

    return HAL_GPIO_ReadPin(input_ports[num], input_pins[num]);
}
/**
 * Send_INPUT — 主动上报 8 路输入状态
 *
 * ⚠⚠ 已知协议缺陷, 尚未修复 (需要改帧格式或改回报语义, 见 README)
 *
 *     上报帧:  FF | STATE | FE
 *     指令帧:  FF | CMD   | DATA... | FE
 *
 * 两者同构。当 STATE == 0x01 (即只有输入 1 为高) 时, 上位机会把这条
 * 上报**解析成一条 0x01 电机控制指令**。因为 0x01 只期望 1 字节 DATA,
 * 所以 "FF 01 FE" 正好构成它眼里的完整帧。
 *
 * 触发条件很常见: 8 路输入里只有 bit0 为高。任何一路输入单独闭合都
 * 可能撞上。
 *
 * 为什么现在不能顺手修掉:
 *   - 给上报加长度/类型字节 = 改帧格式, 本轮协议冻结
 *   - 把 STATE 加上偏移 (如 +0x80) = 改回报语义, 上位机要同步改
 *
 * 因此本函数**保持不变**, 并把这条缺陷记录为下一轮协议重构的首条论据。
 * 上位机侧的规避办法: 收到 FF xx FE 时, 若 xx 落在已知 CMD 集合
 * {01,02,03,10,11,20,21,22} 内, 需结合"最近是否发出过该指令"来判断,
 * 或干脆只在轮询模式下忽略主动上报。
 */
uint8_t Send_INPUT(void)
{
    uint16_t Input_num = 0x00;

    for (uint8_t i = 8; i > 0; i--)
    {
        Input_num = (Input_num << 1) | Read_INPUT(i);//十六进制数据按位或
    }
    Serial3_SendByte(0xFF);//数据包头校验
    Serial3_SendByte(Input_num); // 发送八位输入的引脚状态
    Serial3_SendByte(0xFE);//包尾校验
}
