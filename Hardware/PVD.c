#include "pvd.h"

PWR_PVDTypeDef sConfigPVD;

/**
 * @brief  Configures the PVD resources.
 * @param  None
 * @retval None
 */
void PVD_Config(void)
{
    /*##-1- Enable Power Clock #################################################*/
    __HAL_RCC_PWR_CLK_ENABLE();

    /*##-2- Configure the NVIC for PVD #########################################*/
    HAL_NVIC_SetPriority(PVD_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(PVD_IRQn);

    /* PVD 输出在 VDD 低于阈值时为高电平：
     *   RISING  = 电压跌落过阈值 → 掉电，需要保护
     *   FALLING = 电压回升过阈值 → 电源恢复，不应触发停机
     * 原配置为 RISING_FALLING，电源抖动一次即进入待机，属于误触发。 */
    sConfigPVD.PVDLevel = PWR_PVDLEVEL_0;
    sConfigPVD.Mode = PWR_PVD_MODE_IT_RISING;
    HAL_PWR_ConfigPVD(&sConfigPVD);

    /* Enable the PVD Output */
    HAL_PWR_EnablePVD();
}

/** PVD (Programmable Votage Detector) ,即可编程电压监测器，PVD中断回调，在这个函数中添加自己需要的断电时处理的内容
 * @brief  PWR PVD interrupt callback
 * @retval None
 *
 * 掉电时序: 检测到欠压 → 立即停止全部运动 → 关闭驱动器 → 进入待机。
 * 注意掉电后可用时间极短 (取决于母线电容)，故此处只做无阻塞操作。
 */
void HAL_PWR_PVDCallback(void)
{
    /* 1. 先停机: 原实现直接进待机，电机仍在脉冲输出、驱动器仍使能，
     *    负载会带速滑行，存在机械与安全风险。 */
    Motor_EmergencyStop();

    /* 2. 清除唤醒标志再进待机，否则可能被上一轮的 WUF 立即唤醒 */
    __HAL_PWR_CLEAR_FLAG(PWR_FLAG_WU);
    HAL_PWR_EnterSTANDBYMode(); //进入待机模式
}
