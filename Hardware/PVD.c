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

    /* 仅上升沿：电压跌落才停机，回升不触发。 */
    sConfigPVD.PVDLevel = PWR_PVDLEVEL_0;
    sConfigPVD.Mode = PWR_PVD_MODE_IT_RISING;
    HAL_PWR_ConfigPVD(&sConfigPVD);

    /* Enable the PVD Output */
    HAL_PWR_EnablePVD();
}

void HAL_PWR_PVDCallback(void)
{
    /* 先停机再进待机，避免掉电过程中电机继续走步。 */
    Motor_EmergencyStop();

    /* 2. 清除唤醒标志再进待机，否则可能被上一轮的 WUF 立即唤醒 */
    __HAL_PWR_CLEAR_FLAG(PWR_FLAG_WU);
    HAL_PWR_EnterSTANDBYMode(); //进入待机模式
}
