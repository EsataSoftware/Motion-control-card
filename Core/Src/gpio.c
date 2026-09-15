/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    gpio.c
  * @brief   This file provides code for the configuration
  *          of all used GPIO pins.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "gpio.h"

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/*----------------------------------------------------------------------------*/
/* Configure GPIO                                                             */
/*----------------------------------------------------------------------------*/
/* USER CODE BEGIN 1 */

/* USER CODE END 1 */

/** Configure pins as
        * Analog
        * Input
        * Output
        * EVENT_OUT
        * EXTI
*/
void MX_GPIO_Init(void)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, OUTPUT8_Pin|OUTPUT7_Pin|OUTPUT1_Pin|DIR4OUT_Pin
                          |DIR2OUT_Pin|EN2OUT_Pin|DIR1OUT_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, OUTPUT6_Pin|OUTPUT5_Pin|DIR5OUT_Pin|EN5OUT_Pin
                          |OUTPUT4_Pin|OUTPUT3_Pin|OUTPUT2_Pin|EN1OUT_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, EN4OUT_Pin|DIR3OUT_Pin|EN3OUT_Pin|SCL_Pin
                          |SDA_Pin|DIR6OUT_Pin|EN6OUT_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : KEY2_Pin KEY1_Pin */
  GPIO_InitStruct.Pin = KEY2_Pin|KEY1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : OUTPUT8_Pin OUTPUT7_Pin OUTPUT1_Pin */
  GPIO_InitStruct.Pin = OUTPUT8_Pin|OUTPUT7_Pin|OUTPUT1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : OUTPUT6_Pin OUTPUT5_Pin OUTPUT4_Pin OUTPUT3_Pin
                           OUTPUT2_Pin */
  GPIO_InitStruct.Pin = OUTPUT6_Pin|OUTPUT5_Pin|OUTPUT4_Pin|OUTPUT3_Pin
                          |OUTPUT2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : DIR5OUT_Pin EN5OUT_Pin EN1OUT_Pin */
  GPIO_InitStruct.Pin = DIR5OUT_Pin|EN5OUT_Pin|EN1OUT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : DIR4OUT_Pin DIR2OUT_Pin EN2OUT_Pin DIR1OUT_Pin */
  GPIO_InitStruct.Pin = DIR4OUT_Pin|DIR2OUT_Pin|EN2OUT_Pin|DIR1OUT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : EN4OUT_Pin DIR3OUT_Pin DIR6OUT_Pin EN6OUT_Pin */
  GPIO_InitStruct.Pin = EN4OUT_Pin|DIR3OUT_Pin|DIR6OUT_Pin|EN6OUT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : EN3OUT_Pin SCL_Pin SDA_Pin */
  GPIO_InitStruct.Pin = EN3OUT_Pin|SCL_Pin|SDA_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : INPUT8_Pin INPUT7_Pin INPUT6_Pin INPUT5_Pin */
  GPIO_InitStruct.Pin = INPUT8_Pin|INPUT7_Pin|INPUT6_Pin|INPUT5_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : INPUT4_Pin INPUT3_Pin INPUT2_Pin INPUT1_Pin */
  GPIO_InitStruct.Pin = INPUT4_Pin|INPUT3_Pin|INPUT2_Pin|INPUT1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* ── 以下三段已删除 (本文件曾相对 .ioc 严重漂移) ──────────────
   *
   * 1) MOUT5_Pin|MOUT4_Pin|MOUT3_Pin  (GPIOB, OUTPUT_PP)
   *    这三个宏在提交 6f374f6「7.9 可移植性加强」之后全仓库已无定义,
   *    且 .ioc 里从来没有过对应引脚 —— 是改名残骸。
   *    它同时是编译错误: gpio.c 在 EIDE 构建列表里, 增量构建靠旧 .o
   *    掩盖了它, clean rebuild 必然失败。
   *
   * 2) KEY2_Pin|KEY1_Pin  (GPIOB, INPUT + PULLUP)
   *    .ioc 中 KEY1=PC1 / KEY2=PC0, 只有上面的 GPIOC 那一块是对的。
   *    这一段是把 KEY 误当成 PB0/PB1 时期的残留。危害不是"多余"而是
   *    **真实故障**: PB1 = EN4OUT (轴 4 使能), 被这里改成了输入上拉,
   *    且此后再没有任何代码重新配置它 → 轴 4 的 EN 脚永远无法被驱动。
   *    (PB0 = TIM3_CH3 因为之后 MX_TIM3_Init() 的 MspPostInit 会重配为
   *     复用推挽而侥幸恢复, 掩盖了这个问题。)
   *
   * 3) SDA_Pin|SCL_Pin  (GPIOB, OUTPUT_OD + NOPULL)
   *    与上面的 EN3OUT|SCL|SDA 块重复配置同两个引脚, 且模式冲突
   *    (推挽/上拉 vs 开漏/无上拉)。后执行的开漏块会覆盖前者。
   *    .ioc 中 PB3/PB4 是 GPIO_Output + GPIO_PULLUP, 即**推挽**,
   *    所以上面那块才是对的, 这一块删掉。
   *
   * 删除后本文件的输出与 CubeMX 依据当前 .ioc 重新生成的结果一致,
   * 下次 regen 不会把这些带回来。
   * ────────────────────────────────────────────────────────────── */

}

/* USER CODE BEGIN 2 */

/* USER CODE END 2 */
