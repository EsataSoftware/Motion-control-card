/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f1xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define KEY2_Pin GPIO_PIN_0
#define KEY2_GPIO_Port GPIOC
#define KEY1_Pin GPIO_PIN_1
#define KEY1_GPIO_Port GPIOC
#define OUTPUT8_Pin GPIO_PIN_2
#define OUTPUT8_GPIO_Port GPIOC
#define OUTPUT7_Pin GPIO_PIN_3
#define OUTPUT7_GPIO_Port GPIOC
#define OUTPUT6_Pin GPIO_PIN_0
#define OUTPUT6_GPIO_Port GPIOA
#define OUTPUT5_Pin GPIO_PIN_1
#define OUTPUT5_GPIO_Port GPIOA
#define DIR5OUT_Pin GPIO_PIN_2
#define DIR5OUT_GPIO_Port GPIOA
#define EN5OUT_Pin GPIO_PIN_4
#define EN5OUT_GPIO_Port GPIOA
#define OUTPUT4_Pin GPIO_PIN_5
#define OUTPUT4_GPIO_Port GPIOA
#define OUTPUT3_Pin GPIO_PIN_6
#define OUTPUT3_GPIO_Port GPIOA
#define OUTPUT2_Pin GPIO_PIN_7
#define OUTPUT2_GPIO_Port GPIOA
#define OUTPUT1_Pin GPIO_PIN_4
#define OUTPUT1_GPIO_Port GPIOC
#define DIR4OUT_Pin GPIO_PIN_5
#define DIR4OUT_GPIO_Port GPIOC
#define EN4OUT_Pin GPIO_PIN_1
#define EN4OUT_GPIO_Port GPIOB
#define DIR3OUT_Pin GPIO_PIN_2
#define DIR3OUT_GPIO_Port GPIOB
#define EN3OUT_Pin GPIO_PIN_11
#define EN3OUT_GPIO_Port GPIOB
#define INPUT8_Pin GPIO_PIN_12
#define INPUT8_GPIO_Port GPIOB
#define INPUT7_Pin GPIO_PIN_13
#define INPUT7_GPIO_Port GPIOB
#define INPUT6_Pin GPIO_PIN_14
#define INPUT6_GPIO_Port GPIOB
#define INPUT5_Pin GPIO_PIN_15
#define INPUT5_GPIO_Port GPIOB
#define DIR2OUT_Pin GPIO_PIN_6
#define DIR2OUT_GPIO_Port GPIOC
#define EN2OUT_Pin GPIO_PIN_8
#define EN2OUT_GPIO_Port GPIOC
#define DIR1OUT_Pin GPIO_PIN_9
#define DIR1OUT_GPIO_Port GPIOC
#define EN1OUT_Pin GPIO_PIN_9
#define EN1OUT_GPIO_Port GPIOA
#define INPUT4_Pin GPIO_PIN_10
#define INPUT4_GPIO_Port GPIOA
#define INPUT3_Pin GPIO_PIN_11
#define INPUT3_GPIO_Port GPIOA
#define INPUT2_Pin GPIO_PIN_12
#define INPUT2_GPIO_Port GPIOA
#define INPUT1_Pin GPIO_PIN_15
#define INPUT1_GPIO_Port GPIOA
#define SCL_Pin GPIO_PIN_3
#define SCL_GPIO_Port GPIOB
#define SDA_Pin GPIO_PIN_4
#define SDA_GPIO_Port GPIOB
#define DIR6OUT_Pin GPIO_PIN_6
#define DIR6OUT_GPIO_Port GPIOB
#define EN6OUT_Pin GPIO_PIN_8
#define EN6OUT_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/**
 * 上电后等待外部"网口转串口模块"就绪的时间 (毫秒)
 *
 * 链路拓扑:
 *     上位机 ──以太网/TCP──> 网口模块 ──串口──> USART3 ──> 本单片机
 *
 * 网口模块是**独立的外部硬件**, 不是本固件的一部分 —— 仓库里没有也不
 * 需要网口驱动代码。它与主板同时上电, 自身启动需要约 10 秒, 这期间它
 * 不转发任何字节。所以这里的等待是必要的, 不是遗留的死代码。
 *
 * 代价 (必须知道): 这 10 秒内整块板**不响应任何串口指令**, 上位机若在
 * 此期间下发指令会全部丢失。
 *
 * 改小它的前提: 网口模块改为独立供电 / 提前上电。若模块与主板同时上电,
 * 不要低于其启动时间, 否则主机侧会看到"上电后一段时间内指令无响应"。
 */
#define NET_MODULE_BOOT_MS 10000u

/* ──────────────────────────────────────────────────────────────────
 * 六个轴的 STEP 引脚
 *
 * ⚠ 这几个宏是**手写的, 不是 CubeMX 生成的**。
 *
 *   原因: 这六个脚在 CubeMX 里是作为**定时器通道**配的 (TIM1_CH1 /
 *   TIM8_CH2 / ...), 所以它们不出现在 gpio.c 的引脚列表里, 也就没有
 *   自动生成的 `XXX_Pin` 宏。它们的实际配置写在 Core/Src/tim.c 的
 *   HAL_TIM_MspPostInit() 里, 而且是**字面量** (GPIO_PIN_8 之类)。
 *
 *   在加上这几个宏之前, 全仓库**没有任何地方**能回答"轴 3 的 STEP
 *   引脚叫什么" —— 想改引脚模式只能去翻 tim.c 的字面量。
 *
 *   保持它们与 tim.c 一致是你改硬件时唯一的责任。轴序与 include.c 的
 *   motor_tim[] 一致:
 *       轴1 PA8 (TIM1_CH1)   轴2 PC7 (TIM8_CH2)   轴3 PB10 (TIM2_CH3)
 *       轴4 PB0 (TIM3_CH3)   轴5 PA3 (TIM5_CH4)   轴6 PB7 (TIM4_CH2)
 *
 * ⚠ 轴 3 在 PB10 上靠 __HAL_AFIO_REMAP_TIM2_PARTIAL_2() 才接到 TIM2_CH3。
 *   任何把这些脚切回复用模式的代码都必须同时做这个重映射。
 * ------------------------------------------------------------------ */
#define STEP1_Pin           GPIO_PIN_8
#define STEP1_GPIO_Port     GPIOA
#define STEP2_Pin           GPIO_PIN_7
#define STEP2_GPIO_Port     GPIOC
#define STEP3_Pin           GPIO_PIN_10
#define STEP3_GPIO_Port     GPIOB
#define STEP4_Pin           GPIO_PIN_0
#define STEP4_GPIO_Port     GPIOB
#define STEP5_Pin           GPIO_PIN_3
#define STEP5_GPIO_Port     GPIOA
#define STEP6_Pin           GPIO_PIN_7
#define STEP6_GPIO_Port     GPIOB

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
