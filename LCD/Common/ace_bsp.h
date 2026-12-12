/*
****************************************************************************************************************
 * @file       ace_bsp.h
 * @brief      Board support: clocks, LED, debug UART, LCD and touch pin/peripheral mapping
 * @date       2026/12/11
 * @author     [Gentantun] (nguyenthanhtung8196@gmail.com)
 * @details    Values come from generate.py --set KEY=VALUE. Unset keys render as __BSP_SET_ME_<KEY>__ and fail to compile on purpose.
 * @ref        mcu-skills/templates/ace_bsp.h.tmpl
 * @copyright  Copyright (c) 2026 RoboTun
****************************************************************************************************************
*/
#ifndef _ACE_BSP_H_
#define _ACE_BSP_H_
#ifdef __cplusplus
extern "C"
{
#endif

/***************************************************************************************************************
**                                                  INCLUDES
***************************************************************************************************************/
#include "stm32f4xx_hal.h"

/***************************************************************************************************************
**                                         INTERNAL MACRO DEFINITIONS
***************************************************************************************************************/
#define BSP_SYSCLK_HZ                   168000000UL

/* User LED */
#define BSP_LED_PORT                    GPIOD
#define BSP_LED_PIN                     GPIO_PIN_12
#define BSP_LED_CLK_ENABLE()            __HAL_RCC_GPIOD_CLK_ENABLE()

/* Debug UART (TX only, polling) */
#define BSP_DEBUG_UART                  USART2
#define BSP_DEBUG_UART_BAUD             115200UL
#define BSP_DEBUG_UART_CLK_ENABLE()     __HAL_RCC_USART2_CLK_ENABLE()
#define BSP_DEBUG_UART_TX_PORT          GPIOA
#define BSP_DEBUG_UART_TX_PIN           GPIO_PIN_2
#define BSP_DEBUG_UART_TX_CLK_ENABLE()  __HAL_RCC_GPIOA_CLK_ENABLE()
#define BSP_DEBUG_UART_TX_AF            GPIO_AF7_USART2

/* SPI1 for LCD and Touch */
#define BSP_SPI1_CLK_ENABLE()           __HAL_RCC_SPI1_CLK_ENABLE()

/* TS35 LCD (ILI9488) pins */
#define BSP_LCD_CS_PORT                 GPIOB
#define BSP_LCD_CS_PIN                  GPIO_PIN_0
#define BSP_LCD_CS_CLK_ENABLE()         __HAL_RCC_GPIOB_CLK_ENABLE()

#define BSP_LCD_DC_PORT                 GPIOB
#define BSP_LCD_DC_PIN                  GPIO_PIN_1
#define BSP_LCD_DC_CLK_ENABLE()         __HAL_RCC_GPIOB_CLK_ENABLE()

#define BSP_LCD_RST_PORT                GPIOB
#define BSP_LCD_RST_PIN                 GPIO_PIN_10
#define BSP_LCD_RST_CLK_ENABLE()        __HAL_RCC_GPIOB_CLK_ENABLE()

#define BSP_LCD_BL_PORT                 GPIOB
#define BSP_LCD_BL_PIN                  GPIO_PIN_11
#define BSP_LCD_BL_CLK_ENABLE()         __HAL_RCC_GPIOB_CLK_ENABLE()

/* ADS7843E Touch pins */
#define BSP_T_CS_PORT                   GPIOB
#define BSP_T_CS_PIN                    GPIO_PIN_12
#define BSP_T_CS_CLK_ENABLE()           __HAL_RCC_GPIOB_CLK_ENABLE()

#define BSP_T_IRQ_PORT                  GPIOC
#define BSP_T_IRQ_PIN                   GPIO_PIN_5
#define BSP_T_IRQ_CLK_ENABLE()          __HAL_RCC_GPIOC_CLK_ENABLE()

#ifdef __cplusplus
}
#endif
#endif /* _ACE_BSP_H_ */

/***************************************************************************************************************
**                                                End of file
***************************************************************************************************************/
