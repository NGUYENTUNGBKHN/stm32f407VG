/*
****************************************************************************************************************
 * @file       debug_uart.c
 * @brief      Polling TX debug UART on the BSP-defined USART/pin
 * @date       2026/12/11
 * @author     [Gentantun] (nguyenthanhtung8196@gmail.com)
 * @details    Instance, baud rate and TX pin come from ace_bsp.h. LF is expanded to CR+LF.
 * @ref        mcu-skills/templates/debug_uart.c.tmpl
 * @copyright  Copyright (c) 2026 RoboTun
****************************************************************************************************************
*/
/***************************************************************************************************************
**                                                  INCLUDES
***************************************************************************************************************/
#include "ace_bsp.h"
#include "debug_uart.h"

/***************************************************************************************************************
**                                         INTERNAL MACRO DEFINITIONS
***************************************************************************************************************/
#define DEBUG_UART_TX_TIMEOUT_MS  10U

/***************************************************************************************************************
**                                       INTERNAL VARIABLE DEFINITIONS
***************************************************************************************************************/
static UART_HandleTypeDef debug_uart;

/***************************************************************************************************************
**                                            FUNCTION DEFINITIONS
***************************************************************************************************************/
void debug_uart_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    BSP_DEBUG_UART_CLK_ENABLE();
    BSP_DEBUG_UART_TX_CLK_ENABLE();

    gpio.Pin   = BSP_DEBUG_UART_TX_PIN;
    gpio.Mode  = GPIO_MODE_AF_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
#ifdef BSP_DEBUG_UART_TX_AF
    gpio.Alternate = BSP_DEBUG_UART_TX_AF;
#endif
    HAL_GPIO_Init(BSP_DEBUG_UART_TX_PORT, &gpio);

    debug_uart.Instance          = BSP_DEBUG_UART;
    debug_uart.Init.BaudRate     = BSP_DEBUG_UART_BAUD;
    debug_uart.Init.WordLength   = UART_WORDLENGTH_8B;
    debug_uart.Init.StopBits     = UART_STOPBITS_1;
    debug_uart.Init.Parity       = UART_PARITY_NONE;
    debug_uart.Init.Mode         = UART_MODE_TX;
    debug_uart.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    (void)HAL_UART_Init(&debug_uart);
}

int debug_uart_putchar(int ch)
{
    uint8_t byte = (uint8_t)ch;
    const uint8_t cr = (uint8_t)'\r';

    if (byte == (uint8_t)'\n')
    {
        (void)HAL_UART_Transmit(&debug_uart, &cr, 1U, DEBUG_UART_TX_TIMEOUT_MS);
    }
    (void)HAL_UART_Transmit(&debug_uart, &byte, 1U, DEBUG_UART_TX_TIMEOUT_MS);
    return ch;
}

/***************************************************************************************************************
**                                                End of file
***************************************************************************************************************/
