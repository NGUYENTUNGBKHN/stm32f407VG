/*
****************************************************************************************************************
 * @file       main.c
 * @brief      Application entry point for STM32F407xx with Azure RTOS ThreadX
 * @date       2026/12/11
 * @author     [Gentantun] (nguyenthanhtung8196@gmail.com)
 * @details    Initialises hardware, clocks, user LED, debug UART, LCD, touch, and starts ThreadX.
 * @ref        agent/templates/main.c.tmpl
 * @copyright  Copyright (c) 2026 RoboTun
****************************************************************************************************************
*/
/***************************************************************************************************************
**                                                   INCLUDES
***************************************************************************************************************/
#include "main.h"
#include "tx_api.h"
#include "debug_uart.h"
#include "ts35_lcd.h"
#include "ads7843e.h"

/***************************************************************************************************************
**                                          INTERNAL MACRO DEFINITIONS
***************************************************************************************************************/
#define DEMO_STACK_SIZE         1024U
#define DEMO_BYTE_POOL_SIZE     9120U

/***************************************************************************************************************
**                                        INTERNAL VARIABLE DEFINITIONS
***************************************************************************************************************/
static ULONG        thread_0_counter = 0U;
static ULONG        thread_1_counter = 0U;

static TX_BYTE_POOL byte_pool_0;
static TX_THREAD    thread_0;
static TX_THREAD    thread_1;
static UCHAR        memory_area[DEMO_BYTE_POOL_SIZE];

static ts35_lcd_t  *g_lcd;
static ads7843e_t  *g_touch;

/***************************************************************************************************************
**                                         INTERNAL FUNCTION PROTOTYPES
***************************************************************************************************************/
static void SystemClock_Config(void);
static void Error_Handler(void);
static void thread_0_entry(ULONG thread_input);
static void thread_1_entry(ULONG thread_input);
static void lcd_demo(void);

/***************************************************************************************************************
**                                             FUNCTION DEFINITIONS
***************************************************************************************************************/

int main(void)
{
    HAL_Init();
    SystemClock_Config();

    debug_uart_init();

    TRACE_INFO("STM32F407xx Application started\n");

    /* Initialize LCD */
    g_lcd = ts35_lcd_create();
    g_lcd->ts35_init();
    TRACE_INFO("LCD initialized, ID: 0x%04X\n", g_lcd->ts35_read_id());

    /* Initialize Touch */
    g_touch = ads7843e_create();
    g_touch->ads7843e_init();
    TRACE_INFO("Touch initialized\n");

    /* Demo: fill screen red */
    lcd_demo();

    tx_kernel_enter();

    while (1)
    {
    }
}

void tx_application_define(void *first_unused_memory)
{
    CHAR *pointer = TX_NULL;
    (void)first_unused_memory;

    tx_byte_pool_create(&byte_pool_0, "byte pool 0", memory_area, DEMO_BYTE_POOL_SIZE);

    tx_byte_allocate(&byte_pool_0, (VOID **)&pointer, DEMO_STACK_SIZE, TX_NO_WAIT);
    tx_thread_create(&thread_0, "thread 0", thread_0_entry, 0UL,
                     pointer, DEMO_STACK_SIZE,
                     1U, 1U, TX_NO_TIME_SLICE, TX_AUTO_START);

    tx_byte_allocate(&byte_pool_0, (VOID **)&pointer, DEMO_STACK_SIZE, TX_NO_WAIT);
    tx_thread_create(&thread_1, "thread 1", thread_1_entry, 1UL,
                     pointer, DEMO_STACK_SIZE,
                     16U, 16U, 4U, TX_AUTO_START);

    TRACE_INFO("OS init done.\n");
}

static void thread_0_entry(ULONG thread_input)
{
    (void)thread_input;

    while (1)
    {
        thread_0_counter++;
        tx_thread_sleep(500U);
    }
}

static void thread_1_entry(ULONG thread_input)
{
    (void)thread_input;

    while (1)
    {
        thread_1_counter++;
        tx_thread_sleep(10U);
    }
}

static void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM = 8;
    RCC_OscInitStruct.PLL.PLLN = 336;
    RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ = 7;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK |
                                  RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
    {
        Error_Handler();
    }

    __HAL_FLASH_INSTRUCTION_CACHE_ENABLE();
    __HAL_FLASH_DATA_CACHE_ENABLE();
    __HAL_FLASH_PREFETCH_BUFFER_ENABLE();
}

static void lcd_demo(void)
{
    uint16_t colors[] = { 0xF800, 0x07E0, 0x001F, 0xFFFF, 0xF81F, 0x07FF, 0xFFE0, 0x0000 };
    uint8_t  i;

    for (i = 0U; i < 8U; i++)
    {
        g_lcd->ts35_fill(colors[i]);
        HAL_Delay(500U);
    }

    /* Draw a simple pattern */
    g_lcd->ts35_fill(0x0000);
    for (i = 0U; i < 10U; i++)
    {
        g_lcd->ts35_draw_pixel(50U + i * 20U, 50U + i * 20U, 0xFFFF);
        g_lcd->ts35_draw_pixel(50U + i * 20U, 250U - i * 20U, 0xF800);
    }
}

static void Error_Handler(void)
{
    while (1)
    {
    }
}

/***************************************************************************************************************
**                                                End of file
***************************************************************************************************************/
