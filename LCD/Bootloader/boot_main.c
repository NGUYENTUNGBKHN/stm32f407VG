/*
****************************************************************************************************************
 * @file       boot_main.c
 * @brief      Second-stage bootloader: validate application, DFU state machine, jump
 * @date       2026/12/11
 * @author     [Gentantun] (nguyenthanhtung8196@gmail.com)
 * @details    Jumps to APP_START_ADDRESS when the image is valid and no DFU was requested. Transport/flash hooks are weak and must be provided per project.
 * @ref        mcu-skills/templates/boot_main.c.tmpl
 * @copyright  Copyright (c) 2026 RoboTun
****************************************************************************************************************
*/
/***************************************************************************************************************
**                                                  INCLUDES
***************************************************************************************************************/
#include <stdbool.h>
#include "ace_bsp.h"
#include "common.h"
#include "memory_map.h"


/***************************************************************************************************************
**                                       INTERNAL VARIABLE DEFINITIONS
***************************************************************************************************************/
typedef enum
{
    BL_STATE_IDLE = 0,
    BL_STATE_DWL_START,
    BL_STATE_DWL_DATA,
    BL_STATE_DWL_END
} bl_state_t;

static bl_state_t bl_state = BL_STATE_IDLE;

/***************************************************************************************************************
**                                        INTERNAL FUNCTION PROTOTYPES
***************************************************************************************************************/
static bool boot_app_is_valid(void);
static void boot_jump_to_app(void);
static void boot_dfu_run(void);

/* Weak hooks: override in boot_process/ for the real transport (UART, USB, ...) and flash driver */
bool bl_dfu_requested(void);       /* true: stay in bootloader (button, RAM magic, command) */
bool bl_host_start_pending(void);  /* host asked to start a download */
bool bl_host_data_pending(void);   /* a data packet is ready */
bool bl_host_end_pending(void);    /* host signalled end of image */
bool bl_dwl_start(void);           /* handshake + erase */
bool bl_dwl_data(void);            /* write one packet */
bool bl_dwl_end(void);             /* CRC32 check; true = image OK */

/***************************************************************************************************************
**                                            FUNCTION DEFINITIONS
***************************************************************************************************************/
int main(void)
{
    HAL_Init();

    if (boot_app_is_valid() && !bl_dfu_requested())
    {
        boot_jump_to_app();
    }

    boot_dfu_run();

    while (1)
    {
    }
}

void SysTick_Handler(void)
{
    HAL_IncTick();
}

static bool boot_app_is_valid(void)
{
    uint32_t app_msp   = *(volatile uint32_t *)APP_START_ADDRESS;
    uint32_t app_reset = *(volatile uint32_t *)(APP_START_ADDRESS + 4U);

    return ((app_msp > ST_SRAM_BASE) && (app_msp <= (ST_SRAM_BASE + ST_SRAM_TOTAL_SIZE)) &&
            (app_reset >= APP_START_ADDRESS) && (app_reset < (APP_START_ADDRESS + APP_SIZE)));
}

static void boot_jump_to_app(void)
{
    uint32_t app_msp   = *(volatile uint32_t *)APP_START_ADDRESS;
    uint32_t app_reset = *(volatile uint32_t *)(APP_START_ADDRESS + 4U);
    uint32_t i;

    /* Quiesce the bootloader: peripherals, SysTick, NVIC */
    __disable_irq();
    HAL_DeInit();
    SysTick->CTRL = 0U;
    SysTick->LOAD = 0U;
    SysTick->VAL  = 0U;
    for (i = 0U; i < (sizeof(NVIC->ICER) / sizeof(NVIC->ICER[0])); i++)
    {
        NVIC->ICER[i] = 0xFFFFFFFFU;
        NVIC->ICPR[i] = 0xFFFFFFFFU;
    }

    /* Reset core registers, set stack, relocate vectors, jump */
    __set_CONTROL(0U);
    __set_PRIMASK(0U);
    __set_BASEPRI(0U);
    __set_FAULTMASK(0U);
    __set_MSP(app_msp);
    SCB->VTOR = APP_START_ADDRESS;
    __DSB();
    __ISB();

    ((void (*)(void))app_reset)();
}

static void boot_dfu_run(void)
{
    while (1)
    {
        switch (bl_state)
        {
            case BL_STATE_IDLE:
                if (bl_host_start_pending()) { bl_state = BL_STATE_DWL_START; }
                break;
            case BL_STATE_DWL_START:
                bl_state = bl_dwl_start() ? BL_STATE_DWL_DATA : BL_STATE_IDLE;
                break;
            case BL_STATE_DWL_DATA:
                if (bl_host_data_pending())     { if (!bl_dwl_data()) { bl_state = BL_STATE_IDLE; } }
                else if (bl_host_end_pending()) { bl_state = BL_STATE_DWL_END; }
                break;
            case BL_STATE_DWL_END:
                if (bl_dwl_end()) { HAL_NVIC_SystemReset(); }
                bl_state = BL_STATE_IDLE;
                break;
            default:
                bl_state = BL_STATE_IDLE;
                break;
        }
    }
}

__attribute__((weak)) bool bl_dfu_requested(void)       { return false; }
__attribute__((weak)) bool bl_host_start_pending(void)  { return false; }
__attribute__((weak)) bool bl_host_data_pending(void)   { return false; }
__attribute__((weak)) bool bl_host_end_pending(void)    { return false; }
__attribute__((weak)) bool bl_dwl_start(void)           { return false; }
__attribute__((weak)) bool bl_dwl_data(void)            { return false; }
__attribute__((weak)) bool bl_dwl_end(void)             { return false; }

/***************************************************************************************************************
**                                                End of file
***************************************************************************************************************/
