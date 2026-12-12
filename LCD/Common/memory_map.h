/*
****************************************************************************************************************
 * @file       memory_map.h
 * @brief      Flash and SRAM partition map (Bootloader / Download / Application)
 * @date       2026/12/11
 * @author     [Gentantun] (nguyenthanhtung8196@gmail.com)
 * @details    Defines partitions for 1024K Flash and 112K SRAM on STM32F407xx.
 * @ref        mcu-skills/templates/memory_map.h.tmpl
 * @copyright  Copyright (c) 2026 RoboTun
****************************************************************************************************************
*/
#ifndef _MEMORY_MAP_H_
#define _MEMORY_MAP_H_
#ifdef __cplusplus
extern "C"
{
#endif

/***************************************************************************************************************
**                                         INTERNAL MACRO DEFINITIONS
***************************************************************************************************************/
#define FUNC(x)                     (*((void (**)(void))(x)))

#define ST_MEMORY_START_ADDRESS     0x00000000U
#define ST_MEMORY_END_ADDRESS       0xFFFFFFFFU

#define ST_FLASH_BASE               0x08000000U
#define ST_FLASH_TOTAL_SIZE         0x00100000U

#define ST_SRAM_BASE                0x20000000U
#define ST_SRAM_TOTAL_SIZE          0x0001C000U

/* Partitions */
#define BOOT_START_ADDRESS          0x08000000U
#define BOOT_SIZE                   0x00008000U

#define DWL_START_ADDRESS           0x08008000U
#define DWL_SIZE                    0x00018000U

#define APP_START_ADDRESS           0x08020000U
#define APP_SIZE                    0x000E0000U

#define entry_dwl                   FUNC(DWL_START_ADDRESS)
#define entry_dwl2                  FUNC((DWL_START_ADDRESS + 4U))

#ifdef __cplusplus
}
#endif
#endif /* _MEMORY_MAP_H_ */

/***************************************************************************************************************
**                                                End of file
***************************************************************************************************************/
