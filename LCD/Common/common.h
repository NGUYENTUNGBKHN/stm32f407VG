/*
****************************************************************************************************************
 * @file       common.h
 * @brief      Logging macros (TRACE_INFO / ERROR) enabled by DEBUG
 * @date       2026/12/11
 * @author     [Gentantun] (nguyenthanhtung8196@gmail.com)
 * @details    printf is routed to debug_uart_putchar() in syscalls.c.
 * @ref        mcu-skills/templates/common.h.tmpl
 * @copyright  Copyright (c) 2026 RoboTun
****************************************************************************************************************
*/
#ifndef _COMMON_H_
#define _COMMON_H_
#ifdef __cplusplus
extern "C"
{
#endif

/***************************************************************************************************************
**                                                  INCLUDES
***************************************************************************************************************/
#include <stdio.h>
#include <stdint.h>

/***************************************************************************************************************
**                                         INTERNAL MACRO DEFINITIONS
***************************************************************************************************************/
#define DEBUG
#if defined(DEBUG)
#define TRACE_INFO(format, ...)     printf("%s (%d) : " format, __FUNCTION__, __LINE__, ##__VA_ARGS__)
#define ERROR(format, ...)          printf("[ERR] %s (%d) : " format, __FUNCTION__, __LINE__, ##__VA_ARGS__)
#else
#define TRACE_INFO(format, ...)
#define ERROR(format, ...)
#endif

#ifdef __cplusplus
}
#endif
#endif /* _COMMON_H_ */

/***************************************************************************************************************
**                                                End of file
***************************************************************************************************************/
