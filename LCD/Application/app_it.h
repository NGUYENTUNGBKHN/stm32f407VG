/*
****************************************************************************************************************
 * @file       app_it.h
 * @brief      Application interrupt handler declarations
 * @date       2026/12/11
 * @author     [Gentantun] (nguyenthanhtung8196@gmail.com)
 * @details    ThreadX tick/context-switch hooks.
 * @ref        mcu-skills/templates/app_it.h.tmpl
 * @copyright  Copyright (c) 2026 RoboTun
****************************************************************************************************************
*/
#ifndef _APP_IT_H_
#define _APP_IT_H_
#ifdef __cplusplus
extern "C"
{
#endif

/***************************************************************************************************************
**                                        INTERNAL FUNCTION PROTOTYPES
***************************************************************************************************************/
void PendSV_IRQHandler(void);
void SysTick_IRQHandler(void);

#ifdef __cplusplus
}
#endif
#endif /* _APP_IT_H_ */

/***************************************************************************************************************
**                                                End of file
***************************************************************************************************************/
