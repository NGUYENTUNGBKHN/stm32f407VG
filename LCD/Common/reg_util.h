/*
****************************************************************************************************************
 * @file       reg_util.h
 * @brief      Direct register bit manipulation macros
 * @date       2026/12/11
 * @author     [Gentantun] (nguyenthanhtung8196@gmail.com)
 * @details    Header-only helpers; arguments are evaluated more than once.
 * @ref        mcu-skills/templates/reg_util.h.tmpl
 * @copyright  Copyright (c) 2026 RoboTun
****************************************************************************************************************
*/
#ifndef _REG_UTIL_H_
#define _REG_UTIL_H_
#ifdef __cplusplus
extern "C"
{
#endif

/***************************************************************************************************************
**                                         INTERNAL MACRO DEFINITIONS
***************************************************************************************************************/
#define REG_WRITE(reg, val)                 ((reg) = (val))
#define REG_READ(reg)                       ((reg))
#define REG_SET_BIT(reg, pos)               ((reg) |= (1U << (pos)))
#define REG_CLR_BIT(reg, pos)               ((reg) &= ~(1U << (pos)))
#define REG_READ_BIT(reg, pos)              (((reg) & (1U << (pos))) >> (pos))
#define REG_CLR_VAL(reg, clrmask, pos)      ((reg) &= ~((clrmask) << (pos)))
#define REG_SET_VAL(reg, val, setmask, pos) do { \
                                                REG_CLR_VAL(reg, setmask, pos); \
                                                ((reg) |= (((val) & (setmask)) << (pos))); \
                                            } while (0)
#define REG_MODIFY(reg, clrmask, setmask)   REG_WRITE((reg), (((REG_READ(reg)) & (~(clrmask))) | (setmask)))

#ifdef __cplusplus
}
#endif
#endif /* _REG_UTIL_H_ */

/***************************************************************************************************************
**                                                End of file
***************************************************************************************************************/
