/*
****************************************************************************************************************
 * @file       syscalls.c
 * @brief      Minimal newlib retargeting (printf -> debug UART, _sbrk)
 * @date       2026/12/11
 * @author     [Gentantun] (nguyenthanhtung8196@gmail.com)
 * @details    Heap use is discouraged; prefer ThreadX byte pools.
 * @ref        mcu-skills/templates/syscalls.c.tmpl
 * @copyright  Copyright (c) 2026 RoboTun
****************************************************************************************************************
*/
/***************************************************************************************************************
**                                                  INCLUDES
***************************************************************************************************************/
#include <errno.h>
#include <sys/stat.h>
#include <unistd.h>
#include "debug_uart.h"

/***************************************************************************************************************
**                                       EXTERNAL VARIABLE DECLARATIONS
***************************************************************************************************************/
extern char end;
extern char _estack;

/***************************************************************************************************************
**                                       INTERNAL VARIABLE DEFINITIONS
***************************************************************************************************************/
static char *heap_end = (char *)0;

/***************************************************************************************************************
**                                            FUNCTION DEFINITIONS
***************************************************************************************************************/
int _write(int file, char *ptr, int len)
{
    int i;
    (void)file;

    if (ptr == (char *)0)
    {
        return -1;
    }
    for (i = 0; i < len; i++)
    {
        (void)debug_uart_putchar((int)ptr[i]);
    }
    return len;
}

int _read(int file, char *ptr, int len)   { (void)file; (void)ptr; (void)len; return -1; }
int _close(int file)                      { (void)file; return -1; }
int _fstat(int file, struct stat *st)     { (void)file; st->st_mode = S_IFCHR; return 0; }
int _isatty(int file)                     { (void)file; return 1; }
int _lseek(int file, int ptr, int dir)    { (void)file; (void)ptr; (void)dir; return 0; }
int _getpid(void)                         { return 1; }
int _kill(int pid, int sig)               { (void)pid; (void)sig; errno = EINVAL; return -1; }
void _exit(int status)                    { (void)status; while (1) { } }

void *_sbrk(int incr)
{
    char *prev;

    if (heap_end == (char *)0)
    {
        heap_end = &end;
    }
    if ((heap_end + incr) > &_estack)
    {
        errno = ENOMEM;
        return (void *)-1;
    }
    prev = heap_end;
    heap_end += incr;
    return (void *)prev;
}

/***************************************************************************************************************
**                                                End of file
***************************************************************************************************************/
