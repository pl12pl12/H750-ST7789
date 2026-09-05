#ifndef __SILENT_STDIO_H
#define __SILENT_STDIO_H

#include <stdio.h>

/* 当前稳定性测试关闭所有printf输出，不访问USART1。 */
static __inline int silent_printf(const char *format, ...)
{
    (void)format;
    return 0;
}

#define printf silent_printf

#endif
