/**
  ******************************************************************************
  * @file    bsp_log.c
  * @brief   SEGGER RTT 日志实现（GCC + J-Link）
  *
  * - PrintLog()/LOGINFO() 等走 SEGGER_RTT_vprintf()，写进 RTT 上行缓冲区 0；
  * - 同时把 newlib 的 printf 重定向到 RTT：printf() → _write() → __io_putchar() → RTT，
  *   所以直接写 printf("...") 也能在 RTT Viewer 里看到（%f 需要额外加 -u _printf_float）。
  ******************************************************************************
  */

#include "bsp_log.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/**
  * @brief  初始化 RTT
  */
void LogInit(void)
{
    SEGGER_RTT_Init();
}

/**
  * @brief  RTT 上的格式化输出
  * @note   支持 %c %d %u %x %s %p，不支持浮点
  */
int PrintLog(const char *fmt, ...)
{
    va_list args;
    va_start(args, fmt);
    int n = SEGGER_RTT_vprintf(LOG_BUFFER_INDEX, fmt, &args);
    va_end(args);
    return n;
}

/**
  * @brief  float 转字符串（保留 3 位小数）
  */
void Float2Str(char *str, float va)
{
    int flag = va < 0;
    int head = (int)va;
    int point = (int)((va - (float)head) * 1000.0f);
    if (head < 0) head = -head;
    if (point < 0) point = -point;
    sprintf(str, flag ? "-%d.%03d" : "%d.%03d", head, point);
}

/*------------------------------ printf 重定向到 RTT ------------------------------*/

/**
  * @brief  newlib 的字符输出钩子（syscalls.c 里的 _write() 会调用它）
  */
int __io_putchar(int ch)
{
    SEGGER_RTT_PutChar(LOG_BUFFER_INDEX, (char)ch);
    return ch;
}

/**
  * @brief  newlib 的字符输入钩子（RTT 下行缓冲区 0，即 RTT Viewer 的输入框）
  */
int __io_getchar(void)
{
    return SEGGER_RTT_GetKey();
}

/*------------------------------ End of File ------------------------------*/
