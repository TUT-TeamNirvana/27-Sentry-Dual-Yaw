/**
  ******************************************************************************
  * @file    bsp_log.h
  * @brief   SEGGER RTT 日志接口（配合 J-Link，在 RTT Viewer / RTT Client 里看）
  *
  * 用法：
  *   1. main.c 里 MX_xxx_Init() 之后调用一次 LogInit();
  *   2. 任意位置用 LOGINFO / LOGWARNING / LOGERROR / LOG 打印；
  *   3. 上位机打开 J-Link RTT Viewer，选择目标芯片并指定本工程生成的 .elf
  *      （或者让它自动搜索控制块地址），即可看到日志。
  *
  * 注意：SEGGER_RTT_printf 不支持 %f 浮点格式化，需要打印浮点时先用 Float2Str()
  *       转成字符串，或者自己放大成整数（例如 (int)(v * 100)）。
  ******************************************************************************
  */

#ifndef BSP_LOG_H
#define BSP_LOG_H

#include <stdbool.h>
#include <stdint.h>

#include "SEGGER_RTT.h"

/** 使用的 RTT 上行缓冲区（终端）编号，0 即 RTT Viewer 的 Terminal 0 */
#define LOG_BUFFER_INDEX 0

/**
  * @brief  初始化 RTT（不初始化也能用，但初始化后缓冲区状态更确定）
  */
void LogInit(void);

/**
  * @brief  格式化打印到 RTT 终端 0（支持 %c %d %u %x %s，不支持 %f）
  * @param  fmt 格式化字符串
  * @retval 写出的字符数
  */
int PrintLog(const char *fmt, ...);

/**
  * @brief  把 float 转成字符串（RTT printf 不支持 %f 时的替代方案）
  * @param  str 输出缓冲
  * @param  va  待转换的浮点数
  */
void Float2Str(char *str, float va);

/* 日志颜色开关：
 *   1 = 带 ANSI 转义（SEGGER 官方 J-Link RTT Viewer 支持彩色）
 *   0 = 纯文本（部分第三方查看器会把转义符原样显示成 "[0m [1;32m" 之类的乱码） */
#ifndef LOG_USE_COLOR
#define LOG_USE_COLOR 0
#endif

/* 清屏（只有开启颜色时才发转义序列） */
#if LOG_USE_COLOR
#define LOG_CLEAR() SEGGER_RTT_WriteString(LOG_BUFFER_INDEX, "  " RTT_CTRL_CLEAR)
#else
#define LOG_CLEAR() ((void)0)
#endif

/**
  * @brief  日志通用原型，供下面的宏使用
  */
#if LOG_USE_COLOR
#define LOG_PROTO(type, color, format, ...)                       \
    SEGGER_RTT_printf(LOG_BUFFER_INDEX, "  %s%s" format "\r\n%s", \
                      color,                                      \
                      type,                                       \
                      ##__VA_ARGS__,                              \
                      RTT_CTRL_RESET)
#else
#define LOG_PROTO(type, color, format, ...) \
    SEGGER_RTT_printf(LOG_BUFFER_INDEX, "  %s" format "\r\n", type, ##__VA_ARGS__)
#endif

/* 无颜色日志 */
#define LOG(format, ...) LOG_PROTO("", "", format, ##__VA_ARGS__)
/* information */
#define LOGINFO(format, ...) LOG_PROTO("[I] ", RTT_CTRL_TEXT_BRIGHT_GREEN, format, ##__VA_ARGS__)
/* warning */
#define LOGWARNING(format, ...) LOG_PROTO("[W] ", RTT_CTRL_TEXT_BRIGHT_YELLOW, format, ##__VA_ARGS__)
/* error */
#define LOGERROR(format, ...) LOG_PROTO("[E] ", RTT_CTRL_TEXT_BRIGHT_RED, format, ##__VA_ARGS__)

#endif /* BSP_LOG_H */
/*------------------------------ End of File ------------------------------*/
