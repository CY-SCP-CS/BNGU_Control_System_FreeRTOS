#ifndef APP_LOG_CONFIG_H
#define APP_LOG_CONFIG_H

/* 0 输出文本，1 输出 VOFA 波形。 */
#ifndef APP_LOG_VOFA
#define APP_LOG_VOFA 0
#endif

/* 文本日志最低等级。1 信息，2 告警，3 错误。 */
#ifndef APP_LOG_MIN_LEVEL
#define APP_LOG_MIN_LEVEL 1U
#endif

/* 0 仅启动时打印详细栈表，1 每次内存摘要都打印。 */
#ifndef APP_LOG_MEMORY_DETAIL
#define APP_LOG_MEMORY_DETAIL 0
#endif

_Static_assert(APP_LOG_VOFA == 0 || APP_LOG_VOFA == 1, "APP_LOG_VOFA must be 0 or 1");
_Static_assert(APP_LOG_MIN_LEVEL >= 1 && APP_LOG_MIN_LEVEL <= 3, "APP_LOG_MIN_LEVEL must be 1, 2 or 3");
_Static_assert(APP_LOG_MEMORY_DETAIL == 0 || APP_LOG_MEMORY_DETAIL == 1,
               "APP_LOG_MEMORY_DETAIL must be 0 or 1");

#endif /* APP_LOG_CONFIG_H */
