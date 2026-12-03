#ifndef APP_TASK_REFEREE_IO_H
#define APP_TASK_REFEREE_IO_H
#include <stdbool.h>
/**
 * @brief  在所属任务中推进接收缓冲、超时与恢复处理。
 * @return true 表示端口当前处于运行状态；false 表示未运行。
 */
bool app_task_referee_port_poll(void);
#endif
