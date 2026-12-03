#ifndef APP_TASK_DBUS_IO_H
#define APP_TASK_DBUS_IO_H
#include <stdbool.h>
/**
 * @brief  在所属任务中推进接收缓冲、超时与恢复处理。
 * @return true 表示端口当前处于运行状态；false 表示未运行。
 */
bool app_task_dbus_port_poll(void);
#endif
