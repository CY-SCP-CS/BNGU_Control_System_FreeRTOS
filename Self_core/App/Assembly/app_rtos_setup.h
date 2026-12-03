/** @file app_rtos_setup.h
 * @brief Application composition entry called after kernel initialization and before scheduling.
 */
#ifndef APP_RTOS_SETUP_H
#define APP_RTOS_SETUP_H
#include <stdbool.h>
/* Failure terminates created threads before deleting module resources. */
/**
 * @brief  创建 RTOS 通信对象和任务，失败时回滚已创建资源。
 * @return true 表示装配成功；false 表示资源创建失败。
 */
bool app_rtos_create_tasks(void);
#endif
