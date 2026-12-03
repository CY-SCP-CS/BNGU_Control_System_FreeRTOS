#ifndef APP_RTOS_RUNTIME_INTERNAL_H
#define APP_RTOS_RUNTIME_INTERNAL_H
#include <stdbool.h>
/**
 * @brief  创建启动阶段同步对象。
 * @return true 表示创建成功；false 表示创建失败。
 */
bool app_rtos_startup_objects_init(void);
/**
 * @brief  释放启动同步对象，用于创建失败回滚。
 */
void app_rtos_startup_objects_deinit(void);
#endif
