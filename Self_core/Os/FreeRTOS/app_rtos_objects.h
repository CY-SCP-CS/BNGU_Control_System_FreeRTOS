/**
 * @file    app_rtos_objects.h
 * @brief   通用队列、优先级继承互斥量及快照复制；不依赖具体任务或板型
 */
#ifndef APP_RTOS_OBJECTS_H
#define APP_RTOS_OBJECTS_H
#include <stdbool.h>
#include <stddef.h>
#include "cmsis_os2.h"

/* 创建只在调度器启动前进行；删除只用于任务尚未运行时的失败回滚。
 * 快照锁内仅复制：读者超时 0，写者等待锁；均不得在中断中调用。 */
/**
 * @brief  创建模块消息队列，已创建时复用原句柄。
 * @param  queue        队列句柄地址，首次创建前置 NULL。
 * @param  name         队列名称。
 * @param  depth        最多容纳的消息数。
 * @param  size         单条消息的字节数。
 * @return true 表示句柄已存在或创建成功；false 表示创建失败。
 */
bool app_rtos_object_queue(osMessageQueueId_t *queue, const char *name, uint32_t depth,
                           uint32_t size);
/**
 * @brief  创建用于快照复制的优先级继承互斥量。
 * @param  mutex        互斥量句柄地址，首次创建前置 NULL。
 * @param  name         互斥量名称。
 * @return true 表示句柄已存在或创建成功；false 表示创建失败。
 */
bool app_rtos_object_mutex(osMutexId_t *mutex, const char *name);
/**
 * @brief  在启动回滚中删除队列并清空句柄。
 * @param  queue        待删除队列的句柄地址；删除后置 NULL。
 */
void app_rtos_object_queue_delete(osMessageQueueId_t *queue);
/**
 * @brief  在启动回滚中删除互斥量并清空句柄。
 * @param  mutex        待删除互斥量的句柄地址；删除后置 NULL。
 */
void app_rtos_object_mutex_delete(osMutexId_t *mutex);
/**
 * @brief  以零等待方式读取完整共享快照。
 * @param  mutex        保护共享快照的互斥量。
 * @param  shared       共享快照地址。
 * @param  local        调用者持有的本地副本地址。
 * @param  size         复制字节数；两端均须具备足够空间。
 * @return true 表示读取成功；false 表示参数无效或未取得锁。
 */
bool app_rtos_snapshot_read(osMutexId_t mutex, const void *shared, void *local, size_t size);
/**
 * @brief  取得互斥量后写入完整共享快照。
 * @param  mutex        保护共享快照的互斥量。
 * @param  shared       共享快照地址。
 * @param  local        调用者持有的本地副本地址。
 * @param  size         复制字节数；两端均须具备足够空间。
 */
void app_rtos_snapshot_write(osMutexId_t mutex, void *shared, const void *local, size_t size);

#endif
