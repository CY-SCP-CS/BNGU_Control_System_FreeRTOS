/**
 * @file    app_tasks.h
 * @brief   App 共用的等待、周期和执行统计工具
 */
#ifndef APP_TASKS_H
#define APP_TASKS_H
#include "app_rtos_types.h"

/* 任务入口在各任务自己的 app_task_<任务>.h 声明。
 * 此处从统一清单声明句柄；变量在 app_rtos.c 中由同一清单定义。
 */
#define APP_TASK(task_id, task_handle, task_entry, ...) extern osThreadId_t task_handle;
#include "app_task_list.def"
#undef APP_TASK

/**
 * @brief 等待任务表指定的首次启动阶段；失败后是否继续诊断也由表决定。
 * @param  task         任务表中的任务编号。
 */
void app_tasks_wait_start(unsigned task);
/** @brief PORT_READY 服务每批开始前调用。后续初始化失败时非诊断任务进入等待。 */
void app_tasks_check_startup(unsigned task);
/**
 * @brief 额外等待另一阶段，例如 VOFA 在 PORT_READY 后再等待 SYS_READY。
 * @param  task         任务表中的任务编号。
 * @param  wanted       需要等待的初始化阶段标志。
 */
void app_tasks_wait_phase(unsigned task, uint32_t wanted);
/**
 * @brief 等待事件并维护心跳，timeout 单位 tick，标志不承担载荷存储。
 * @param  task         任务表中的任务编号。
 * @param  timeout      最长等待时间，单位内核 tick。
 */
void app_tasks_wait_event(unsigned task, uint32_t timeout);
/**
 * @brief 按绝对 tick 等待；跳过过期节拍，记录漏周期，调用者返回后 next+=period。
 * @param  task         任务表中的任务编号。
 * @param  next         下一目标绝对 tick 的地址；函数可能跳过过期节拍，调用者随后加 period。
 * @param  period       任务周期，单位 tick，须大于 0。
 */
void app_tasks_period_wait(unsigned task, uint32_t *next, uint32_t period);
/**
 * @brief 记录轮数和最大耗时。周期任务在每次 period_wait 后调用一次，另计释放到完成的时间。
 * @param  task         任务表中的任务编号。
 * @param  start        本轮执行开始时的硬件周期计数。
 */
void app_tasks_profile_end(unsigned task, uint32_t start);
/**
 * @brief 初始化失败/误调用时保持心跳并等待，不返回。
 * @param  task         任务表中的任务编号。
 */
void app_tasks_idle_failed(unsigned task);

#endif
