/**
 * @file    app_task_gimbal.h
 * @brief   云台控制任务接口；周期等待、控制源裁决和输出交付由实现文件负责
 */
#ifndef APP_TASK_GIMBAL_H
#define APP_TASK_GIMBAL_H
#include <stdbool.h>

/**
 * @brief  云台控制任务接口；周期等待、控制源裁决和输出交付由实现文件负责
 * @param  argument CMSIS-RTOS2 任务入口参数，当前创建时传 NULL。
 * @note   由任务表注册并由调度器调用，业务代码不直接调用任务入口。
 */
void Start_ctrl_gim_Task(void *argument);

/* Private task/port collaboration; no HAL types in this header. */
/**
 * @brief  更新云台就绪提示并在首次就绪时播放提示音。
 * @param  ready        当前云台是否就绪。
 */
void app_task_gimbal_ready_signal(bool ready);
#endif
