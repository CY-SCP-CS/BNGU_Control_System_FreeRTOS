/**
 * @file    app_task_imu_port.h
 * @brief   板级 IMU 采样触发接口；不暴露驱动实例或 HAL 类型
 */
#ifndef APP_TASK_IMU_PORT_H
#define APP_TASK_IMU_PORT_H
#include <stdint.h>
/**
 * @brief  记录一次 IMU 采样触发并尝试启动异步传输。
 * @param  tick         本次采样触发的内核 tick。
 * @param  sequence     本次采样序号。
 * @param  cycles       本次触发时的硬件周期计数。
 */
void app_task_imu_port_trigger(uint32_t tick, uint32_t sequence, uint32_t cycles);
#endif
