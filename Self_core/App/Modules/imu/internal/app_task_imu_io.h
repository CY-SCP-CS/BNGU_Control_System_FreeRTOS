#ifndef APP_TASK_IMU_IO_H
#define APP_TASK_IMU_IO_H
#include <stdbool.h>
#include "drv_imu.h"
/**
 * @brief  绑定 IMU 实例并准备异步采样端口。
 * @param  imu          由板级装配维护的 IMU 实例，运行期间须有效。
 * @return true 表示准备成功；false 表示参数或配置无效。
 */
bool app_task_imu_port_prepare(drv_imu_t *imu);
/**
 * @brief  在 IMU 任务中推进 DMA 收尾、超时与恢复处理。
 */
void app_task_imu_port_poll(void);
/**
 * @brief  读取 IMU 端口累计错误次数。
 * @return 累计错误计数。
 */
uint32_t app_task_imu_port_errors(void);
/**
 * @brief  读取 IMU 端口累计采样忙次数。
 * @return 累计忙计数。
 */
uint32_t app_task_imu_port_busy(void);
#endif
