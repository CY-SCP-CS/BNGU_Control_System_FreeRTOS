/**
 * @file    app_rtos_board.h
 * @brief   板级装配入口；启动顺序/板型角色集中于此
 */
#ifndef APP_RTOS_BOARD_H
#define APP_RTOS_BOARD_H
#include <stdbool.h>

/**
 * @brief  初始化本板业务及硬件绑定，先注册回调再启动接收。
 */
void app_rtos_board_init(void);      /**< 初始化本板业务及硬件适配，先绑定回调再启动接收。 */
/**
 * @brief  启动本板 CAN 及 DBUS／裁判接收端口。
 * @return true 表示端口均启动成功；false 表示存在启动失败。
 */
bool app_rtos_ports_start(void);     /**< CAN1/CAN2 + 本板 DBUS/裁判接收，实际失败返回 false。 */
/**
 * @brief  执行本板启动标定。
 * @return true 表示标定成功；false 表示失败，底盘无需 IMU 标定直接成功。
 */
bool app_rtos_board_calibrate(void); /**< 云台完成 IMU 标定，底盘直接成功。 */
/**
 * @brief  按板型启动采样定时器。
 * @return true 表示启动成功或底盘无需启动；false 表示启动失败。
 */
bool app_rtos_sampling_start(void);  /**< 云台启动 TIM14，底盘不启动采样定时器。 */

#endif
