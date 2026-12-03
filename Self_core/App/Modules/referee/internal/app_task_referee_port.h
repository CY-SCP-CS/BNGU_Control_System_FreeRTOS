#ifndef APP_TASK_REFEREE_PORT_H
#define APP_TASK_REFEREE_PORT_H
#include "app_task_referee_io.h"
#include "drv_referee_port.h"
/**
 * @brief  绑定 UART 并启动本模块 DMA 接收。
 * @param  uart         本模块独占的 UART 句柄。
 * @return true 表示启动成功；false 表示绑定或接收启动失败。
 */
bool app_task_referee_port_start(UART_HandleTypeDef *uart);
/**
 * @brief  停止本模块接收并释放 UART 回调绑定。
 */
void app_task_referee_port_stop(void);
#endif
