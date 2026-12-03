/**
 * @file    app_task_log_internal.h
 * @brief   log 模块的任务入口与生命周期，仅实现和系统装配使用。
 */
#ifndef APP_TASK_LOG_INTERNAL_H
#define APP_TASK_LOG_INTERNAL_H
#include "app_task_log.h"
#include <stdint.h>

/**
 * @brief  运行独占 UART1 的日志任务。
 * @param[in] argument CMSIS 任务参数，当前创建时为 NULL，不保留或使用。
 * @return 无返回值；任务持续运行。
 * @note   由任务清单创建，业务调用者不直接执行此入口。
 */
void Start_sys_log_Task(void *argument);
/**
 * @brief  创建本模块通信对象并复位初始状态。
 * @return true=创建成功；false=创建失败，由装配统一回滚。
 * @note   仅内核就绪、调度器启动前调用。
 */
bool app_task_log_init(void);
/**
 * @brief  删除启动阶段已创建的通信对象。
 * @return 无返回值；空句柄安全跳过。
 * @note   仅启动失败回滚调用，必须先终止已创建任务。
 */
void app_task_log_deinit(void);

/* 模块端口协作接口，仅本模块和装配层使用。 */
typedef enum
{
    APP_LOG_TX_OK,         /**< 本机发送完成，缓冲可复用。 */
    APP_LOG_TX_FAILED,     /**< 发送失败但已确认终止，缓冲可复用。 */
    APP_LOG_TX_BUFFER_BUSY /**< 无法确认终止，调用者必须保留缓冲。 */
} app_log_tx_result_t;

/** @brief 板级装配注册 UART1 事务回调；UART1 由日志任务独占。 */
void app_task_log_port_init(void);
/**
 * @brief 等待完成/错误；超时按报文长度及波特率计算，返回前尝试确认中止。
 * @param  bytes        发送缓冲区，在异步完成或确认终止前保持有效。
 * @param  len          待发送的字节数。
 * @return APP_LOG_TX_OK 表示发送完成；FAILED 表示失败且缓冲可复用；BUFFER_BUSY 表示仍须保留缓冲。
 */
app_log_tx_result_t app_rtos_uart_send(uint8_t *bytes, uint16_t len);

#endif
