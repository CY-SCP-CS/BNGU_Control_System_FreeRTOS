/**
 * @file    app_rtos_time.h
 * @brief   测时与短临界区移植契约；实现位于 STM32 port，头文件不暴露 HAL
 */
#ifndef APP_RTOS_TIME_H
#define APP_RTOS_TIME_H
#include <stdint.h>

/**
 * @brief  读取硬件周期计数。
 * @return 当前周期计数值，可自然回绕。
 */
uint32_t app_rtos_cycles(void);                     /**< 当前硬件周期计数，计数器可自然回绕。 */
/**
 * @brief  计算从指定周期计数开始的经过时间。
 * @param  start        起始硬件周期计数。
 * @return 经过的微秒数，包含抢占和阻塞时间。
 */
uint32_t app_rtos_elapsed_us(uint32_t start);       /**< 无符号差换算 us，包含抢占和阻塞。 */
/**
 * @brief  在内核 tick hook 中更新测时锚点。
 */
void app_rtos_kernel_tick(void);                    /**< tick hook 更新硬件测时锚点。 */
/**
 * @brief  计算任务相对目标节拍的唤醒延迟。
 * @param  target       目标内核 tick。
 * @return 唤醒延迟，单位 us。
 */
uint32_t app_rtos_wakeup_delay_us(uint32_t target); /**< 目标 tick 到实际执行之间的延迟。 */
/**
 * @brief  将相邻采样的周期计数差换算为秒。
 * @param  cycles       本次采样触发周期计数。
 * @param  previous     上次采样触发周期计数。
 * @return 采样间隔，单位 s。
 */
float app_rtos_sample_dt(uint32_t cycles, uint32_t previous); /**< 相邻采样触发间隔，单位 s。 */
/**
 * @brief  保存中断屏蔽状态并进入短临界区。
 * @return 原中断屏蔽状态，须传给 app_rtos_irq_unlock() 恢复。
 * @note   临界区内不得阻塞或等待硬件。
 */
uint32_t app_rtos_irq_lock(void);       /**< 保存屏蔽状态并进入短临界区，不在其中等待。 */
/**
 * @brief  恢复进入临界区之前的中断屏蔽状态。
 * @param  key          app_rtos_irq_lock() 返回的原屏蔽状态。
 */
void app_rtos_irq_unlock(uint32_t key); /**< 恢复原屏蔽状态，不无条件打开中断。 */
/**
 * @brief  保证 FIFO 数据与索引的内存发布顺序。
 */
void app_rtos_memory_barrier(void);     /**< FIFO 字节/索引发布顺序屏障。 */

/** @brief 初始化 CPU 测时硬件，不配置业务外设或任务回调。 */
void app_rtos_port_init(void);

#endif
