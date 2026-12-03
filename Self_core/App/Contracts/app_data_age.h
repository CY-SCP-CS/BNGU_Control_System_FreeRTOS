/** @file app_data_age.h
 * @brief Wrap-safe age checks on the 1 kHz kernel timebase; no RTOS/HAL dependency.
 * @note Limits and real sample intervals must be below 2^31 ticks. Timestamp zero is valid.
 */
#ifndef APP_DATA_AGE_H
#define APP_DATA_AGE_H
#include <stdbool.h>
#include <stdint.h>
#include "app_feedback_data.h"
#include "app_vehicle_config.h"

/**
 * @brief  根据有效标志和可回绕的 tick 差判断数据时效。
 * @param  valid        源数据有效标志。
 * @param  sampled      源采样 tick，零也是有效时间。
 * @param  now          当前 tick，1 tick = 1 ms。
 * @param  limit        允许的最大年龄，单位 tick，包含边界。
 * @return true 表示有效且未过期，否则返回 false。
 * @note   时限与实际间隔须小于 2^31 tick。
 */
static inline bool app_data_fresh(bool valid, uint32_t sampled, uint32_t now, uint32_t limit)
{
    return valid && (uint32_t)(now - sampled) <= limit;
}

/**
 * @brief  检查指定连续电机反馈是否全部有效且未过期。
 * @param  feedback     电机反馈快照，须非 NULL。
 * @param  first        首个电机索引。
 * @param  count        连续电机个数；调用者保证索引范围有效。
 * @param  now          当前内核 tick，1 tick = 1 ms。
 * @return true 表示全部有效，空区间也返回 true；否则返回 false。
 */
static inline bool app_motor_feedback_fresh(const app_can_feedback_t *feedback, unsigned first,
                                            unsigned count, uint32_t now)
{
    for (unsigned i = first; i < first + count; ++i)
    {
        if (!app_data_fresh(feedback->motor_valid[i], feedback->motor_tick[i], now,
                            APP_INPUT_MOTOR_MAX_AGE_MS))
        {
            return false;
        }
    }
    return true;
}

/**
 * @brief  从命令有效掩码中保留未过期的位。
 * @param  valid        六类命令的有效位掩码。
 * @param  ticks        六类命令各自的更新时间，数组长度为 6。
 * @param  now          当前内核 tick，1 tick = 1 ms。
 * @return 通过 APP_INPUT_CAN_MAX_AGE_MS 检查的有效位掩码。
 */
static inline uint8_t app_command_fresh_mask(uint8_t valid, const uint32_t ticks[6], uint32_t now)
{
    uint8_t result = 0;
    for (unsigned i = 0; i < 6; ++i)
    {
        if (app_data_fresh(valid & (1U << i), ticks[i], now, APP_INPUT_CAN_MAX_AGE_MS))
        {
            result |= (uint8_t)(1U << i);
        }
    }
    return result;
}
#endif
