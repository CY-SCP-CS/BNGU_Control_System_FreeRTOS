/**
 * @file    sentry_control_internal.h
 * @brief   哨兵算法共用的旧尺度数据与反馈装配；不对其他车型提供服务
 * @note    单位换算由 Lib 提供，电机和功率计数据类型由 Drv 定义。
 */
#ifndef SENTRY_CONTROL_INTERNAL_H
#define SENTRY_CONTROL_INTERNAL_H
#include "app_feedback_data.h"
#include "drv_motor.h"
#include "drv_power_measure.h"
#include "lib_physical.h"
#include <string.h>

/* 旧算法角速度整数尺度；仅用于哨兵内部兼容，不定义线缆协议。 */
#define SENTRY_CONTROL_OMEGA_RAD_S_PER_LSB 0.001f

typedef struct
{
    int16_t vx;        // x 方向速度，单位 mm/s，向前为正。
    int16_t vy;        // y 方向速度，单位 mm/s，向左为正。
    int16_t vz;        // z 轴角速度 ÷ 0.001 rad/s，逆时针为正。
    int16_t power_pct; // 功率百分比 × 100，当前由底盘协议保留。
} legacy_chassis_speed_cmd_t;

typedef struct
{
    drv_motor_data_t motor[GIMBAL_MOTOR_COUNT]; // 最大反馈槽数；槽位含义见 app_motor_role.h。
    uint32_t motor_tick[GIMBAL_MOTOR_COUNT];  // 各电机最近有效反馈的接收时间戳。
    uint8_t motor_valid[GIMBAL_MOTOR_COUNT];  // 各电机是否已收到有效反馈。
    drv_power_data_t power; // 底盘 CAN2 0x212 功率计反馈，含协议电压/电流及 W 功率。
    uint32_t power_tick,  // 最近有效功率计反馈的接收时间戳。
        omega_tick;       // 云台收到的最近有效 CAN1 0x112 时间戳。
    float omega;          // 底盘对地角速度反馈，单位 rad/s。
    uint8_t power_valid,  // 是否已收到有效功率计反馈。
        omega_valid;      // 是否已收到有效底盘角速度反馈。
} legacy_can_feedback_t;

/** @brief 恢复旧算法需要的编码器、RPM 与功率计原始尺度。
 * @param[in] src 完整 SI 反馈副本，非 NULL，不保留地址。
 * @param[out] dst 完整旧尺度反馈，非 NULL，全部覆盖。
 * @return 无返回值。调用者保证输入来自已校验设备边界。
 * @note 纯同步函数；无锁；由各控制任务独占自己的目标缓冲。 */
static inline void sentry_control_feedback(const app_can_feedback_t *src, legacy_can_feedback_t *dst)
{
    memset(dst, 0, sizeof(*dst));
    for (unsigned i = 0; i < GIMBAL_MOTOR_COUNT; i++)
    {
        dst->motor[i].angle = lib_rad_to_enc13_round(src->motor[i].angle_rad);
        dst->motor[i].speed = lib_rad_s_to_rpm_i16(src->motor[i].speed_rad_s);
        dst->motor[i].current = src->motor[i].effort_raw;
        dst->motor[i].temperature = (uint8_t)src->motor[i].temperature_c;
        dst->motor_tick[i] = src->motor_tick[i];
        dst->motor_valid[i] = src->motor_valid[i];
    }
    dst->power.bat_v = lib_to_centi_u16(src->power.voltage_v);
    dst->power.bat_i = lib_to_centi_u16(src->power.current_a);
    dst->power.power = src->power.power_w;
    dst->power_tick = src->power_tick;
    dst->power_valid = src->power_valid;
    dst->omega = src->omega;
    dst->omega_tick = src->omega_tick;
    dst->omega_valid = src->omega_valid;
}
#endif
