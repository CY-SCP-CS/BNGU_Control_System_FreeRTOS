/**
 * @file    sentry_control_internal.h
 * @brief   哨兵算法共用的旧尺度数据与反馈装配；不对其他车型提供服务
 * @note    单位换算由 Lib 提供，电机和功率计数据类型由 Drv 定义。
 */
#ifndef SENTRY_CONTROL_INTERNAL_H
#define SENTRY_CONTROL_INTERNAL_H
#include "app_feedback_data.h"
#include "App/Vehicles/Sentry/Contracts/app_motor_role.h"
#include "drv_motor.h"
#include "drv_power_measure.h"
#include "lib_physical.h"
#include <string.h>

_Static_assert(GIMBAL_MOTOR_COUNT <= APP_MOTOR_FEEDBACK_CAPACITY, "gimbal feedback capacity");
_Static_assert(CHASSIS_MOTOR_COUNT <= APP_MOTOR_FEEDBACK_CAPACITY, "chassis feedback capacity");

/* 旧算法角速度整数尺度；仅用于哨兵内部兼容，不定义线缆协议。 */
#define SENTRY_CONTROL_OMEGA_RAD_S_PER_LSB 0.001f

typedef struct
{
    int16_t vx;        // x 方向速度，单位 mm/s，向前为正。
    int16_t vy;        // y 方向速度，单位 mm/s，向左为正。
    int16_t vz;        // z 轴角速度 ÷ 0.001 rad/s，逆时针为正。
    int16_t power_pct; // 功率百分比 × 100，当前由底盘协议保留。
} sentry_chassis_command_raw_t;

/**
 * @brief  为现有电机 PID 恢复编码器和 RPM 尺度，不复制整车反馈。
 * @param  src   物理量反馈数组，至少 count 项。
 * @param  dst   输出电机数据数组，至少 count 项。
 * @param  count 当前机构实际使用的电机个数。
 */
static inline void sentry_motor_feedback(const app_motor_feedback_t *src, drv_motor_data_t *dst,
                                         unsigned count)
{
    memset(dst, 0, count * sizeof(*dst));
    for (unsigned i = 0; i < count; ++i)
    {
        dst[i].angle = lib_rad_to_enc13_round(src[i].angle_rad);
        dst[i].speed = lib_rad_s_to_rpm_i16(src[i].speed_rad_s);
        dst[i].current = src[i].effort_raw;
        dst[i].temperature = (uint8_t)src[i].temperature_c;
    }
}

/**
 * @brief  恢复既有功率算法的百分之一单位尺度。
 * @param  src  输入功率反馈，单位 V、A、W。
 * @return 驱动数据值；仅恢复数值尺度，不解析设备协议。
 */
static inline drv_power_data_t sentry_power_feedback(const app_power_feedback_t *src)
{
    return (drv_power_data_t){.bat_v = lib_to_centi_u16(src->voltage_v),
                              .bat_i = lib_to_centi_u16(src->current_a),
                              .power = src->power_w};
}
#endif
