#ifndef APP_CAN_WIRE_H
#define APP_CAN_WIRE_H
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include "lib_physical.h"

/**
 * @brief  按小端读取一个无符号 16 位整数。
 * @param  p            输入缓冲区，至少 2 字节，须非 NULL。
 * @return 解码后的 16 位整数。
 */
static inline uint16_t wire_u16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

/**
 * @brief  按小端读取一个有符号 16 位整数。
 * @param  p            输入缓冲区，至少 2 字节，须非 NULL。
 * @return 解码后的 16 位整数。
 */
static inline int16_t wire_i16(const uint8_t *p)
{
    uint16_t u = wire_u16(p);
    return (int16_t)(u < 32768U ? (int32_t)u : (int32_t)u - 65536);
}

/**
 * @brief  按小端写入一个无符号 16 位整数。
 * @param  p            输出缓冲区，至少 2 字节，须非 NULL。
 * @param  u            待写入整数。
 */
static inline void wire_put_u16(uint8_t *p, uint16_t u)
{
    p[0] = (uint8_t)u;
    p[1] = (uint8_t)(u >> 8);
}

/**
 * @brief  按小端写入一个有符号 16 位整数。
 * @param  p            输出缓冲区，至少 2 字节，须非 NULL。
 * @param  v            待写入整数。
 */
static inline void wire_put_i16(uint8_t *p, int16_t v)
{
    wire_put_u16(p, (uint16_t)v);
}

/**
 * @brief  将物理量量化为有符号 16 位整数并按小端写入。
 * @param  p            输出缓冲区，至少 2 字节，须非 NULL。
 * @param  value        待量化的有限物理量。
 * @param  step         每个整数编码对应的物理量，须为正有限数。
 * @return true 表示写入成功；false 表示 value 非有限数，缓冲区不变。
 * @note   按最近整数舍入，超出 int16 范围时饱和。
 */
static inline bool wire_quantize(uint8_t *p, float value, float step)
{
    if (!isfinite(value))
    {
        return false;
    }
    wire_put_i16(p, lib_quantize_i16(value, step));
    return true;
}

/* Kept as convenient test/value layouts; codecs never memcpy structs to wire. */
typedef struct
{
    int16_t vx, vy, vz, power_pct;
} wire_chassis_speed_cmd_t;

typedef struct
{
    int16_t speed, steer_angle;
} wire_chassis_ackermann_cmd_t;

typedef struct
{
    int16_t vx, vy, wz, gimbal_angle;
} wire_chassis_follow_cmd_t;

typedef wire_chassis_speed_cmd_t wire_gimbal_radar_cmd_t;
#endif
