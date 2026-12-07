/**
 * @file    lib_wire.h
 * @brief   小端整数读写与定点量化，不依赖设备或业务协议
 */
#ifndef LIB_WIRE_H
#define LIB_WIRE_H
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include "lib_physical.h"

/**
 * @brief  按小端读取一个无符号 16 位整数。
 * @param  p            输入缓冲区，至少 2 字节，须非 NULL。
 * @return 解码后的 16 位整数。
 */
static inline uint16_t lib_wire_read_u16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

/**
 * @brief  按小端读取一个有符号 16 位整数。
 * @param  p            输入缓冲区，至少 2 字节，须非 NULL。
 * @return 解码后的 16 位整数。
 */
static inline int16_t lib_wire_read_i16(const uint8_t *p)
{
    uint16_t u = lib_wire_read_u16(p);
    return (int16_t)(u < 32768U ? (int32_t)u : (int32_t)u - 65536);
}

/**
 * @brief  按小端写入一个无符号 16 位整数。
 * @param  p            输出缓冲区，至少 2 字节，须非 NULL。
 * @param  u            待写入整数。
 */
static inline void lib_wire_write_u16(uint8_t *p, uint16_t u)
{
    p[0] = (uint8_t)u;
    p[1] = (uint8_t)(u >> 8);
}

/**
 * @brief  按小端写入一个有符号 16 位整数。
 * @param  p            输出缓冲区，至少 2 字节，须非 NULL。
 * @param  v            待写入整数。
 */
static inline void lib_wire_write_i16(uint8_t *p, int16_t v)
{
    lib_wire_write_u16(p, (uint16_t)v);
}

/**
 * @brief  将物理量量化为有符号 16 位整数并按小端写入。
 * @param  p            输出缓冲区，至少 2 字节，须非 NULL。
 * @param  value        待量化的有限物理量。
 * @param  step         每个整数编码对应的物理量，须为正有限数。
 * @return true 表示写入成功；false 表示数值或量化步长无效，缓冲区不变。
 * @note   按最近整数舍入，超出 int16 范围时饱和。
 */
static inline bool lib_wire_quantize_i16(uint8_t *p, float value, float step)
{
    if (!isfinite(value) || !isfinite(step) || step <= 0)
    {
        return false;
    }
    lib_wire_write_i16(p, lib_quantize_i16(value, step));
    return true;
}

#endif
