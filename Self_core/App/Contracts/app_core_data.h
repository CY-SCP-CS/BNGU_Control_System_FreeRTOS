/** Shared referee and attitude values. Wire codecs live in Modules/can. */
#ifndef APP_CORE_DATA_H
#define APP_CORE_DATA_H
#include <stdint.h>

typedef struct
{
    int16_t heat_remaining;
    uint8_t stage, hurt_type, warning_level, warning_robot, flags, recovery_pct, heat_ratio;
    uint16_t remaining_s, hp, max_hp, ally_1_hp, ally_3_hp;
    uint8_t robot_id, valid_mask;
    uint32_t tick[4];
} app_core_referee_t;

typedef struct
{
    float pitch, yaw, roll;
} app_core_euler_t;

#endif
