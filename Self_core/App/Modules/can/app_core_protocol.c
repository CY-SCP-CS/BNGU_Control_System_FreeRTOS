#include "app_core_protocol.h"
#include "lib_math.h"
#include "lib_wire.h"
#include <string.h>

/* chassis: command payload decoding, no state or transport access. */
static uint8_t core_chassis_decode(uint32_t id, const uint8_t *b, uint8_t len,
                                   app_chassis_comm_rx_t *rx, uint8_t *mask)
{
    if (!b || !rx || !mask)
    {
        return 0;
    }
    if (id == 0x111 && len == 8)
    {
        int16_t power = lib_wire_read_i16(b + 6);
        if (power < 0 || power > 10000)
        {
            return 0;
        }
        rx->speed = (app_chassis_speed_cmd_t){lib_wire_read_i16(b) * .001f,
                                              lib_wire_read_i16(b + 2) * .001f,
                                              lib_wire_read_i16(b + 4) * .001f, power * .0001f};
        *mask = 1;
        return 1;
    }
    if (id == 0x113 && len == 4)
    {
        rx->ackermann = (app_chassis_ackermann_cmd_t){lib_wire_read_i16(b) * .001f,
                                                      lib_wire_read_i16(b + 2) * .0001f};
        *mask = 2;
        return 1;
    }
    if (id == 0x115 && len == 8)
    {
        rx->follow = (app_chassis_follow_cmd_t){.vx = lib_wire_read_i16(b) * .001f,
                                                .vy = lib_wire_read_i16(b + 2) * .001f,
                                                .wz = lib_wire_read_i16(b + 4) * .001f,
                                                .gimbal_angle = lib_wire_read_i16(b + 6) * .0001f};
        *mask = 4;
        return 1;
    }
    return 0;
}

/* gimbal: command payload decoding, no state or transport access. */
static uint8_t core_gimbal_decode(uint32_t id, const uint8_t *b, uint8_t len,
                                  app_gimbal_comm_rx_t *rx, uint8_t *mask)
{
    if (!b || !rx || !mask)
    {
        return 0;
    }
    if (id == 0x129 && len == 2)
    {
        if ((b[0] != 0 && b[0] != 255) || (b[1] != 0 && b[1] != 170 && b[1] != 255))
        {
            return 0;
        }
        rx->shoot = (app_gimbal_shoot_cmd_t){b[0], b[1]};
        *mask = APP_GIMBAL_COMM_UPDATE_SHOOT;
        return 1;
    }
    if (id == 0x120 && len == 8)
    {
        int16_t power = lib_wire_read_i16(b + 6);
        if (power < 0 || power > 10000)
        {
            return 0;
        }
        rx->radar_speed =
            (app_gimbal_radar_cmd_t){lib_wire_read_i16(b) * .001f, lib_wire_read_i16(b + 2) * .001f,
                                     lib_wire_read_i16(b + 4) * .001f, power * .0001f};
        *mask = 1;
        return 1;
    }
    if (len != 4)
    {
        return 0;
    }
    if (id == 0x121 || id == 0x125)
    {
        app_gimbal_speed_cmd_t v = {lib_wire_read_i16(b) * .001f, lib_wire_read_i16(b + 2) * .001f};
        if (id == 0x121)
        {
            rx->speed_no_shoot = v;
            *mask = APP_GIMBAL_COMM_UPDATE_SPEED_NO_SHOOT;
        }
        else
        {
            rx->speed_shoot = v;
            *mask = APP_GIMBAL_COMM_UPDATE_SPEED_SHOOT;
        }
        return 1;
    }
    if (id == 0x123 || id == 0x127)
    {
        app_gimbal_angle_cmd_t v = {lib_wire_read_i16(b) * .0001f,
                                    lib_wire_read_i16(b + 2) * .0001f};
        if (id == 0x123)
        {
            rx->angle_no_shoot = v;
            *mask = APP_GIMBAL_COMM_UPDATE_ANGLE_NO_SHOOT;
        }
        else
        {
            rx->angle_shoot = v;
            *mask = APP_GIMBAL_COMM_UPDATE_ANGLE_SHOOT;
        }
        return 1;
    }
    return 0;
}

static int ref_index(uint32_t id)
{
    switch (id)
    {
        case 0x151:
            return 0;
        case 0x153:
            return 1;
        case 0x155:
            return 2;
        case 0x157:
            return 3;
        default:
            return -1;
    }
}

static unsigned ref_length(int i)
{
    static const unsigned n[4] = {2, 8, 8, 1};
    return n[i];
}

bool app_core_referee_decode(const app_can_frame_t *f, app_core_referee_t *state)
{
    if (!f || !state || f->bus != 1)
    {
        return false;
    }
    int i = ref_index(f->std_id);
    if (i < 0 || f->dlc != ref_length(i))
    {
        return false;
    }
    app_core_referee_t v = *state;
    switch (i)
    {
        case 0:
            v.heat_remaining = lib_wire_read_i16(f->data);
            break;
        case 1:
            v.stage = f->data[0] & 15;
            v.hurt_type = f->data[0] >> 4;
            if (v.stage > 5 || (v.hurt_type != 0 && v.hurt_type != 1 && v.hurt_type != 5) ||
                (f->data[5] & 0xC0))
            {
                return false;
            }
            v.remaining_s = lib_wire_read_u16(f->data + 1);
            v.warning_level = f->data[3];
            v.warning_robot = f->data[4];
            v.flags = f->data[5];
            v.recovery_pct = f->data[6];
            v.heat_ratio = f->data[7];
            break;
        case 2:
            v.hp = lib_wire_read_u16(f->data);
            v.max_hp = lib_wire_read_u16(f->data + 2);
            v.ally_1_hp = lib_wire_read_u16(f->data + 4);
            v.ally_3_hp = lib_wire_read_u16(f->data + 6);
            break;
        case 3:
            v.robot_id = f->data[0];
            break;
    }
    v.valid_mask |= (uint8_t)(1U << i);
    v.tick[i] = f->tick;
    *state = v;
    return true;
}

bool app_core_referee_encode(uint32_t id, const app_core_referee_t *v, app_can_frame_t *out)
{
    if (!v || !out)
    {
        return false;
    }
    int i = ref_index(id);
    if (i < 0 || !(v->valid_mask & (1U << i)))
    {
        return false;
    }
    app_can_frame_t f = {.bus = 1, .std_id = id, .dlc = (uint8_t)ref_length(i), .tick = v->tick[i]};
    switch (i)
    {
        case 0:
            lib_wire_write_i16(f.data, v->heat_remaining);
            break;
        case 1:
            if (v->stage > 5 || (v->hurt_type != 0 && v->hurt_type != 1 && v->hurt_type != 5) ||
                (v->flags & 0xC0))
            {
                return false;
            }
            f.data[0] = v->stage | (v->hurt_type << 4);
            lib_wire_write_u16(f.data + 1, v->remaining_s);
            f.data[3] = v->warning_level;
            f.data[4] = v->warning_robot;
            f.data[5] = v->flags;
            f.data[6] = v->recovery_pct;
            f.data[7] = v->heat_ratio;
            break;
        case 2:
            lib_wire_write_u16(f.data, v->hp);
            lib_wire_write_u16(f.data + 2, v->max_hp);
            lib_wire_write_u16(f.data + 4, v->ally_1_hp);
            lib_wire_write_u16(f.data + 6, v->ally_3_hp);
            break;
        case 3:
            f.data[0] = v->robot_id;
            break;
    }
    *out = f;
    return true;
}

bool app_core_imu_read_request(uint8_t bus, uint8_t rid, app_can_frame_t *out)
{
    if (!out || (bus != 1 && bus != 2) || rid < 1 || rid > 4)
    {
        return false;
    }
    *out = (app_can_frame_t){.bus = bus, .std_id = 0x031, .dlc = 4, .data = {0xCC, rid, 0, 0xDD}};
    return true;
}

bool app_core_imu_euler_decode(const app_can_frame_t *f, app_core_euler_t *out)
{
    if (!f || !out || f->std_id != 0x039 || f->dlc != 8 || f->data[0] != 3 || f->data[1] != 0)
    {
        return false;
    }
    const float k = 3.14159265358979323846f / 180.0f;
    *out = (app_core_euler_t){(lib_wire_read_u16(f->data + 2) * (180.0f / 65535.0f) - 90) * k,
                              (lib_wire_read_u16(f->data + 4) * (360.0f / 65535.0f) - 180) * k,
                              (lib_wire_read_u16(f->data + 6) * (360.0f / 65535.0f) - 180) * k};
    return true;
}

bool app_core_quaternion_decode(const app_can_frame_t *f, float out[4])
{
    if (!f || !out || f->std_id != 0x233 || f->dlc != 8)
    {
        return false;
    }
    float q[4], norm = 0;
    for (unsigned i = 0; i < 4; i++)
    {
        int16_t n = lib_wire_read_i16(f->data + 2 * i);
        if (n < -30000 || n > 30000)
        {
            return false;
        }
        q[i] = n / 30000.0f;
        norm += q[i] * q[i];
    }
    if (norm < 1e-12f)
    {
        return false;
    }
    norm = sqrtf(norm);
    for (unsigned i = 0; i < 4; i++)
    {
        out[i] = q[i] / norm;
    }
    return true;
}

app_vehicle_can_result_t app_core_can_decode(const app_can_frame_t *frame,
                                             app_can_feedback_t *feedback,
                                             app_can_ctrl_msg_t *command)
{
    if (!frame || !feedback || !command)
    {
        return APP_VEHICLE_CAN_INVALID;
    }
    if (frame->bus == 1 && (frame->std_id == 0x151 || frame->std_id == 0x153 ||
                            frame->std_id == 0x155 || frame->std_id == 0x157))
    {
        return app_core_referee_decode(frame, &feedback->core_referee) ? APP_VEHICLE_CAN_AUX
                                                                       : APP_VEHICLE_CAN_INVALID;
    }
    if (frame->bus == 1 && frame->std_id == 0x233)
    {
        if (!app_core_quaternion_decode(frame, feedback->core_quaternion))
        {
            return APP_VEHICLE_CAN_INVALID;
        }
        feedback->quaternion_tick = frame->tick;
        feedback->quaternion_valid = 1;
        return APP_VEHICLE_CAN_AUX;
    }
#if APP_CAN_DM_IMU_BUS != 0
    if (frame->bus == APP_CAN_DM_IMU_BUS && frame->std_id == 0x039)
    {
        if (!app_core_imu_euler_decode(frame, &feedback->dm_euler))
        {
            return APP_VEHICLE_CAN_INVALID;
        }
        feedback->dm_tick = frame->tick;
        feedback->dm_valid = 1;
        return APP_VEHICLE_CAN_AUX;
    }
#endif

    if (frame->bus != 1)
    {
        return APP_VEHICLE_CAN_IGNORED;
    }
    *command = (app_can_ctrl_msg_t){.tick = frame->tick, .sequence = frame->sequence};
    if (frame->std_id == 0x112)
    {
        float omega;
        if (frame->dlc != 4)
        {
            return APP_VEHICLE_CAN_INVALID;
        }
        omega = lib_wire_read_i16(frame->data + 2) * .001f;
        if (!isfinite(omega))
        {
            return APP_VEHICLE_CAN_INVALID;
        }
        feedback->power.power_w = lib_wire_read_i16(frame->data) * .01f;
        feedback->power_tick = frame->tick;
        feedback->power_valid = 1;
        feedback->omega = omega;
        feedback->omega_tick = frame->tick;
        feedback->omega_valid = 1;
        return APP_VEHICLE_CAN_OMEGA;
    }
    if (frame->std_id == 0x120 || frame->std_id == 0x121 || frame->std_id == 0x125 ||
        frame->std_id == 0x123 || frame->std_id == 0x127 || frame->std_id == 0x129)
    {
        app_gimbal_comm_rx_t rx;
        if (!core_gimbal_decode(frame->std_id, frame->data, frame->dlc, &rx,
                                &command->updated_mask))
        {
            return APP_VEHICLE_CAN_INVALID;
        }
        switch (frame->std_id)
        {
            case 0x120:
                command->type = APP_CAN_CMD_RADAR_SPEED;
                command->value.radar = rx.radar_speed;
                break;
            case 0x121:
                command->type = APP_CAN_CMD_SPEED_NO_SHOOT;
                command->value.angular_velocity = rx.speed_no_shoot;
                break;
            case 0x125:
                command->type = APP_CAN_CMD_SPEED_SHOOT;
                command->value.angular_velocity = rx.speed_shoot;
                break;
            case 0x123:
                command->type = APP_CAN_CMD_ANGLE_NO_SHOOT;
                command->value.angle = rx.angle_no_shoot;
                break;
            case 0x127:
                command->type = APP_CAN_CMD_ANGLE_SHOOT;
                command->value.angle = rx.angle_shoot;
                break;
            case 0x129:
                command->type = APP_CAN_CMD_SHOOT;
                command->value.shoot = rx.shoot;
                break;
            default:
                return APP_VEHICLE_CAN_IGNORED;
        }
        return APP_VEHICLE_CAN_COMMAND;
    }
    if (frame->std_id == 0x111 || frame->std_id == 0x113 || frame->std_id == 0x115)
    {
        app_chassis_comm_rx_t rx;
        if (!core_chassis_decode(frame->std_id, frame->data, frame->dlc, &rx,
                                 &command->updated_mask))
        {
            return APP_VEHICLE_CAN_INVALID;
        }
        if (frame->std_id == 0x111)
        {
            command->type = APP_CAN_CMD_CHASSIS_SPEED;
            command->value.speed = rx.speed;
        }
        if (frame->std_id == 0x113)
        {
            command->type = APP_CAN_CMD_ACKERMANN;
            command->value.ackermann = rx.ackermann;
        }
        if (frame->std_id == 0x115)
        {
            command->type = APP_CAN_CMD_FOLLOW;
            command->value.follow = rx.follow;
        }
        return APP_VEHICLE_CAN_COMMAND;
    }
    return APP_VEHICLE_CAN_IGNORED;
}

/** @brief 向调用者的帧数组追加值副本；不持有数组指针，不分配内存。 */
static void append_frame(app_can_frame_t *frames, unsigned *count, uint8_t bus, uint32_t id,
                         const void *bytes, uint8_t dlc, const app_ctrl_can_msg_t *source)
{
    app_can_frame_t *frame = &frames[(*count)++];
    *frame = (app_can_frame_t){
        .bus = bus, .std_id = id, .dlc = dlc, .tick = source->tick, .sequence = source->sequence};
    memcpy(frame->data, bytes, dlc);
}

unsigned app_core_can_encode(const app_ctrl_can_msg_t *m,
                             app_can_frame_t frames[APP_VEHICLE_CAN_MAX_FRAMES])
{
    if (!m || !frames)
    {
        return 0;
    }
    if (m->type >= APP_CAN_REF_HEAT && m->type < APP_CAN_OUTPUT_COUNT)
    {
        app_can_frame_t f = {.std_id = m->value.core.id,
                             .bus = m->value.core.bus,
                             .dlc = m->value.core.dlc,
                             .tick = m->tick,
                             .sequence = m->sequence};
        if (f.dlc > 8)
        {
            return 0;
        }
        memcpy(f.data, m->value.core.data, f.dlc);
        if (m->type == APP_CAN_IMU_REQUEST)
        {
            if (f.std_id != 0x31 || (f.bus != 1 && f.bus != 2) || f.dlc != 4 || f.data[0] != 0xCC ||
                f.data[1] < 1 || f.data[1] > 4 || f.data[2] != 0 || f.data[3] != 0xDD)
            {
                return 0;
            }
        }
        else
        {
            static const uint32_t ids[4] = {0x151, 0x153, 0x155, 0x157};
            app_core_referee_t state = {0};
            if (f.std_id != ids[m->type - APP_CAN_REF_HEAT] || !app_core_referee_decode(&f, &state))
            {
                return 0;
            }
        }
        frames[0] = f;
        return 1;
    }

    uint8_t bytes[8] = {0};
    unsigned count = 0;

    switch (m->type)
    {
        case APP_CAN_TEST:
            memcpy(bytes, &m->sequence, 4);
            {
                uint32_t us = m->value.test_timestamp_us;
                memcpy(bytes + 4, &us, 4);
            }
            append_frame(frames, &count, 1, 0x300, bytes, 8, m);
            break;
        case APP_CAN_CHASSIS_CMD:
        {
            const app_chassis_speed_cmd_t *v = &m->value.chassis;
            if (v->power_pct < 0 || v->power_pct > 1 ||
                !lib_wire_quantize_i16(bytes, v->vx, .001f) ||
                !lib_wire_quantize_i16(bytes + 2, v->vy, .001f) ||
                !lib_wire_quantize_i16(bytes + 4, v->vz, .001f) ||
                !lib_wire_quantize_i16(bytes + 6, v->power_pct, .0001f))
            {
                return 0;
            }
            append_frame(frames, &count, 1, 0x111, bytes, 8, m);
        }
        break;
        case APP_CAN_GIM_FEEDBACK:
        {
            if (!isfinite(m->value.gimbal.yaw_rate) || !isfinite(m->value.gimbal.pitch_rate) ||
                !isfinite(m->value.gimbal.yaw) || !isfinite(m->value.gimbal.pitch) ||
                !isfinite(m->value.gimbal.quat.q0) || !isfinite(m->value.gimbal.quat.q1) ||
                !isfinite(m->value.gimbal.quat.q2) || !isfinite(m->value.gimbal.quat.q3))
            {
                return 0;
            }
            lib_wire_quantize_i16(bytes, m->value.gimbal.yaw_rate, .001f);
            lib_wire_quantize_i16(bytes + 2, m->value.gimbal.pitch_rate, .001f);
            append_frame(frames, &count, 1, 0x122, bytes, 4, m);
            lib_wire_quantize_i16(bytes, lib_rad_norm(m->value.gimbal.yaw), .0001f);
            lib_wire_quantize_i16(bytes + 2, lib_rad_norm(m->value.gimbal.pitch), .0001f);
            append_frame(frames, &count, 1, 0x124, bytes, 4, m);
            float q[4] = {m->value.gimbal.quat.q0, m->value.gimbal.quat.q1, m->value.gimbal.quat.q2,
                          m->value.gimbal.quat.q3};
            float norm = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
            if (!isfinite(norm) || norm < 1e-6f)
            {
                return 0;
            }
            for (unsigned i = 0; i < 4; i++)
            {
                lib_wire_quantize_i16(bytes + 2 * i, q[i] / norm, 1.0f / 30000.0f);
            }
            append_frame(frames, &count, 1, 0x233, bytes, 8, m);
            break;
        }
        case APP_CAN_CHAS_FEEDBACK:
        {
            if (!lib_wire_quantize_i16(bytes, m->value.chassis_state.power, .01f) ||
                !lib_wire_quantize_i16(bytes + 2, m->value.chassis_state.omega, .001f))
            {
                return 0;
            }
            append_frame(frames, &count, 1, 0x112, bytes, 4, m);
            break;
        }
        default:
            return 0;
    }
    return count;
}
