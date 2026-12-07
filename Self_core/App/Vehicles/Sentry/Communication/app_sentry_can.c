/**
 * @file    app_sentry_can.c
 * @brief   哨兵 CAN2 设备 ID、反馈槽位与电流发送组合；设备格式复用 Drv
 */
#include "app_vehicle_can.h"
#include "App/Vehicles/Sentry/Config/app_sentry_common.h"
#include "App/Vehicles/Sentry/Contracts/app_motor_role.h"
#include "app_vehicle_config.h"
#include "drv_motor.h"
#include "drv_power_measure.h"
#include "lib_physical.h"
#include <math.h>

app_vehicle_can_result_t app_vehicle_can2_decode(const app_can_frame_t *frame,
                                                 app_can_feedback_t *feedback,
                                                 unsigned *motor_index)
{
    if (!frame || !feedback || !motor_index)
    {
        return APP_VEHICLE_CAN_INVALID;
    }
    if (frame->bus != 2)
    {
        return APP_VEHICLE_CAN_IGNORED;
    }

    int index = -1;
#if APP_BOARD_HAS_GIMBAL
    /* 云台反馈索引：大 yaw、小 yaw、pitch、左摩擦、拨弹、右摩擦。 */
    const uint16_t ids[GIMBAL_MOTOR_COUNT] = {
        [MOTOR_YAW_L] = SENTRY_CAN_GIMBAL_L_YAW, [MOTOR_YAW_S] = SENTRY_CAN_GIMBAL_S_YAW,
        [MOTOR_PITCH] = SENTRY_CAN_GIMBAL_PITCH, [MOTOR_FRIC_L] = SENTRY_CAN_GIMBAL_F1,
        [MOTOR_DISC] = SENTRY_CAN_GIMBAL_D1,     [MOTOR_FRIC_R] = SENTRY_CAN_GIMBAL_F2};
    for (unsigned i = 0; i < GIMBAL_MOTOR_COUNT; i++)
    {
        if (frame->std_id == ids[i])
        {
            index = (int)i;
        }
    }
#else
    /* 底盘反馈索引：右驱动、左驱动、左舵向、右舵向。 */
    const uint16_t ids[CHASSIS_MOTOR_COUNT] = {[M_DRIVE_R] = SENTRY_CAN_CHASSIS_DRIVE_R,
                                               [M_DRIVE_L] = SENTRY_CAN_CHASSIS_DRIVE_L,
                                               [M_STEER_L] = SENTRY_CAN_CHASSIS_STEER_L,
                                               [M_STEER_R] = SENTRY_CAN_CHASSIS_STEER_R};
    for (unsigned i = 0; i < CHASSIS_MOTOR_COUNT; i++)
    {
        if (frame->std_id == ids[i])
        {
            index = (int)i;
        }
    }
    if (frame->std_id == SENTRY_CAN_CHASSIS_POWER)
    {
        if (frame->dlc != 8)
        {
            return APP_VEHICLE_CAN_INVALID;
        }
        drv_power_data_t raw;
        drv_power_solve(frame->data, &raw);
        app_power_feedback_t power = {raw.bat_v * .01f, raw.bat_i * .01f, raw.power};
        if (power.voltage_v < 5 || power.voltage_v > 60 || !isfinite(power.power_w))
        {
            return APP_VEHICLE_CAN_INVALID;
        }
        feedback->power = power;
        feedback->power_tick = frame->tick;
        feedback->power_valid = 1;
        return APP_VEHICLE_CAN_POWER;
    }
#endif
    if (index >= 0 && frame->dlc == 8)
    {
        drv_motor_data_t raw;
        drv_motor_solve_dji(frame->data, &raw);
        if (raw.angle > 8191)
        {
            return APP_VEHICLE_CAN_INVALID;
        }
        app_motor_feedback_t data = {raw.angle * LIB_RAD_PER_ENC13, raw.speed * LIB_RAD_S_PER_RPM,
                                     raw.current, raw.temperature};
        feedback->motor[index] = data;
        feedback->motor_tick[index] = frame->tick;
        feedback->motor_valid[index] = 1;
        *motor_index = (unsigned)index;
        return APP_VEHICLE_CAN_MOTOR;
    }
    else if (index >= 0)
    {
        return APP_VEHICLE_CAN_INVALID;
    }
    return APP_VEHICLE_CAN_IGNORED;
}

unsigned app_vehicle_can2_encode(const app_ctrl_can_msg_t *message,
                                 app_can_frame_t frames[APP_VEHICLE_CAN_MAX_FRAMES])
{
    if (!message || !frames)
    {
        return 0;
    }
    const int16_t *current = message->value.current;
#if APP_BOARD_HAS_GIMBAL
    uint32_t id;
    if (message->type == APP_CAN_GIM_CURRENT)
    {
        id = SENTRY_CAN_GIMBAL_TX_YAW;
    }
    else if (message->type == APP_CAN_SHOOT_CURRENT)
    {
        id = SENTRY_CAN_GIMBAL_TX_LAUNCH;
    }
    else
    {
        return 0;
    }
    frames[0] = (app_can_frame_t){
        .bus = 2, .std_id = id, .dlc = 8, .tick = message->tick, .sequence = message->sequence};
    for (uint8_t slot = 0; slot < 3; ++slot)
    {
        drv_motor_set_dji(frames[0].data, slot, current[slot]);
    }
    return 1;
#else
    if (message->type != APP_CAN_CHAS_CURRENT)
    {
        return 0;
    }
    frames[0] = (app_can_frame_t){.bus = 2,
                                  .std_id = SENTRY_CAN_CHASSIS_TX_DRIVE,
                                  .dlc = 8,
                                  .tick = message->tick,
                                  .sequence = message->sequence};
    frames[1] = (app_can_frame_t){.bus = 2,
                                  .std_id = SENTRY_CAN_CHASSIS_TX_STEER,
                                  .dlc = 8,
                                  .tick = message->tick,
                                  .sequence = message->sequence};
    for (uint8_t slot = 0; slot < 2; ++slot)
    {
        drv_motor_set_dji(frames[0].data, slot, current[slot]);
        drv_motor_set_dji(frames[1].data, slot, current[slot + 2]);
    }
    return 2;
#endif
}
