/**
 * @file    app_vehicle_can.c
 * @brief   CAN 总线分发与板级能力门控；不包含车型设备映射
 */
#include "app_vehicle_can.h"
#include "app_core_protocol.h"
#include "app_vehicle_config.h"

app_vehicle_can_result_t app_vehicle_can_decode(const app_can_frame_t *frame,
                                                app_can_feedback_t *feedback,
                                                app_can_ctrl_msg_t *command, unsigned *motor_index)
{
    if (!frame || !feedback || !command || !motor_index)
    {
        return APP_VEHICLE_CAN_INVALID;
    }
    if (frame->bus == 2)
    {
        /* Optional native IMU response has a configured bus; the codec remains common. */
        app_vehicle_can_result_t result = app_core_can_decode(frame, feedback, command);
        return result != APP_VEHICLE_CAN_IGNORED
                   ? result
                   : app_vehicle_can2_decode(frame, feedback, motor_index);
    }
    if (frame->bus != 1)
    {
        return APP_VEHICLE_CAN_IGNORED;
    }
    /* Endpoint policy is capability-based; the core codec supports both roles. */
    if (frame->std_id == 0x112 || frame->std_id == 0x120 || frame->std_id == 0x121 ||
        frame->std_id == 0x123 || frame->std_id == 0x125 || frame->std_id == 0x127 ||
        frame->std_id == 0x129)
    {
        if (!APP_BOARD_HAS_GIMBAL)
        {
            return APP_VEHICLE_CAN_IGNORED;
        }
    }
    if (frame->std_id == 0x111 || frame->std_id == 0x113 || frame->std_id == 0x115)
    {
        if (!APP_BOARD_HAS_CHASSIS)
        {
            return APP_VEHICLE_CAN_IGNORED;
        }
    }
    return app_core_can_decode(frame, feedback, command);
}

unsigned app_vehicle_can_encode(const app_ctrl_can_msg_t *message,
                                app_can_frame_t frames[APP_VEHICLE_CAN_MAX_FRAMES])
{
    if (!message || !frames)
    {
        return 0;
    }
    switch (message->type)
    {
        case APP_CAN_GIM_CURRENT:
        case APP_CAN_SHOOT_CURRENT:
        case APP_CAN_CHAS_CURRENT:
            return app_vehicle_can2_encode(message, frames);
        case APP_CAN_CHASSIS_CMD:
        case APP_CAN_GIM_FEEDBACK:
            if (!APP_BOARD_HAS_GIMBAL)
            {
                return 0;
            }
            break;
        case APP_CAN_CHAS_FEEDBACK:
            if (!APP_BOARD_HAS_CHASSIS)
            {
                return 0;
            }
            break;
        case APP_CAN_REF_HEAT:
        case APP_CAN_REF_FIELD:
        case APP_CAN_REF_ROBOT:
        case APP_CAN_REF_ID:
            if (!APP_BOARD_HAS_REFEREE)
            {
                return 0;
            }
            break;
        default:
            break;
    }
    return app_core_can_encode(message, frames);
}
