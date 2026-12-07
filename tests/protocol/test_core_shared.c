/** @file test_core_shared.c
 * @brief Link the common core codec without any vehicle implementation.
 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "app_core_protocol.h"

int main(void)
{
    app_can_feedback_t feedback = {0};
    app_can_ctrl_msg_t command;
    app_can_frame_t frame = {.bus = 1,
                             .std_id = 0x111,
                             .dlc = 8,
                             .tick = 42,
                             .sequence = 7,
                             .data = {0xE8, 0x03, 0, 0, 0, 0, 0x10, 0x27}};
    assert(app_core_can_decode(&frame, &feedback, &command) == APP_VEHICLE_CAN_COMMAND);
    assert(command.type == APP_CAN_CMD_CHASSIS_SPEED);
    assert(fabsf(command.value.speed.vx - 1.0f) < 1e-6f);
    assert(command.tick == 42 && command.sequence == 7);
    frame.std_id = 0x121;
    frame.dlc = 4;
    assert(app_core_can_decode(&frame, &feedback, &command) == APP_VEHICLE_CAN_COMMAND);
    assert(command.type == APP_CAN_CMD_SPEED_NO_SHOOT);
    assert(fabsf(command.value.angular_velocity.yaw_rate - 1.0f) < 1e-6f);
    frame.dlc = 3;
    assert(app_core_can_decode(&frame, &feedback, &command) == APP_VEHICLE_CAN_INVALID);
    frame.bus = 2;
    frame.std_id = 0x205;
    frame.dlc = 8;
    assert(app_core_can_decode(&frame, &feedback, &command) == APP_VEHICLE_CAN_IGNORED);

    app_can_frame_t frames[APP_VEHICLE_CAN_MAX_FRAMES];
    app_ctrl_can_msg_t output = {.type = APP_CAN_GIM_FEEDBACK, .tick = 12, .sequence = 13};
    output.value.gimbal.quat.q0 = 1;
    assert(app_core_can_encode(&output, frames) == 3);
    assert(frames[0].std_id == 0x122 && frames[1].std_id == 0x124 && frames[2].std_id == 0x233);
    assert(frames[0].bus == 1 && frames[0].tick == 12 && frames[0].sequence == 13);
    output.type = APP_CAN_CHAS_FEEDBACK;
    output.value.chassis_state.power = 12.34f;
    output.value.chassis_state.omega = 1;
    assert(app_core_can_encode(&output, frames) == 1 && frames[0].std_id == 0x112);
    assert(frames[0].data[0] == 0xD2 && frames[0].data[1] == 0x04);
    assert(frames[0].data[2] == 0xE8 && frames[0].data[3] == 0x03);
    output.type = APP_CAN_GIM_CURRENT;
    assert(app_core_can_encode(&output, frames) == 0);
    output.type = APP_CAN_REF_ROBOT;
    output.value.core.id = 0x155;
    output.value.core.bus = 1;
    output.value.core.dlc = 8;
    assert(app_core_can_encode(&output, frames) == 1 && frames[0].std_id == 0x155);
    puts("PASS common core CAN: both roles, exact bytes, metadata; no linked vehicle "
         "implementation");
    return 0;
}
