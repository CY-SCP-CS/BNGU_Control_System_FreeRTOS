/** @file test_contracts.c
 * @brief SI 边界、CAN 量化和裁判多实例回归。
 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "lib_physical.h"
#include "sentry_control_internal.h"
#include "app_vehicle_can.h"
#include "app_core_protocol.h"
#include "drv_referee.h"
int main(void)
{
    assert(lib_quantize_i16(NAN, .001f) == 0);
    assert(lib_quantize_i16(1000, .001f) == 32767);
    assert(lib_quantize_i16(-1000, .001f) == -32768);
    for (int raw = -32768; raw <= 32767; raw++)
    {
        assert(lib_quantize_i16(raw * .001f, .001f) == raw);
        assert(lib_quantize_i16(raw * .0001f, .0001f) == raw);
        assert(lib_rad_s_to_rpm_i16(raw * LIB_RAD_S_PER_RPM) == raw);
    }
    assert(lib_rad_s_to_rpm_i16(NAN) == 0);
    assert(lib_rad_s_to_rpm_i16(1e6f) == 32767);
    assert(lib_rad_s_to_rpm_i16(-1e6f) == -32768);
    assert(lib_round_u16(NAN) == 0 && lib_round_u16(INFINITY) == 0);
    assert(lib_round_u16(-1) == 0 && lib_round_u16(1e6f) == 65535);
    assert(lib_round_u16(1.5f) == 2);
    assert(lib_rad_to_enc13_round(NAN) == 0);
    assert(lib_to_centi_u16(-1) == 0 && lib_to_centi_u16(1e6f) == 65535);
    assert(lib_to_centi_u16(12.34f) == 1234);
    assert(lib_to_centi_u16(655.35f) == 65535);
    assert(fabsf(lib_m_s2_to_g(LIB_STANDARD_GRAVITY_M_S2) - 1.0f) < 1e-6f);
    app_can_feedback_t feedback = {0};
    drv_motor_data_t old[APP_MOTOR_FEEDBACK_CAPACITY] = {0};
    for (int raw = 0; raw < 8192; raw++)
    {
        feedback.motor[0].angle_rad = raw * LIB_RAD_PER_ENC13;
        sentry_motor_feedback(feedback.motor, old, APP_MOTOR_FEEDBACK_CAPACITY);
        assert(old[0].angle == raw);
    }
    for (int raw = -32768; raw <= 32767; raw++)
    {
        int16_t wire[4] = {(int16_t)raw, (int16_t)-raw, 123, 10000};
        app_can_frame_t input_frame = {.bus = 1, .std_id = 0x111, .dlc = 8};
        memcpy(input_frame.data, wire, sizeof(wire));
        app_can_ctrl_msg_t received;
        assert(app_core_can_decode(&input_frame, &feedback, &received) == APP_VEHICLE_CAN_COMMAND);
        app_ctrl_can_msg_t message = {.type = APP_CAN_CHASSIS_CMD};
        message.value.chassis = received.value.speed;
        app_can_frame_t frames[APP_VEHICLE_CAN_MAX_FRAMES];
        assert(app_vehicle_can_encode(&message, frames) == 1);
        assert(memcmp(frames[0].data, wire, 8) == 0);
    }
    drv_referee_context_t first, second;
    drv_referee_init(&first);
    drv_referee_init(&second);
    first.s_stream_length = 3;
    first.s_frames = 7;
    drv_referee_reset_stream(&first);
    assert(first.s_stream_length == 0 && first.s_frames == 7);
    assert(second.s_stream_length == 0 && second.s_frames == 0);
    const uint8_t fragment[] = {0xa5, 0, 0};
    (void)drv_referee_process(&first, fragment, sizeof(fragment));
    assert(first.s_stream_length == 3 && second.s_stream_length == 0);
    puts("PASS: SI integer round trips, 65536 CAN commands, parser isolation");
    return 0;
}
