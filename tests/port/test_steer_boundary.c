/* Offline regression for chassis steering only. No HAL or hardware access. */
#include "app_sentry_chassis.h"
#include "App/Vehicles/Sentry/Config/app_sentry_common.h"
#include "App/Vehicles/Sentry/Contracts/app_motor_role.h"
#include "lib_physical.h"
#include "lib_math.h"
#include <math.h>
#include <stdio.h>

static int check_case(unsigned index, int side, int crossing)
{
    app_chassis_input_t in = {0};
    app_chassis_output_t out = {0};
    app_sentry_chassis_init();
    in.command_valid = in.feedback.power_valid = 1;
    in.tick = in.command_tick = in.feedback.power_tick = 100;
    in.feedback.power.power_w = 20;
    in.feedback.power.voltage_v = 24;
    for (unsigned i = 0; i < CHASSIS_MOTOR_COUNT; ++i) {
        in.feedback.motor_valid[i] = 1;
        in.feedback.motor_tick[i] = in.tick;
    }
    float zero = index == M_STEER_L ? SENTRY_SWERVE_0_OFFSET : SENTRY_SWERVE_1_OFFSET;
    float cal = index == M_STEER_L ? SENTRY_SWERVE_L_CAL_ANGLE : SENTRY_SWERVE_R_CAL_ANGLE;
    float dir = index == M_STEER_L ? SENTRY_STEER_L_DIRECTION : SENTRY_STEER_R_DIRECTION;
    float requested = side * (crossing ? 179.f : -1.f) * LIB_PI / 180.f;
    float angle = zero * LIB_RAD_PER_ENC13 + (requested - cal) / dir;
    in.feedback.motor[index].angle_rad = fmodf(angle + 2.f * LIB_PI, 2.f * LIB_PI);
    in.can.speed.vx = crossing ? -1.f : 1.f;
    in.can.speed.vy = side * (crossing ? -.017f : .017f);
    in.can.speed.power_pct = 1.f;
    app_sentry_chassis_ctrl(&in, &out);
    float measured = out.state.wheel_cur[index - M_STEER_L].steer_angle;
    float target = atan2f(in.can.speed.vy, in.can.speed.vx);
    float error = lib_get_shortest_path(target, measured);
    int ok = fabsf(error) < .04f && error * dir * out.current[index] > 0;
    printf("%s %-5s actual=%8.3f target=%8.3f short=%7.3f output=%6d %s\n",
           index == M_STEER_L ? "L" : "R", crossing ? "wrap" : "near0",
           measured * 180.f / LIB_PI, target * 180.f / LIB_PI,
           error * 180.f / LIB_PI, out.current[index], ok ? "PASS" : "FAIL");
    return !ok;
}

int main(void)
{
    int failures = 0;
    for (unsigned wheel = M_STEER_L; wheel <= M_STEER_R; ++wheel)
        for (int side = -1; side <= 1; side += 2)
            for (int wrap = 0; wrap <= 1; ++wrap)
                failures += check_case(wheel, side, wrap);
    printf("%d failures in 8 cases\n", failures);
    return failures != 0;
}
