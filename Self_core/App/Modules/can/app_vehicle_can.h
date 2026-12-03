/**
 * @file    app_vehicle_can.h
 * @brief   车型 CAN 协议编解码；纯值转换，不发送、不操作队列或硬件
 */
#ifndef APP_VEHICLE_CAN_H
#define APP_VEHICLE_CAN_H
#include "App/Modules/can/app_can_data.h"
#include "app_feedback_data.h"
#ifndef APP_CAN_DM_IMU_BUS
#define APP_CAN_DM_IMU_BUS 0
#endif
#if APP_CAN_DM_IMU_BUS < 0 || APP_CAN_DM_IMU_BUS > 2
#error "APP_CAN_DM_IMU_BUS must be 0 (disabled), 1 or 2"
#endif

typedef enum
{
    APP_VEHICLE_CAN_IGNORED,
    APP_VEHICLE_CAN_AUX,
    APP_VEHICLE_CAN_INVALID,
    APP_VEHICLE_CAN_MOTOR,
    APP_VEHICLE_CAN_POWER,
    APP_VEHICLE_CAN_OMEGA,
    APP_VEHICLE_CAN_COMMAND
} app_vehicle_can_result_t;

/**
 * @brief 单帧解包；返回更新类别，只有 MOTOR 返回时 motor_index 有效。
 * @param  frame        输入帧，包含总线、ID、DLC、数据和接收 tick。
 * @param  feedback     输入及输出反馈快照。
 * @param  command      解码到的控制指令，仅 COMMAND 结果时消费。
 * @param  motor_index  输出电机索引，仅 MOTOR 结果时有效。
 * @return 解码结果类别，含忽略、无效、反馈更新或控制指令。
 */
app_vehicle_can_result_t app_vehicle_can_decode(const app_can_frame_t *frame,
                                                app_can_feedback_t *feedback,
                                                app_can_ctrl_msg_t *command, unsigned *motor_index);
/* 一个控制结果最多编码为四帧（云台反馈）。调用者提供完整数组，返回实际帧数；0 表示非法结果。 */
#define APP_VEHICLE_CAN_MAX_FRAMES 4U
/**
 * @brief  将控制结果编码为本板需要发送的 CAN 帧。
 * @param  message      输入控制结果，字段单位见消息契约。
 * @param  frames       输出数组，至少 APP_VEHICLE_CAN_MAX_FRAMES 个元素。
 * @return 实际帧数；0 表示不支持或参数无效。
 */
unsigned app_vehicle_can_encode(const app_ctrl_can_msg_t *message,
                                app_can_frame_t frames[APP_VEHICLE_CAN_MAX_FRAMES]);
#endif
