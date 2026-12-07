/**
 * @file    app_vehicle_can.h
 * @brief   公共 CAN 分发接口与车型 CAN2 映射契约；不发送、不操作队列或硬件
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
/* 预留四帧容量，当前云台反馈生成三帧；返回实际帧数，0 表示非法或不支持。 */
#define APP_VEHICLE_CAN_MAX_FRAMES 4U
/**
 * @brief  将控制结果编码为本板需要发送的 CAN 帧。
 * @param  message      输入控制结果，字段单位见消息契约。
 * @param  frames       输出数组，至少 APP_VEHICLE_CAN_MAX_FRAMES 个元素。
 * @return 实际帧数；0 表示不支持或参数无效。
 */
unsigned app_vehicle_can_encode(const app_ctrl_can_msg_t *message,
                                app_can_frame_t frames[APP_VEHICLE_CAN_MAX_FRAMES]);
/**
 * @brief  解码选定车型的 CAN2 设备反馈，由车型实现。
 * @param  frame        输入设备帧；其他总线返回 IGNORED。
 * @param  feedback     输出设备反馈；仅更新成功解码的字段。
 * @param  motor_index  MOTOR 结果时有效的电机槽位索引。
 * @return MOTOR、POWER、INVALID 或 IGNORED。
 */
app_vehicle_can_result_t app_vehicle_can2_decode(const app_can_frame_t *frame,
                                                 app_can_feedback_t *feedback,
                                                 unsigned *motor_index);
/**
 * @brief  按选定车型的设备连接组合 CAN2 电流帧，由车型实现。
 * @param  message 输入机构电流结果，协议 raw 单位。
 * @param  frames  输出数组，至少 APP_VEHICLE_CAN_MAX_FRAMES 项。
 * @return 实际设备帧数；不支持的消息返回 0。
 */
unsigned app_vehicle_can2_encode(const app_ctrl_can_msg_t *message,
                                 app_can_frame_t frames[APP_VEHICLE_CAN_MAX_FRAMES]);
#endif
