/**
 * @file    app_can_data.h
 * @brief   CAN 公共值类型：帧、命令、协议状态及输出消息；无调度或硬件依赖
 */
#ifndef APP_CAN_DATA_H
#define APP_CAN_DATA_H
#include <stdint.h>
#include "app_motion_data.h"
#include "lib_physical.h"

/**
 * @brief  CAN 原始帧值对象，供 CAN1 / CAN2 接收和发送队列复制
 * @note   data 持有本帧自己的载荷；有效字节数由 dlc 指定。
 *          接收帧记录接收时间和序号；发送帧继承产生它的控制结果时间和序号。
 */
typedef struct
{
    uint32_t std_id; // 标准帧 ID，范围 0x000~0x7FF。
    uint8_t bus,     // 总线编号：1=CAN1，2=CAN2。
        dlc,         // 有效载荷长度，范围 0~8 字节。
        data[8];     // 自有载荷数组，入队时复制全部结构体内容。
    uint32_t tick,   // 接收或生成该帧的系统节拍时间戳。
        sequence;    // 接收帧序号，或对应控制结果的输出序号。
} app_can_frame_t;

/** 0x120 底盘速度指令；云台在 CAN 控制源下转发给底盘。 */
typedef struct
{
    float vx;        // 云台坐标系 x 方向速度，单位 m/s。
    float vy;        // 云台坐标系 y 方向速度，单位 m/s。
    float vz;        // 底盘 z 轴角速度 ，单位 rad/s，逆时针为正。
    float power_pct; // 功率比例，无量纲，1 表示 100%，当前由底盘协议保留。
} app_gimbal_radar_cmd_t;

/** 0x121、0x125 云台目标角速度指令。 */
typedef struct
{
    float yaw_rate;   // yaw 目标角速度，单位 rad/s，左转为正。
    float pitch_rate; // pitch 目标角速度，单位 rad/s，下转为正。
} app_gimbal_speed_cmd_t;

/** 0x123、0x127 云台绝对角度指令。 */
typedef struct
{
    float yaw_abs;   // IMU yaw 绝对角度，单位 rad，左转为正。
    float pitch_abs; // IMU pitch 绝对角度，单位 rad，下转为正。
} app_gimbal_angle_cmd_t;

/** 0x129 发射机构控制指令的有效字段。 */
typedef struct
{
    uint8_t friction_switch; // 摩擦轮开关：00 关闭，FF 开启。
    uint8_t feed_state;      // 拨弹：00 正转，AA 停转，FF 反转。
} app_gimbal_shoot_cmd_t;

/** 云台板接收并解包后的完整控制数据。 */
typedef struct
{
    app_gimbal_radar_cmd_t radar_speed;    // 0x120。
    app_gimbal_speed_cmd_t speed_no_shoot; // 0x121。
    app_gimbal_angle_cmd_t angle_no_shoot; // 0x123。
    app_gimbal_speed_cmd_t speed_shoot;    // 0x125。
    app_gimbal_angle_cmd_t angle_shoot;    // 0x127。
    app_gimbal_shoot_cmd_t shoot;          // 0x129。
} app_gimbal_comm_rx_t;

/** 接收快照的更新掩码；同一周期可用按位或表示多个新指令。 */
typedef enum
{
    APP_GIMBAL_COMM_UPDATE_RADAR_SPEED = (1U << 0),    // 0x120。
    APP_GIMBAL_COMM_UPDATE_SPEED_NO_SHOOT = (1U << 1), // 0x121。
    APP_GIMBAL_COMM_UPDATE_ANGLE_NO_SHOOT = (1U << 2), // 0x123。
    APP_GIMBAL_COMM_UPDATE_SPEED_SHOOT = (1U << 3),    // 0x125。
    APP_GIMBAL_COMM_UPDATE_ANGLE_SHOOT = (1U << 4),    // 0x127。
    APP_GIMBAL_COMM_UPDATE_SHOOT = (1U << 5)           // 0x129。
} app_gimbal_comm_update_t;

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

/** @brief 控制指令的语义类别；控制任务不需要了解线上 ID。 */
typedef enum
{
    APP_CAN_CMD_RADAR_SPEED,
    APP_CAN_CMD_SPEED_NO_SHOOT,
    APP_CAN_CMD_SPEED_SHOOT,
    APP_CAN_CMD_ANGLE_NO_SHOOT,
    APP_CAN_CMD_ANGLE_SHOOT,
    APP_CAN_CMD_SHOOT,
    APP_CAN_CMD_CHASSIS_SPEED,
    APP_CAN_CMD_ACKERMANN,
    APP_CAN_CMD_FOLLOW
} app_can_ctrl_type_t;

/**
 * @brief  CAN 任务交给本板主控制任务的解包指令
 * @note   type 决定 value 中哪个成员有效；每条消息携带一类指令。
 *          云台板使用 APP_GIMBAL_COMM_UPDATE_* 掩码；底盘板 bit0/1/2 对应 0x111/113/115。
 */
typedef struct
{
    app_can_ctrl_type_t type; // 解包后的业务类别，决定联合体成员。
    uint32_t tick,            // 原始指令帧的接收时间戳。
        sequence;             // 原始指令帧的接收序号。
    uint8_t updated_mask;     // 该指令更新的类别位，供控制周期汇总新指令。

    union
    {
        app_gimbal_radar_cmd_t radar;            // 0x120：雷达/上位机底盘速度指令。
        app_gimbal_speed_cmd_t angular_velocity; // 0x121/125：云台目标角速度，单位 rad/s。
        app_gimbal_angle_cmd_t angle;            // 0x123/127：云台绝对角度，单位 rad。
        app_gimbal_shoot_cmd_t shoot;            // 0x129：发射模式控制字。
        app_chassis_speed_cmd_t speed;           // 0x111：底盘速度指令，SI 单位。
        app_chassis_ackermann_cmd_t ackermann;   // 0x113：阿克曼模式参数。
        app_chassis_follow_cmd_t follow;         // 0x115：底盘跟随模式参数。
    } value;                                     // 仅按 type 读取对应成员。
} app_can_ctrl_msg_t;

/**
 * @brief  控制任务提交给 CAN 任务的结果类型
 * @note   类型决定 app_ctrl_can_msg_t.value 的有效成员和后续 CAN 编码方式。
 */
typedef enum
{
    APP_CAN_GIM_CURRENT,   // 云台三电机电流，CAN2 ID 0x1FE。
    APP_CAN_SHOOT_CURRENT, // 发射三电机电流，CAN2 ID 0x200。
    APP_CAN_CHAS_CURRENT,  // 底盘四电机电流，拆为 CAN2 ID 0x200 和 0x1FF。
    APP_CAN_CHASSIS_CMD,   // 云台下发或转发底盘速度，CAN1 ID 0x111。
    APP_CAN_GIM_FEEDBACK,  // 云台角速度、角度和四元数，CAN1 ID 0x122/124/233。
    APP_CAN_CHAS_FEEDBACK, // 底盘功率和角速度，CAN1 ID 0x112。
    APP_CAN_TEST,          // Optional CAN1 0x300 sequence and microsecond timestamp.
    APP_CAN_REF_HEAT,
    APP_CAN_REF_FIELD,
    APP_CAN_REF_ROBOT,
    APP_CAN_REF_ID,
    APP_CAN_IMU_REQUEST,
    APP_CAN_OUTPUT_COUNT
} app_ctrl_can_type_t;

/**
 * @brief  控制任务交给 CAN 任务编码的完整输出消息
 * @note   source 当前使用 TASK_* 任务索引；type 决定 value 中哪个成员有效。
 *          电流使用 DJI 电流控制协议原始值；云台/发射使用前三项，底盘使用四项。
 */
typedef struct
{
    uint32_t tick,            // 本次控制结果的生成时间戳。
        sequence;             // 来源控制任务的输出序号。
    uint8_t source;           // 输出来源任务索引，用于识别消息生产者。
    app_ctrl_can_type_t type; // 输出类别，决定联合体成员和编码协议。

    union
    {
        struct
        {
            uint32_t id;
            uint8_t bus, dlc, data[8];
        } core;

        uint32_t test_timestamp_us;      // APP_CAN_TEST: local submission time, wraps uint32.
        int16_t current[4];              // 机构电流，排列顺序与对应控制输出结构体的 current 一致。
        app_chassis_speed_cmd_t chassis; // 0x111 底盘指令，vx/vy 为 m/s，vz 为 rad/s。

        struct
        {
            float yaw_rate,   // yaw 角速度反馈，单位 rad/s。
                pitch_rate,   // pitch 电机角速度反馈，单位 rad/s。
                yaw,          // 云台 yaw 角度反馈，单位 rad。
                pitch;        // 云台 pitch 角度反馈，单位 rad。
            lib_quatf_t quat; // IMU 四元数；发送时由 CAN 编码阶段量化。
        } gimbal;             // APP_CAN_GIM_FEEDBACK 使用的姿态反馈。

        struct
        {
            float power, // 底盘滤波后的实测功率，单位 W。
                omega;   // 底盘滤波后的角速度，单位 rad/s。
        } chassis_state; // APP_CAN_CHAS_FEEDBACK 使用的底盘反馈。
    } value;             // 仅按 type 读取对应成员。
} app_ctrl_can_msg_t;
#endif
