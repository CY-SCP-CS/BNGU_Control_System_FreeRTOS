/** Shared core-bus auxiliary formats. No assumed IMU bus, polling or RFID mapping. */
#ifndef APP_CORE_PROTOCOL_H
#define APP_CORE_PROTOCOL_H
#include "app_can_data.h"
#include <stdbool.h>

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

/**
 * @brief  解码核心总线裁判报文并更新对应状态与时间戳。
 * @param  frame        CAN1 的 0x151／153／155／157 报文，DLC 须与 ID 匹配。
 * @param  state        输入及输出裁判状态，仅成功时更新对应字段。
 * @return true 表示解码成功；false 表示指针、总线、ID、长度或字段非法。
 */
bool app_core_referee_decode(const app_can_frame_t *frame, app_core_referee_t *state);
/**
 * @brief  将有效裁判状态编码为核心总线报文。
 * @param  id           目标 ID：0x151、0x153、0x155 或 0x157。
 * @param  state        输入状态，对应 valid_mask 位须有效。
 * @param  frame        输出 CAN1 帧，含 DLC 与来源 tick；失败时保持不变。
 * @return true 表示编码成功；false 表示参数或状态无效。
 */
bool app_core_referee_encode(uint32_t id, const app_core_referee_t *state, app_can_frame_t *frame);
/**
 * @brief  构建原生 IMU 寄存器读取请求，不发送 CAN。
 * @param  bus          目标总线编号，取 1 或 2。
 * @param  rid          读取寄存器编号，范围 1～4。
 * @param  frame        输出 ID 0x031、DLC 4 的请求帧；提交前由调用者填写 tick。
 * @return true 表示构帧成功；false 表示参数无效，输出保持不变。
 */
bool app_core_imu_read_request(uint8_t bus, uint8_t rid, app_can_frame_t *frame);
/**
 * @brief  解码 0x039 的欧拉角响应。
 * @param  frame        8 字节响应，RID 须为 3、const 须为 0；总线由调用者筛选。
 * @param  euler        输出 pitch／yaw／roll，单位 rad；失败时保持不变。
 * @return true 表示解码成功，否则返回 false。
 */
bool app_core_imu_euler_decode(const app_can_frame_t *frame, app_core_euler_t *euler);
/**
 * @brief  解码 0x233 定点四元数并归一化。
 * @param  frame        ID 0x233、DLC 8 的输入帧；总线由调用者筛选。
 * @param  quaternion   4 个 float 的输出数组，按 q0、q1、q2、q3 排列。
 * @return true 表示成功；false 表示参数、帧格式、分量范围或范数无效，输出不变。
 */
bool app_core_quaternion_decode(const app_can_frame_t *frame, float quaternion[4]);
#endif
