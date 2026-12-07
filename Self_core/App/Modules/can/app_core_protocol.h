/** Shared core-bus auxiliary formats. No assumed IMU bus, polling or RFID mapping. */
#ifndef APP_CORE_PROTOCOL_H
#define APP_CORE_PROTOCOL_H
#include "app_vehicle_can.h"
#include <stdbool.h>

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
/**
 * @brief  解码公共核心总线反馈和控制命令，不按车型或板型过滤。
 * @param  frame    输入 CAN1 帧；可选原生 IMU 响应按配置总线识别。
 * @param  feedback 输出公共反馈及来源时间；仅更新有效字段。
 * @param  command  COMMAND 结果时有效的语义控制消息。
 * @return 反馈类别、COMMAND、INVALID 或 IGNORED。
 */
app_vehicle_can_result_t app_core_can_decode(const app_can_frame_t *frame,
                                             app_can_feedback_t *feedback,
                                             app_can_ctrl_msg_t *command);
/**
 * @brief  编码公共 CAN1 命令及状态，不包含车型设备帧。
 * @param  message 输入 SI 消息；原生 IMU 读请求允许选择 CAN1 或 CAN2。
 * @param  frames  输出数组，至少 APP_VEHICLE_CAN_MAX_FRAMES 项。
 * @return 实际公共协议帧数；非法或设备消息返回 0。
 */
unsigned app_core_can_encode(const app_ctrl_can_msg_t *message,
                             app_can_frame_t frames[APP_VEHICLE_CAN_MAX_FRAMES]);
#endif
