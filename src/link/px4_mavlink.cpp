#include "link/px4_mavlink.h"

#include <mavlink/common/mavlink.h>

namespace dev_board::link::px4 {

namespace {

// MAVLink ATTITUDE：rad
Attitude to_attitude(const mavlink_message_t& message) {
    mavlink_attitude_t attitude{};
    mavlink_msg_attitude_decode(&message, &attitude);
    return {attitude.time_boot_ms, attitude.roll, attitude.pitch, attitude.yaw};
}

// MAVLink LOCAL_POSITION_NED：x、y、z 是 NED 的 north、east、down（公尺），vx、vy 是 north、east 方向的速度
Position to_position(const mavlink_message_t& message) {
    mavlink_local_position_ned_t position{};
    mavlink_msg_local_position_ned_decode(&message, &position);
    return {position.time_boot_ms, position.x, position.y, position.z, position.vx, position.vy};
}

}  // namespace

std::vector<Sample> parse(const std::uint8_t* data, std::size_t size) {
    // 每個 datagram 從頭解析，用自己的緩衝（不用 c_library_v2 的全域 channel）：
    // 上一個 datagram 切到一半的訊息不會接到這一個
    mavlink_message_t buffer{};
    mavlink_status_t status{};
    std::vector<Sample> samples;
    for (std::size_t i = 0; i < size; ++i) {
        mavlink_message_t message{};
        mavlink_status_t message_status{};
        if (mavlink_parse_char_buffer(&buffer, &status, data[i], &message, &message_status) !=
            MAVLINK_FRAMING_OK) {
            continue;
        }
        if (message.msgid == MAVLINK_MSG_ID_ATTITUDE) {
            samples.emplace_back(to_attitude(message));
        } else if (message.msgid == MAVLINK_MSG_ID_LOCAL_POSITION_NED) {
            samples.emplace_back(to_position(message));
        }
    }
    return samples;
}

}  // namespace dev_board::link::px4
