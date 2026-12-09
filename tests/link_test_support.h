#pragma once

#include <mavlink/common/mavlink.h>

#include <cstdint>
#include <optional>
#include <variant>
#include <vector>

#include "core/config.h"
#include "core/decision_core.h"
#include "link/depth_tcp.h"
#include "link/messages.h"
#include "link/server_link.h"
#include "synthetic/synthetic_depth.h"

// link 的測試共用的小工具
namespace test_support {

// server 端 link 解開開發板送出的一則；解不出來是空的
inline std::optional<dev_board::link::BoardMessage> decode(const dev_board::link::Datagram& datagram) {
    return dev_board::link::ServerLink{0}.on_datagram(datagram, dev_board::Now{}).message;
}

// 送出的 datagram 裡的 heartbeat（server 端 link 解得出來、種類是 heartbeat 的），照原本的順序。
// 時間前進也會送 height（M2 04），算 heartbeat 的頻率時只看這些
inline std::vector<dev_board::link::Datagram> heartbeats(const std::vector<dev_board::link::Datagram>& sent) {
    std::vector<dev_board::link::Datagram> found;
    for (const dev_board::link::Datagram& datagram : sent) {
        const std::optional<dev_board::link::BoardMessage> message = decode(datagram);
        if (message && std::holds_alternative<dev_board::link::Heartbeat>(message->payload)) {
            found.push_back(datagram);
        }
    }
    return found;
}

using Bytes = std::vector<std::uint8_t>;

// PX4 的 system、component id（MAVLink 的 autopilot）。開發板不看它們
constexpr std::uint8_t kPx4System = 1;
constexpr std::uint8_t kPx4Component = 1;

inline Bytes to_bytes(const mavlink_message_t& message) {
    Bytes bytes(MAVLINK_MAX_PACKET_LEN);
    bytes.resize(mavlink_msg_to_send_buffer(bytes.data(), &message));
    return bytes;
}

// c_library_v2 編出的 MAVLink datagram（M2 spec Testing Decisions）
inline Bytes attitude_bytes(std::uint32_t time_boot_ms, const dev_board::synthetic::Pose& pose) {
    mavlink_message_t message{};
    mavlink_msg_attitude_pack(kPx4System, kPx4Component, &message, time_boot_ms, static_cast<float>(pose.roll),
                              static_cast<float>(pose.pitch), static_cast<float>(pose.yaw), 0, 0, 0);
    return to_bytes(message);
}

// vx、vy 是 north、east 方向的速度（公尺/秒）
inline Bytes position_bytes(std::uint32_t time_boot_ms, const dev_board::synthetic::Pose& pose, float vx_mps = 0,
                            float vy_mps = 0) {
    mavlink_message_t message{};
    mavlink_msg_local_position_ned_pack(kPx4System, kPx4Component, &message, time_boot_ms,
                                        static_cast<float>(pose.north_m), static_cast<float>(pose.east_m),
                                        static_cast<float>(pose.down_m), vx_mps, vy_mps, 0);
    return to_bytes(message);
}

// pose 看到的合成深度包成 TCP 幀（§4）
inline Bytes depth_frame_bytes(const dev_board::Config& config, std::uint32_t frame_id, std::uint64_t timestamp_ms,
                               const dev_board::synthetic::Pose& pose, const dev_board::synthetic::Scene& scene = {}) {
    const dev_board::Intrinsics& k = config.camera.depth;
    return dev_board::link::encode_depth_frame(dev_board::DepthFrame{
        frame_id, timestamp_ms, k.width, k.height, dev_board::synthetic::synthesize_depth(scene, config.camera, pose)});
}

}  // namespace test_support
