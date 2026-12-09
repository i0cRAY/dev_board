#include "link/describe.h"

#include <cstdio>
#include <map>
#include <string_view>
#include <variant>

#include "link/wire.h"

namespace dev_board::link {

namespace {

std::string timestamp_text(const std::optional<std::uint64_t>& timestamp_ms) {
    return timestamp_ms ? std::to_string(*timestamp_ms) : "null";
}

// 公尺印成文字的緩衝：最長的 float（含負號）用 %.3f 印出來是 44 字元，再加結尾的 0
constexpr std::size_t kMetresTextBytes = 48;

template <typename Reason>
std::string reason_text(const std::optional<Reason>& reason) {
    return reason ? std::string(dev_board::to_string(*reason)) : "null";
}

// counts 印成 {原因:數量,…}，照 enum 的順序
template <typename Reason>
std::string counts_text(const std::map<Reason, int>& counts) {
    std::string text = "{";
    for (const auto& [reason, count] : counts) {
        if (text.size() > 1) {
            text += ",";
        }
        text += std::string(dev_board::to_string(reason)) + ":" + std::to_string(count);
    }
    return text + "}";
}

// 推薦點的位置欄位（§9.2）
std::string point_text(const dev_board::DropPoint& point) {
    return " pixel_u=" + std::to_string(point.pixel_u) + " pixel_v=" + std::to_string(point.pixel_v) +
           " forward_m=" + metres_text(point.forward_m) + " right_m=" + metres_text(point.right_m) +
           " north_m=" + metres_text(point.north_m) + " east_m=" + metres_text(point.east_m) +
           " down_m=" + metres_text(point.down_m) + " depth_m=" + metres_text(point.depth_m) +
           " height_diff_m=" + metres_text(point.height_diff_m);
}

// 結果共同的欄位（§9.2）
template <typename Result>
std::string result_text(const Result& result) {
    return " request_id=" + std::to_string(result.request_id) +
           " request_session_id=" + std::to_string(result.request_session_id) +
           " frame_timestamp=" + timestamp_text(result.frame_timestamp) + " ok=" + (result.ok ? "true" : "false");
}

// 每種 payload 印成「type 欄位=值…」，enum 用 spec 的字串（核心和 link 的 to_string，G-3）
struct DescribePayload {
    std::string operator()(const Ack& ack) const { return describe_ack(ack); }
    std::string operator()(const DropSuggestion& suggestion) const {
        std::string text = "drop_suggestion" + result_text(suggestion);
        if (suggestion.point) {
            text += point_text(*suggestion.point);
        }
        text += " reason=" + reason_text(suggestion.reason);
        if (!suggestion.ok) {
            text += " counts=" + counts_text(suggestion.counts);
        }
        return text;
    }
    std::string operator()(const DropCheck& check) const {
        std::string text = "drop_check" + result_text(check) + " reason=" + reason_text(check.reason);
        if (!check.ok) {
            text += " counts=" + counts_text(check.counts);
        }
        return text;
    }
    std::string operator()(const Height& height) const { return "height agl=" + metres_text(height.agl); }
    std::string operator()(const Heartbeat& heartbeat) const {
        return "heartbeat state=" + std::string(dev_board::to_string(heartbeat.state)) +
               " fps=" + std::to_string(heartbeat.fps);
    }
};

}  // namespace

std::string metres_text(const std::optional<double>& metres) {
    if (!metres) {
        return "null";
    }
    char text[kMetresTextBytes];
    std::snprintf(text, sizeof(text), "%.3f", *metres);
    return text;
}

std::string describe_ack(const Ack& ack) {
    return "ack ack_type=" + std::string(to_string(ack.ack_type)) + " request_id=" + std::to_string(ack.request_id);
}

std::string describe(const BoardMessage& message) {
    return std::visit(DescribePayload{}, message.payload) + " session_id=" + std::to_string(message.envelope.session_id) +
           " seq=" + std::to_string(message.envelope.seq) + " timestamp=" + timestamp_text(message.envelope.timestamp_ms);
}

std::string describe(const Datagram& datagram) {
    const std::optional<BoardMessage> message = wire::decode_board_message(datagram);
    return message ? describe(*message) : "undecodable datagram: " + std::to_string(datagram.size()) + " bytes";
}

}  // namespace dev_board::link
