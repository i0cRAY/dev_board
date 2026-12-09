#include "link/offline_replay.h"

#include <istream>
#include <iterator>
#include <optional>

#include "link/board_link.h"
#include "link/recording.h"

namespace dev_board::link {

namespace {

// 一個輸入交給 link，回傳 link 要送給 server 的 datagram。TCP 資料錯亂要不要斷線不用管：
// 錄的當時斷線、重連也是輸入，錄檔裡有
std::vector<Datagram> feed(BoardLink& board, const RecordedInput& input) {
    const std::uint8_t* data = input.bytes.data();
    const std::size_t size = input.bytes.size();
    switch (input.kind) {
        case InputKind::tcp_bytes: return board.on_tcp_bytes(data, size, input.now).to_server;
        case InputKind::mavlink: return board.on_mavlink(data, size, input.now);
        case InputKind::server_datagram: return board.on_server_datagram(data, size, input.now);
        case InputKind::tick: return board.on_tick(input.now);
        case InputKind::tcp_disconnected: board.on_tcp_disconnected(input.now); return {};
        case InputKind::tcp_connected: board.on_tcp_connected(input.now); return {};
    }
    return {};
}

}  // namespace

OfflineReplay replay_offline(std::istream& recording, const Config& config) {
    RecordingReader reader(recording);
    reader.require_depth_size(config.camera.depth.width, config.camera.depth.height);
    BoardLink board(config, reader.session_id());
    OfflineReplay replay;
    while (const std::optional<RecordedInput> input = reader.next()) {
        std::vector<Datagram> sent = feed(board, *input);
        replay.sent.insert(replay.sent.end(), std::make_move_iterator(sent.begin()), std::make_move_iterator(sent.end()));
    }
    replay.truncated = reader.truncated();
    return replay;
}

}  // namespace dev_board::link
