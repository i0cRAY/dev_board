#include <doctest/doctest.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include "core/config.h"
#include "link/board_link.h"
#include "link/messages.h"
#include "link/offline_replay.h"
#include "link/recording.h"
#include "link/server_link.h"
#include "link_test_support.h"
#include "test_support.h"

// 錄檔：寫入再讀出相同（M2 08 驗收條件 1、4）
using namespace dev_board;
using namespace test_support;

namespace {

constexpr const char* kConfigPath = "config/dev_board.json";
// config/dev_board.json 的 camera.depth（檔頭記它，離線回放用不同尺寸的設定檔要報錯）
constexpr int kDepthWidth = 160;
constexpr int kDepthHeight = 120;
constexpr std::uint32_t kBoardSession = 0x12345678;
constexpr std::uint32_t kServerSession = 0x9abcdef0;

Now at(std::int64_t ms) { return Now{} + std::chrono::milliseconds(ms); }

void write(link::RecordingWriter& writer, link::InputKind kind, std::int64_t ms, const Bytes& bytes = {}) {
    writer.write(kind, at(ms), bytes.empty() ? nullptr : bytes.data(), bytes.size());
}

}  // namespace

TEST_CASE("每種輸入寫進去再讀出來：種類、現在、位元組、順序都一樣，session_id 在檔頭") {
    std::stringstream file;
    {
        link::RecordingWriter writer(file, 0xCAFEF00D, kDepthWidth, kDepthHeight);
        write(writer, link::InputKind::tcp_connected, 0);
        write(writer, link::InputKind::tcp_bytes, 5, {1, 2, 3});
        write(writer, link::InputKind::mavlink, 7, {0xFD, 0x00});
        write(writer, link::InputKind::server_datagram, 9, {9});
        write(writer, link::InputKind::tick, 50);
        write(writer, link::InputKind::tcp_disconnected, 60);
    }

    link::RecordingReader reader(file);
    CHECK(reader.session_id() == 0xCAFEF00D);
    const std::vector<link::RecordedInput> expected = {
        {link::InputKind::tcp_connected, at(0), {}},
        {link::InputKind::tcp_bytes, at(5), {1, 2, 3}},
        {link::InputKind::mavlink, at(7), {0xFD, 0x00}},
        {link::InputKind::server_datagram, at(9), {9}},
        {link::InputKind::tick, at(50), {}},
        {link::InputKind::tcp_disconnected, at(60), {}},
    };
    for (const link::RecordedInput& want : expected) {
        const std::optional<link::RecordedInput> got = reader.next();
        REQUIRE(got);
        CHECK(got->kind == want.kind);
        CHECK(got->now == want.now);
        CHECK(got->bytes == want.bytes);
    }
    CHECK_FALSE(reader.next());
    CHECK_FALSE(reader.truncated());
}

TEST_CASE("檔案格式固定：手寫的位元組讀得出來（版本 2，little-endian，檔頭記 camera.depth 的寬高）") {
    // "DBRC"、版本 2、session_id 0x01020304、camera.depth 160×120（0x00A0、0x0078）；一個 mavlink：代碼 2、現在 0x0102030405060708 ns、長度 2、FD 00
    const std::string text("DBRC\x02\x00\x04\x03\x02\x01\xA0\x00\x78\x00"
                           "\x02\x08\x07\x06\x05\x04\x03\x02\x01\x02\x00\x00\x00\xFD\x00",
                           14 + 15);
    std::istringstream file(text);

    link::RecordingReader reader(file);
    const std::optional<link::RecordedInput> input = reader.next();

    CHECK(reader.session_id() == 0x01020304);
    CHECK(reader.depth_width() == 160);
    CHECK(reader.depth_height() == 120);
    REQUIRE(input);
    CHECK(input->kind == link::InputKind::mavlink);
    CHECK(input->now == Now{} + std::chrono::nanoseconds(0x0102030405060708));
    CHECK(input->bytes == Bytes{0xFD, 0x00});
}

TEST_CASE("寫出的位元組跟格式一樣：檔頭 14 bytes、種類代碼 tcp_bytes 1、tick 4") {
    std::ostringstream file;
    link::RecordingWriter writer(file, 0x01020304, kDepthWidth, kDepthHeight);
    const Bytes payload = {0xAB};
    writer.write(link::InputKind::tcp_bytes, Now{} + std::chrono::nanoseconds(2), payload.data(), payload.size());
    writer.write(link::InputKind::tick, Now{} + std::chrono::nanoseconds(3), nullptr, 0);

    const std::string expected("DBRC\x02\x00\x04\x03\x02\x01\xA0\x00\x78\x00"
                               "\x01\x02\x00\x00\x00\x00\x00\x00\x00\x01\x00\x00\x00\xAB"
                               "\x04\x03\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00",
                               14 + 14 + 13);
    CHECK(file.str() == expected);
}

TEST_CASE("不是錄檔、檔頭不完整、版本不認得都丟 RecordingError，訊息說明哪裡不對") {
    std::istringstream not_recording(std::string("hello, world, not a recording"));
    CHECK_THROWS_AS(link::RecordingReader{not_recording}, link::RecordingError);

    // 版本欄位剛好是 2 的別種檔案，也要靠 magic 擋下來
    std::istringstream wrong_magic(std::string("NOPE\x02\x00\x00\x00\x00\x00\xA0\x00\x78\x00", 14));
    CHECK_THROWS_WITH_AS(link::RecordingReader{wrong_magic}, doctest::Contains("not a recording"), link::RecordingError);

    // 舊版（版本 1）的檔頭只有 10 bytes：也要說是版本不對，不是「不是錄檔」
    std::istringstream old_version(std::string("DBRC\x01\x00\x00\x00\x00\x00", 10));
    CHECK_THROWS_WITH_AS(link::RecordingReader{old_version}, doctest::Contains("version 1"), link::RecordingError);

    std::istringstream short_header(std::string("DBRC\x01\x00", 6));
    CHECK_THROWS_AS(link::RecordingReader{short_header}, link::RecordingError);

    std::istringstream future(std::string("DBRC\x03\x00\x00\x00\x00\x00\xA0\x00\x78\x00", 14));
    CHECK_THROWS_WITH_AS(link::RecordingReader{future}, doctest::Contains("version 3"), link::RecordingError);
}

TEST_CASE("不認得的種類、離譜的長度丟 RecordingError，不是當成讀完了") {
    const std::string header("DBRC\x02\x00\x00\x00\x00\x00\xA0\x00\x78\x00", 14);

    std::istringstream unknown_kind(header + std::string("\x63\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00", 13));
    link::RecordingReader kind_reader(unknown_kind);
    CHECK_THROWS_AS(kind_reader.next(), link::RecordingError);

    // 長度 0xFFFFFFFF
    std::istringstream huge(header + std::string("\x01\x00\x00\x00\x00\x00\x00\x00\x00\xFF\xFF\xFF\xFF", 13));
    link::RecordingReader huge_reader(huge);
    CHECK_THROWS_AS(huge_reader.next(), link::RecordingError);
}

TEST_CASE("最後一個輸入寫到一半（程式被殺掉）：前面的照讀，truncated() 為 true") {
    std::stringstream file;
    {
        link::RecordingWriter writer(file, 1, kDepthWidth, kDepthHeight);
        write(writer, link::InputKind::tcp_bytes, 1, {1, 2, 3, 4});
        write(writer, link::InputKind::tick, 2);
    }
    const std::string whole = file.str();

    // 剪在最後一個輸入的固定部分中間、和第一個輸入的資料中間
    for (const std::size_t cut : {whole.size() - 5, std::size_t{14 + 13 + 2}}) {
        CAPTURE(cut);
        std::istringstream cut_file(whole.substr(0, cut));
        link::RecordingReader reader(cut_file);
        std::size_t read = 0;
        while (reader.next()) {
            ++read;
        }
        CHECK(read == (cut == whole.size() - 5 ? 1 : 0));
        CHECK(reader.truncated());
    }
}

TEST_CASE("錄檔寫不進去（磁碟滿了）丟 RecordingError，不默默少寫") {
    std::ostringstream file;
    link::RecordingWriter writer(file, 1, kDepthWidth, kDepthHeight);
    file.setstate(std::ios::badbit);

    CHECK_THROWS_AS(writer.write(link::InputKind::tick, at(0), nullptr, 0), link::RecordingError);
}

TEST_CASE("開檔失敗的 stream 在建立寫入器時就丟 RecordingError") {
    std::ostringstream file;
    file.setstate(std::ios::badbit);

    CHECK_THROWS_AS(link::RecordingWriter(file, 1, kDepthWidth, kDepthHeight), link::RecordingError);
}

namespace {

// 開著錄檔的開發板端 link：錄的 session_id 跟 link 的一樣
struct RecordingBoard {
    explicit RecordingBoard(const Config& config) : writer(file, kBoardSession, config.camera.depth.width, config.camera.depth.height), board(config, kBoardSession) {
        board.record_to(writer);
    }

    std::stringstream file;
    link::RecordingWriter writer;
    link::BoardLink board;
};

// 一次錄下來的開發板端 link：錄檔、當時送給 server 的 datagram
struct Session {
    std::string file;
    std::vector<link::Datagram> sent;
};

// 平地 3 m 的 2 秒：深度 33 ms 一幀、姿態 10 ms、位置 30 ms、時間前進 50 ms，500 ms 時 server 按推薦、1000 ms 按確認，
// 1500 ms 深度的 TCP 斷線、1550 ms 重連。sim time 跟本機時間差 0
Session record_session() {
    const Config config = load_config(kConfigPath);
    RecordingBoard recording(config);
    link::BoardLink& board = recording.board;
    link::ServerLink server(kServerSession);
    Session session;
    const auto sent = [&session](const std::vector<link::Datagram>& datagrams) {
        session.sent.insert(session.sent.end(), datagrams.begin(), datagrams.end());
    };

    board.on_tcp_connected(at(0));
    std::uint32_t frame_id = 0;
    for (std::int64_t ms = 0; ms <= 2000; ms += 1) {
        if (ms % 10 == 0) {
            const Bytes bytes = attitude_bytes(static_cast<std::uint32_t>(ms), hover(3.0));
            sent(board.on_mavlink(bytes.data(), bytes.size(), at(ms)));
        }
        if (ms % 30 == 0) {
            const Bytes bytes = position_bytes(static_cast<std::uint32_t>(ms), hover(3.0));
            sent(board.on_mavlink(bytes.data(), bytes.size(), at(ms)));
        }
        if (ms % 33 == 0 && !(ms > 1500 && ms < 1550)) {
            const Bytes bytes = depth_frame_bytes(config, frame_id++, static_cast<std::uint64_t>(ms), hover(3.0));
            sent(board.on_tcp_bytes(bytes.data(), bytes.size(), at(ms)).to_server);
        }
        if (ms % 50 == 0) {
            sent(board.on_tick(at(ms)));
        }
        if (ms == 500 || ms == 1000) {
            const link::ServerLink::Request request = ms == 500 ? server.suggest(at(ms)) : server.check(at(ms));
            sent(board.on_server_datagram(request.datagram.data(), request.datagram.size(), at(ms)));
        }
        if (ms == 1500) {
            board.on_tcp_disconnected(at(ms));
        }
        if (ms == 1550) {
            board.on_tcp_connected(at(ms));
        }
    }
    session.file = recording.file.str();
    return session;
}

std::vector<link::Datagram> replay(const std::string& file) {
    std::istringstream in(file);
    return link::replay_offline(in, load_config(kConfigPath)).sent;
}

}  // namespace

TEST_CASE("錄下一段（推薦、確認、斷線重連）離線回放：送出的 datagram 跟當時一模一樣，回放兩次也一樣") {
    const Session session = record_session();

    // 這段錄的內容有東西可比：高度、heartbeat、推薦和確認的結果都有送
    bool heartbeat = false;
    bool suggestion = false;
    bool check = false;
    for (const link::Datagram& datagram : session.sent) {
        const std::optional<link::BoardMessage> message = decode(datagram);
        REQUIRE(message);
        heartbeat = heartbeat || std::holds_alternative<link::Heartbeat>(message->payload);
        suggestion = suggestion || std::holds_alternative<link::DropSuggestion>(message->payload);
        check = check || std::holds_alternative<link::DropCheck>(message->payload);
    }
    CHECK(heartbeat);
    CHECK(suggestion);
    CHECK(check);

    const std::vector<link::Datagram> first = replay(session.file);
    const std::vector<link::Datagram> second = replay(session.file);
    CHECK(first == session.sent);
    CHECK(second == first);
}

TEST_CASE("錄檔最後一個輸入寫到一半：離線回放照樣回放前面的，truncated 為 true") {
    const Session session = record_session();
    std::istringstream cut(session.file.substr(0, session.file.size() - 3));

    const link::OfflineReplay replayed = link::replay_offline(cut, load_config(kConfigPath));

    CHECK(replayed.truncated);
    // 最後一個輸入是時間前進（2000 ms）：它送出的 height 沒了，前面的一則不少
    REQUIRE(!replayed.sent.empty());
    CHECK(replayed.sent.size() < session.sent.size());
    CHECK(std::equal(replayed.sent.begin(), replayed.sent.end(), session.sent.begin()));
}

TEST_CASE("TCP 表頭錯亂之後斷線、重連再收到幀：離線回放跟當時一樣（斷線、重連也是錄的輸入）") {
    const Config config = load_config(kConfigPath);
    RecordingBoard recording(config);
    link::BoardLink& board = recording.board;
    std::vector<link::Datagram> live;
    const auto sent = [&live](const std::vector<link::Datagram>& datagrams) {
        live.insert(live.end(), datagrams.begin(), datagrams.end());
    };

    board.on_tcp_connected(at(0));
    Bytes corrupt = depth_frame_bytes(config, 1, 10, hover(3.0));
    corrupt[0] ^= 0xFF;  // payload_size 跟 width × height × 2 對不上（§4）
    CHECK(board.on_tcp_bytes(corrupt.data(), corrupt.size(), at(10)).reconnect());
    // 錯亂之後這條連線的位元組都不收，所以這一幀不算
    const Bytes ignored = depth_frame_bytes(config, 2, 20, hover(3.0));
    sent(board.on_tcp_bytes(ignored.data(), ignored.size(), at(20)).to_server);
    board.on_tcp_disconnected(at(30));
    board.on_tcp_connected(at(40));
    const Bytes good = depth_frame_bytes(config, 3, 50, hover(3.0));
    sent(board.on_tcp_bytes(good.data(), good.size(), at(50)).to_server);
    sent(board.on_tick(at(60)));

    const std::vector<link::Datagram> replayed = replay(recording.file.str());

    CHECK(replayed == live);
    // 只有重連之後那一幀算進 heartbeat 的 fps
    const std::vector<link::Datagram> beats = heartbeats(replayed);
    REQUIRE(beats.size() == 1);
    CHECK(std::get<link::Heartbeat>(decode(beats[0])->payload).fps == 1);
}

TEST_CASE("不是錄檔的輸入：離線回放丟 RecordingError") {
    std::istringstream not_recording(std::string("not a recording"));

    CHECK_THROWS_AS(link::replay_offline(not_recording, load_config(kConfigPath)), link::RecordingError);
}

namespace {

// 數 flush 次數的 stream buffer：程式被殺掉時還在緩衝裡的資料就沒了
class CountingBuffer : public std::stringbuf {
public:
    int syncs = 0;

protected:
    int sync() override {
        ++syncs;
        return std::stringbuf::sync();
    }
};

}  // namespace

TEST_CASE("時間前進寫完就 flush，其他輸入不逐筆 flush（被殺掉時最多少一個時間前進之後的幾筆）") {
    CountingBuffer buffer;
    std::ostream file(&buffer);
    link::RecordingWriter writer(file, 1, kDepthWidth, kDepthHeight);
    const Bytes payload = {1};

    writer.write(link::InputKind::tcp_bytes, at(0), payload.data(), payload.size());
    writer.write(link::InputKind::mavlink, at(1), payload.data(), payload.size());
    CHECK(buffer.syncs == 0);
    writer.write(link::InputKind::tick, at(2), nullptr, 0);
    CHECK(buffer.syncs == 1);
}

TEST_CASE("切到一半的幀遇到斷線、或遇到重連：丟掉半幀，離線回放跟當時一樣（兩種輸入各錄一份）") {
    const Config config = load_config(kConfigPath);
    for (const bool disconnect : {true, false}) {
        CAPTURE(disconnect);
        RecordingBoard recording(config);
        link::BoardLink& board = recording.board;
        std::vector<link::Datagram> live;

        const Bytes half = depth_frame_bytes(config, 1, 10, hover(3.0));
        board.on_tcp_bytes(half.data(), half.size() / 2, at(10));
        if (disconnect) {
            board.on_tcp_disconnected(at(20));
        } else {
            board.on_tcp_connected(at(20));
        }
        // 斷線或重連之後從下一個表頭開始切：這一幀完整收到，半幀的後半不會接在前面
        const Bytes whole = depth_frame_bytes(config, 2, 30, hover(3.0));
        board.on_tcp_bytes(whole.data(), whole.size(), at(30));
        live = board.on_tick(at(40));

        const std::vector<link::Datagram> replayed = replay(recording.file.str());

        const std::vector<link::Datagram> beats = heartbeats(live);
        REQUIRE(beats.size() == 1);
        CHECK(std::get<link::Heartbeat>(decode(beats[0])->payload).fps == 1);
        CHECK(heartbeats(replayed) == beats);
    }
}

TEST_CASE("設定檔的 camera.depth 尺寸跟錄的時候不同：離線回放丟 RecordingError，訊息有兩邊的尺寸") {
    const Session session = record_session();
    Config other = load_config(kConfigPath);
    other.camera.depth.width = 80;
    other.camera.depth.height = 60;
    std::istringstream in(session.file);

    const std::string recorded = std::to_string(kDepthWidth) + "x" + std::to_string(kDepthHeight);
    CHECK_THROWS_WITH_AS(link::replay_offline(in, other), doctest::Contains(recorded.c_str()), link::RecordingError);
    std::istringstream again(session.file);
    CHECK_THROWS_WITH_AS(link::replay_offline(again, other), doctest::Contains("80x60"), link::RecordingError);
}

TEST_CASE("只有寬或只有高不同也要報錯（尺寸比的是兩個數字）") {
    const Session session = record_session();
    for (const bool width : {true, false}) {
        CAPTURE(width);
        Config other = load_config(kConfigPath);
        (width ? other.camera.depth.width : other.camera.depth.height) += 1;
        std::istringstream in(session.file);

        CHECK_THROWS_AS(link::replay_offline(in, other), link::RecordingError);
    }
}

TEST_CASE("RecordingReader::require_depth_size：尺寸相同不丟，不同丟 RecordingError") {
    std::stringstream file;
    { link::RecordingWriter writer(file, 1, 160, 120); }
    link::RecordingReader reader(file);

    CHECK_NOTHROW(reader.require_depth_size(160, 120));
    CHECK_THROWS_AS(reader.require_depth_size(120, 160), link::RecordingError);
}
