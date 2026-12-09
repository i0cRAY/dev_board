#include <doctest/doctest.h>

#include <cstdint>
#include <vector>

#include "core/config.h"
#include "link/messages.h"
#include "link/wire.h"
#include "link_net.h"
#include "test_support.h"

// 掉包、晚到、重複、重啟：開發板端 link 和 server 端 link 之間的可靠傳輸（dev_board_spec.md §9.1，M2 06）。
// 期望值照 §9.1 一條一條手算（E-1）：時間用整數毫秒，開發板每 50 ms 時間前進一次
using namespace dev_board;
using namespace test_support;

namespace {

constexpr const char* kConfigPath = "config/dev_board.json";

Config config() { return load_config(kConfigPath); }

// 開發板送出的 ack，種類是 type 的次數
int board_acks(const Net& net, link::AckType type) {
    int count = 0;
    for (const Sent<link::Ack>& sent : net.board_sent_of<link::Ack>()) {
        count += sent.message.ack_type == type ? 1 : 0;
    }
    return count;
}

// server 回的 ack，種類是 type 的次數
int server_acks(const Net& net, link::AckType type) {
    int count = 0;
    for (const Sent<link::Ack>& sent : net.server_sent_of<link::Ack>()) {
        count += sent.message.ack_type == type ? 1 : 0;
    }
    return count;
}

// 開發板送出的確認結果裡，請求是第一個 server session（kServerSession）的次數
int check_results_for_first_session(const Net& net) {
    int count = 0;
    for (const Sent<link::DropCheck>& sent : net.board_sent_of<link::DropCheck>()) {
        count += sent.message.request_session_id == Net::kServerSession ? 1 : 0;
    }
    return count;
}

}  // namespace

TEST_CASE("算完後重複的推薦請求：回 ack，重送快取的結果，不重算（§9.1 去重）") {
    Net net(config());
    net.stream(hover(7.5));
    net.run_to(500);
    const link::ServerLink::Request request = net.press_suggest();
    net.run_to(800);
    REQUIRE(net.board_sent_of<link::DropSuggestion>().size() == 1);

    // 重複送達：同一個 datagram 又到一次，這時最新的一幀已經比第一次用的晚
    net.press(request);
    net.run_to(900);

    const std::vector<Sent<link::DropSuggestion>> results = net.board_sent_of<link::DropSuggestion>();
    REQUIRE(results.size() == 2);
    CHECK(results[1].message.request_id == request.request_id);
    CHECK(results[1].message.frame_timestamp == results[0].message.frame_timestamp);
    CHECK(results[1].ms <= 810);  // 重複的請求到的那一步就重送，不用等開發板下一次時間前進（50 ms）
    CHECK(board_acks(net, link::AckType::suggest_request) == 2);
}

TEST_CASE("算完後重複的確認請求：重送快取的結果，不再收 10 幀（§9.1 去重）") {
    Net net(config());
    net.stream(hover(3.0));
    net.run_to(500);
    const link::ServerLink::Request request = net.press_check();
    net.run_to(2500);
    REQUIRE(net.board_sent_of<link::DropCheck>().size() == 1);

    net.press(request);
    net.run_to(2510);

    const std::vector<Sent<link::DropCheck>> results = net.board_sent_of<link::DropCheck>();
    REQUIRE(results.size() == 2);
    CHECK(results[1].message.frame_timestamp == results[0].message.frame_timestamp);
    CHECK(results[1].ms <= 2510);
    CHECK(board_acks(net, link::AckType::check_request) == 2);
}

TEST_CASE("還在算時重複的確認請求：只回 ack，結果只有一個（§9.1 去重）") {
    Net net(config());
    net.stream(hover(3.0));
    net.run_to(500);
    const link::ServerLink::Request request = net.press_check();
    net.run_to(800);

    net.press(request);
    net.run_to(2500);

    CHECK(board_acks(net, link::AckType::check_request) == 2);
    CHECK(net.board_sent_of<link::DropCheck>().size() == 1);
}

TEST_CASE("比同類指令目前最大的還小的 request_id 只回 ack：先到 16 再到 15，只回 16 的結果（manual-tests 2.12、§9.1）") {
    SUBCASE("確認") {
        Net net(config());
        // 沒有任何資料：確認馬上回 no_depth，不用收幀
        net.delay(Direction::to_board, server_sends<CheckRequest>(), 100);
        const std::uint32_t older = net.press_check().request_id;
        const std::uint32_t newer = net.press_check().request_id;
        REQUIRE(newer > older);
        net.run_to(300);

        const std::vector<Sent<link::DropCheck>> results = net.board_sent_of<link::DropCheck>();
        REQUIRE(results.size() == 1);
        CHECK(results[0].message.request_id == newer);
        CHECK(board_acks(net, link::AckType::check_request) == 2);
    }
    SUBCASE("推薦") {
        Net net(config());
        net.delay(Direction::to_board, server_sends<SuggestRequest>(), 100);
        const std::uint32_t older = net.press_suggest().request_id;
        const std::uint32_t newer = net.press_suggest().request_id;
        REQUIRE(newer > older);
        net.run_to(300);

        const std::vector<Sent<link::DropSuggestion>> results = net.board_sent_of<link::DropSuggestion>();
        REQUIRE(results.size() == 1);
        CHECK(results[0].message.request_id == newer);
        CHECK(board_acks(net, link::AckType::suggest_request) == 2);
    }
}

TEST_CASE("比較小、但已算完的 request_id 再到：回 ack，也重送快取的結果（§9.1）") {
    Net net(config());
    net.stream(hover(7.5));
    net.run_to(500);
    const link::ServerLink::Request older = net.press_suggest();
    net.run_to(700);
    net.press_suggest();
    net.run_to(900);
    REQUIRE(net.board_sent_of<link::DropSuggestion>().size() == 2);

    net.press(older);
    net.run_to(1000);

    const std::vector<Sent<link::DropSuggestion>> results = net.board_sent_of<link::DropSuggestion>();
    REQUIRE(results.size() == 3);
    CHECK(results[2].message.request_id == older.request_id);
    CHECK(results[2].message.frame_timestamp == results[0].message.frame_timestamp);
}

TEST_CASE("結果快取留最近 16 筆：第 17 筆擠掉第 1 筆（§9.1）") {
    Net net(config());
    // 沒有任何資料：每個確認馬上回 no_depth
    std::vector<link::ServerLink::Request> requests;
    for (int i = 0; i < 17; ++i) {
        requests.push_back(net.press_check());
        net.run_to(net.now_ms() + 10);
    }
    net.run_to(net.now_ms() + 100);  // 最後幾個請求要等開發板時間前進才交給核心
    REQUIRE(net.board_sent_of<link::DropCheck>().size() == 17);

    SUBCASE("第 1 筆已經不在快取裡：只回 ack") {
        net.press(requests[0]);
        net.run_to(net.now_ms() + 100);
        CHECK(net.board_sent_of<link::DropCheck>().size() == 17);
        CHECK(board_acks(net, link::AckType::check_request) == 18);
    }
    SUBCASE("第 2 筆還在：重送結果") {
        net.press(requests[1]);
        net.run_to(net.now_ms() + 100);
        const std::vector<Sent<link::DropCheck>> results = net.board_sent_of<link::DropCheck>();
        REQUIRE(results.size() == 18);
        CHECK(results[17].message.request_id == requests[1].request_id);
    }
}

TEST_CASE("server 重啟（session_id 換了、request_id 從頭開始）：新的請求不當成重複丟掉（manual-tests 2.13、§9.1）") {
    Net net(config());
    // 沒有任何資料：請求馬上有結果
    const std::uint32_t first_id = net.press_check().request_id;
    const std::uint32_t first_suggest = net.press_suggest().request_id;
    net.run_to(200);
    REQUIRE(net.board_sent_of<link::DropCheck>().size() == 1);
    REQUIRE(net.board_sent_of<link::DropSuggestion>().size() == 1);

    net.server.emplace(Net::kServerSession + 1);
    REQUIRE(net.press_check().request_id == 0);
    REQUIRE(net.press_suggest().request_id == 1);
    REQUIRE(first_id == 0);
    REQUIRE(first_suggest == 1);
    net.run_to(400);

    // 沒有重送舊 session 的快取：結果是新的，帶新的 session
    const std::vector<Sent<link::DropCheck>> checks = net.board_sent_of<link::DropCheck>();
    REQUIRE(checks.size() == 2);
    CHECK(checks[1].message.request_session_id == Net::kServerSession + 1);
    const std::vector<Sent<link::DropSuggestion>> suggestions = net.board_sent_of<link::DropSuggestion>();
    REQUIRE(suggestions.size() == 2);
    CHECK(suggestions[1].message.request_session_id == Net::kServerSession + 1);
}

TEST_CASE("結果 300 ms 沒收到 ack 就重送，最多 3 次，之後不再送（§9.1）") {
    Net net(config());
    // server 的 ack 全部掉包。沒有任何資料：確認馬上有結果
    net.drop(Direction::to_board, server_ack(link::AckType::drop_check), 100);
    net.press_check();

    net.run_to(3000);

    const std::vector<Sent<link::DropCheck>> results = net.board_sent_of<link::DropCheck>();
    REQUIRE(results.size() == 4);  // 第一次加重送 3 次
    CHECK(results[1].ms - results[0].ms == 300);
    CHECK(results[2].ms - results[1].ms == 300);
    CHECK(results[3].ms - results[2].ms == 300);
    CHECK(results[3].message.request_id == results[0].message.request_id);
}

TEST_CASE("重送的結果收到 ack 就停：第一個 ack 掉包，300 ms 後重送一次，之後不再送（§9.1）") {
    Net net(config());
    net.drop(Direction::to_board, server_ack(link::AckType::drop_suggestion), 1);
    net.press_suggest();

    net.run_to(3000);

    CHECK(net.board_sent_of<link::DropSuggestion>().size() == 2);
}

TEST_CASE("一般情況下結果只送一次：收到 ack 就不重送（§9.1）") {
    Net net(config());
    net.press_check();

    net.run_to(3000);

    CHECK(net.board_sent_of<link::DropCheck>().size() == 1);
}

TEST_CASE("server 的 session_id 換了：停止重送上一個 session 的結果（manual-tests 2.13、§9.1）") {
    Net net(config());
    net.drop(Direction::to_board, server_ack(link::AckType::drop_check), 100);
    net.press_check();
    net.run_to(400);  // 結果在 50 ms 送出，350 ms 重送過一次
    REQUIRE(net.board_sent_of<link::DropCheck>().size() == 2);

    // 重啟後的 server 送一個新的請求，開發板看到新的 session
    net.server.emplace(Net::kServerSession + 1);
    net.press_suggest();
    net.run_to(3000);

    CHECK(check_results_for_first_session(net) == 2);
}

TEST_CASE("重複的請求從快取重送結果，這一次也照 300 ms 沒 ack 重送最多 3 次（M2 06 使用者決定）") {
    Net net(config());
    const link::ServerLink::Request request = net.press_check();
    net.run_to(500);
    REQUIRE(net.board_sent_of<link::DropCheck>().size() == 1);  // 第一次的 ack 正常收到

    net.drop(Direction::to_board, server_ack(link::AckType::drop_check), 100);
    net.press(request);
    net.run_to(3000);

    const std::vector<Sent<link::DropCheck>> results = net.board_sent_of<link::DropCheck>();
    REQUIRE(results.size() == 5);  // 第一次，加上從快取送的一次和重送 3 次
    // 從快取送的那一次在請求到的那一步，重送在開發板的時間前進（每 50 ms）：300 ms 後第一個時間前進
    CHECK(results[2].ms - results[1].ms >= 300);
    CHECK(results[2].ms - results[1].ms < 350);
    CHECK(results[4].ms - results[3].ms == 300);
}

namespace {

// server 收到的、開發板 session 是 session_id 的某一種 payload 的次數
template <typename Payload>
int accepted_from(const Net& net, std::uint32_t session_id) {
    int count = 0;
    for (const link::BoardMessage& message : net.accepted) {
        count += message.envelope.session_id == session_id && std::holds_alternative<Payload>(message.payload) ? 1 : 0;
    }
    return count;
}

}  // namespace

TEST_CASE("請求 300 ms 沒收到 ack 就重送，最多 3 次，之後不再送（§9.1）") {
    Net net(config());
    // 開發板回的 ack 和結果都掉包：結果也到了就知道開發板收到請求了，不用再送
    net.drop(Direction::to_server, board_ack(link::AckType::check_request), 100);
    net.drop(Direction::to_server, board_sends<link::DropCheck>(), 100);
    net.press_check();

    net.run_to(3000);

    const std::vector<Sent<CheckRequest>> sent = net.server_sent_of<CheckRequest>();
    REQUIRE(sent.size() == 4);  // 第一次加重送 3 次
    CHECK(sent[1].ms - sent[0].ms == 300);
    CHECK(sent[2].ms - sent[1].ms == 300);
    CHECK(sent[3].ms - sent[2].ms == 300);
    for (const Sent<CheckRequest>& request : sent) {
        CHECK(request.message.request_id == sent[0].message.request_id);
    }
    // 開發板收到 4 次，只算一次，每次都回 ack
    CHECK(board_acks(net, link::AckType::check_request) == 4);
}

TEST_CASE("請求收到 ack 就不重送（§9.1）") {
    Net net(config());
    net.press_check();
    net.press_suggest();

    net.run_to(3000);

    CHECK(net.server_sent_of<CheckRequest>().size() == 1);
    CHECK(net.server_sent_of<SuggestRequest>().size() == 1);
}

TEST_CASE("server 送出新的同類指令，停止重送舊的；不同類的不受影響（§9.1）") {
    Net net(config());
    net.drop(Direction::to_server, board_ack(link::AckType::check_request), 100);
    net.drop(Direction::to_server, board_ack(link::AckType::suggest_request), 100);
    net.drop(Direction::to_server, board_sends<link::DropCheck>(), 100);
    net.drop(Direction::to_server, board_sends<link::DropSuggestion>(), 100);
    const std::uint32_t old_check = net.press_check().request_id;
    net.run_to(100);
    const std::uint32_t suggest = net.press_suggest().request_id;
    const std::uint32_t new_check = net.press_check().request_id;

    net.run_to(3000);

    int old_check_sends = 0;
    int new_check_sends = 0;
    for (const Sent<CheckRequest>& sent : net.server_sent_of<CheckRequest>()) {
        old_check_sends += sent.message.request_id == old_check ? 1 : 0;
        new_check_sends += sent.message.request_id == new_check ? 1 : 0;
    }
    int suggest_sends = 0;
    for (const Sent<SuggestRequest>& sent : net.server_sent_of<SuggestRequest>()) {
        suggest_sends += sent.message.request_id == suggest ? 1 : 0;
    }
    CHECK(old_check_sends == 1);  // 送出新的確認之前還沒到 300 ms
    CHECK(new_check_sends == 4);
    CHECK(suggest_sends == 4);
}

TEST_CASE("15 掉包，送 16，15 的重送晚到：只回 16 的結果（manual-tests 2.12、§9.1）") {
    Net net(config());
    net.drop(Direction::to_board, server_sends<CheckRequest>(), 1);
    net.delay(Direction::to_board, server_sends<CheckRequest>(), 500, 1);
    const std::uint32_t request_15 = net.press_check().request_id;  // 掉包
    net.run_to(350);  // 15 在 300 ms 重送，晚 500 ms 到
    const std::uint32_t request_16 = net.press_check().request_id;

    net.run_to(3000);

    CHECK(net.server_sent_of<CheckRequest>().size() == 3);  // 15 送一次、重送一次，16 一次
    REQUIRE(net.accepted_of<link::DropCheck>().size() == 1);
    CHECK(net.accepted_of<link::DropCheck>()[0].request_id == request_16);
    for (const Sent<link::DropCheck>& sent : net.board_sent_of<link::DropCheck>()) {
        CHECK(sent.message.request_id != request_15);
    }
    CHECK(board_acks(net, link::AckType::check_request) == 2);  // 16 和晚到的 15 都回 ack
}

TEST_CASE("結果重複送達：第二次不是正在等的 request_id，照樣回 ack，內容丟掉（§9.1）") {
    Net net(config());
    net.duplicate(Direction::to_server, board_sends<link::DropCheck>(), 1);
    net.press_check();

    net.run_to(500);

    CHECK(net.accepted_of<link::DropCheck>().size() == 1);
    int discarded_checks = 0;
    for (const link::BoardMessage& message : net.discarded) {
        discarded_checks += std::holds_alternative<link::DropCheck>(message.payload) ? 1 : 0;
    }
    CHECK(discarded_checks == 1);
    CHECK(server_acks(net, link::AckType::drop_check) == 2);
}

TEST_CASE("結果的 request_session_id 跟 server 目前的不同：丟掉，照樣回 ack（§9.1、§12）") {
    Net net(config());
    net.stream(hover(3.0));
    net.run_to(500);
    net.press_check();
    net.run_to(700);
    // 收幀途中 server 重啟，新 session 的 request_id 從頭開始，剛好跟等待中的一樣，核心不理它（§12）
    net.server.emplace(Net::kServerSession + 1);
    REQUIRE(net.press_check().request_id == 0);

    net.run_to(2500);

    REQUIRE_FALSE(net.board_sent_of<link::DropCheck>().empty());
    CHECK(net.board_sent_of<link::DropCheck>()[0].message.request_session_id == Net::kServerSession);
    CHECK(net.accepted_of<link::DropCheck>().empty());
    CHECK_FALSE(net.discarded.empty());
    CHECK_FALSE(net.server_sent_of<link::Ack>().empty());  // 照樣回 ack
}

TEST_CASE("ack 後 2.5 秒沒結果：用同一個 request_id 再送一次，拿到快取的結果（§9.1）") {
    Net net(config());
    net.stream(hover(3.0));
    net.run_to(500);
    // 結果和它的 3 次重送全部掉包
    net.drop(Direction::to_server, board_sends<link::DropCheck>(), 4);
    const std::uint32_t request_id = net.press_check().request_id;

    net.run_to(10000);

    const std::vector<Sent<CheckRequest>> sent = net.server_sent_of<CheckRequest>();
    REQUIRE(sent.size() == 2);  // 只再送一次
    CHECK(sent[1].message.request_id == request_id);
    // 第一次的 ack 在送出後下一步（10 ms）收到，從那時算 2.5 秒
    CHECK(sent[1].ms - sent[0].ms == 2510);
    REQUIRE(net.accepted_of<link::DropCheck>().size() == 1);
    // 取快取：沒有重算（重算要再收 10 幀，時間和 frame_timestamp 都會不同）
    const std::vector<Sent<link::DropCheck>> results = net.board_sent_of<link::DropCheck>();
    CHECK(net.accepted_of<link::DropCheck>()[0].frame_timestamp == results[0].message.frame_timestamp);
}

TEST_CASE("再送一次的請求沒收到 ack：也 300 ms 重送，最多 3 次，不會再問第三次（M2 06 使用者決定）") {
    Net net(config());
    net.drop(Direction::to_server, board_sends<link::DropCheck>(), 1000);
    net.press_check();
    net.run_to(100);  // 第一次的 ack 正常收到
    net.drop(Direction::to_server, board_ack(link::AckType::check_request), 1000);

    net.run_to(15000);

    // 第一次、2.5 秒後再問一次、再問之後重送 3 次
    CHECK(net.server_sent_of<CheckRequest>().size() == 5);
}

TEST_CASE("height、heartbeat 的 seq 比上一則舊就丟掉（§9.1）") {
    SUBCASE("height") {
        Net net(config());
        // 沒有資料：每次時間前進（50 ms）送一個 height。第一個晚到，後面的 seq 比它大已經先到了
        net.delay(Direction::to_server, board_sends<link::Height>(), 100, 1);

        net.run_to(300);

        REQUIRE(net.discarded.size() == 1);
        CHECK(std::holds_alternative<link::Height>(net.discarded[0].payload));
    }
    SUBCASE("heartbeat") {
        Net net(config());
        net.delay(Direction::to_server, board_sends<link::Heartbeat>(), 1100, 1);

        net.run_to(1500);

        REQUIRE(net.discarded.size() == 1);
        CHECK(std::holds_alternative<link::Heartbeat>(net.discarded[0].payload));
    }
}

TEST_CASE("結果不看 seq：晚到、seq 比後來的 height 舊也收下（§9.1）") {
    Net net(config());
    net.delay(Direction::to_server, board_sends<link::DropCheck>(), 200, 1);
    net.press_check();

    net.run_to(500);

    CHECK(net.accepted_of<link::DropCheck>().size() == 1);
    CHECK(net.discarded.empty());
}

TEST_CASE("開發板重啟（session_id 換了、seq 從頭開始）：新的 height 不被當成舊的丟掉（manual-tests 2.14、§9.1）") {
    Net net(config());
    net.run_to(2100);  // 舊的 session 已經送了很多則（每 50 ms 一個 height，每秒一個 heartbeat），seq 到 40 以上
    net.board.emplace(net.config, Net::kBoardSession + 1);

    net.run_to(2600);

    CHECK(net.discarded.empty());
    CHECK(accepted_from<link::Height>(net, Net::kBoardSession + 1) >= 9);
}

TEST_CASE("ack 只停止它對得上的那一個結果：種類或 request_id 不同的照樣重送（§9.1）") {
    SUBCASE("推薦的 ack 掉包，確認的 ack 收到：只有推薦重送") {
        Net net(config());
        net.drop(Direction::to_board, server_ack(link::AckType::drop_suggestion), 100);
        net.press_suggest();
        net.press_check();

        net.run_to(3000);

        CHECK(net.board_sent_of<link::DropSuggestion>().size() == 4);
        CHECK(net.board_sent_of<link::DropCheck>().size() == 1);
    }
    SUBCASE("兩個推薦，第一個的 ack 掉包：只有第一個重送") {
        Net net(config());
        net.drop(Direction::to_board, server_ack(link::AckType::drop_suggestion), 1);
        const std::uint32_t first = net.press_suggest().request_id;
        net.run_to(10);  // 第二個請求在第一個的結果之後才送出：結果和 ack 各自成對
        net.run_to(100);
        const std::uint32_t second = net.press_suggest().request_id;

        net.run_to(3000);

        int first_results = 0;
        int second_results = 0;
        for (const Sent<link::DropSuggestion>& sent : net.board_sent_of<link::DropSuggestion>()) {
            first_results += sent.message.request_id == first ? 1 : 0;
            second_results += sent.message.request_id == second ? 1 : 0;
        }
        CHECK(first_results == 2);  // ack 掉包，重送一次後 ack 收到
        CHECK(second_results == 1);
    }
}

TEST_CASE("server 重啟之前收到、重啟之後才算出結果的請求：結果照送一次，不快取也不重送（§9.1、§12）") {
    Net net(config());
    net.drop(Direction::to_board, server_ack(link::AckType::drop_check), 100);
    net.press_check();   // 20 ms 前到，排著等開發板時間前進
    net.run_to(20);
    net.server.emplace(Net::kServerSession + 1);
    net.press_suggest();  // 新 session 的請求，開發板看到新的 session

    net.run_to(3000);

    CHECK(check_results_for_first_session(net) == 1);
}

TEST_CASE("再問一次只問一次：再問之後結果還是沒來，不會再問第三次（§9.1）") {
    Net net(config());
    net.drop(Direction::to_server, board_sends<link::DropCheck>(), 1000);
    net.press_check();

    net.run_to(15000);

    CHECK(net.server_sent_of<CheckRequest>().size() == 2);
}

TEST_CASE("不是正在等的 request_id 的結果：照樣回 ack，內容丟掉（§9.1）") {
    Net net(config());
    // 15 的結果晚到：到的時候 server 已經改等 16 了，而 16 的結果還沒到
    net.delay(Direction::to_server, board_sends<link::DropCheck>(), 200, 1);
    net.delay(Direction::to_server, board_sends<link::DropCheck>(), 400, 1);
    const std::uint32_t request_15 = net.press_check().request_id;
    net.run_to(60);  // 開發板算出 15 的結果，晚 200 ms 才到
    const std::uint32_t request_16 = net.press_check().request_id;

    net.run_to(1000);

    REQUIRE(net.accepted_of<link::DropCheck>().size() == 1);
    CHECK(net.accepted_of<link::DropCheck>()[0].request_id == request_16);
    // 丟掉的裡面有 15 的結果（16 的結果 400 ms 才到，開發板在那之前 300 ms 重送過，那一則也是重複的）
    int discarded_15 = 0;
    int discarded_checks = 0;
    for (const link::BoardMessage& message : net.discarded) {
        const auto* check = std::get_if<link::DropCheck>(&message.payload);
        discarded_checks += check ? 1 : 0;
        discarded_15 += check && check->request_id == request_15 ? 1 : 0;
    }
    CHECK(discarded_15 == 1);
    // 收到的每個結果都回 ack，包括丟掉的
    CHECK(server_acks(net, link::AckType::drop_check) ==
          static_cast<int>(net.accepted_of<link::DropCheck>().size()) + discarded_checks);
}

TEST_CASE("快取重送之前已經重送過幾次：重複的請求到，重送的次數從頭算（M2 06 使用者決定）") {
    Net net(config());
    net.drop(Direction::to_board, server_ack(link::AckType::drop_check), 100);
    const link::ServerLink::Request request = net.press_check();
    net.run_to(400);  // 結果 50 ms 送出，350 ms 重送過一次
    REQUIRE(net.board_sent_of<link::DropCheck>().size() == 2);

    net.press(request);
    net.run_to(3000);

    // 原來的 2 次，加上從快取送的一次和重送 3 次
    CHECK(net.board_sent_of<link::DropCheck>().size() == 6);
}

TEST_CASE("再問一次的請求有自己的 3 次重送：之前重送過也從頭算（M2 06 使用者決定）") {
    Net net(config());
    net.drop(Direction::to_server, board_sends<link::DropCheck>(), 1000);
    net.drop(Direction::to_server, board_ack(link::AckType::check_request), 1);  // 第一次的 ack 掉包，300 ms 後重送
    net.press_check();
    net.run_to(2000);  // 重送後的 ack 收到了
    net.drop(Direction::to_server, board_ack(link::AckType::check_request), 1000);

    net.run_to(15000);

    // 第一次、300 ms 的重送、2.5 秒後再問一次、再問之後重送 3 次
    CHECK(net.server_sent_of<CheckRequest>().size() == 6);
}

namespace {

// server 之外的人編的請求：request_id 自己指定。推薦和確認各自去重，所以 request_id 可以相同
link::ServerLink::Request crafted(const link::ServerMessage::Payload& payload) {
    return {0, link::wire::encode(link::ServerMessage{{Net::kServerSession, 0, std::nullopt}, payload}), payload};
}

}  // namespace

TEST_CASE("推薦和確認的 request_id 相同：各自算、各自去重、各自的 ack 只停各自的結果（§9.1 的 type）") {
    Net net(config());
    const link::ServerLink::Request suggest = crafted(SuggestRequest{5, false});
    const link::ServerLink::Request check = crafted(CheckRequest{5});
    SUBCASE("各自去重，重複的拿到自己那一種的快取") {
        net.press(suggest);
        net.press(check);
        net.run_to(200);
        REQUIRE(net.board_sent_of<link::DropSuggestion>().size() == 1);
        REQUIRE(net.board_sent_of<link::DropCheck>().size() == 1);

        net.press(check);
        net.run_to(300);

        CHECK(net.board_sent_of<link::DropSuggestion>().size() == 1);
        CHECK(net.board_sent_of<link::DropCheck>().size() == 2);
    }
    SUBCASE("確認的 ack 收到，推薦的 ack 掉包：只有推薦重送") {
        net.drop(Direction::to_board, server_ack(link::AckType::drop_suggestion), 100);
        net.press(suggest);
        net.press(check);

        net.run_to(3000);

        CHECK(net.board_sent_of<link::DropSuggestion>().size() == 4);
        CHECK(net.board_sent_of<link::DropCheck>().size() == 1);
    }
}

TEST_CASE("seq 剛好跟上一則一樣不算舊：重複送達的 height 兩則都收（§9.1 只丟「比上一則舊」的，review P2）") {
    Net net(config());
    // 沒有資料：每次時間前進（50 ms）送一個 height。第一個送兩次，seq 一樣
    net.duplicate(Direction::to_server, board_sends<link::Height>(), 1);

    net.run_to(200);

    CHECK(net.discarded.empty());
}

TEST_CASE("舊請求晚到的 ack 不會讓新請求停止重送：ack 只對得上它自己的 request_id（§9.1，review P2）") {
    Net net(config());
    // 結果全部掉包，才看得出 ack 對重送的影響
    net.drop(Direction::to_server, board_sends<link::DropCheck>(), 1000);
    net.delay(Direction::to_server, board_ack(link::AckType::check_request), 500, 1);  // 舊請求的 ack 晚到
    net.drop(Direction::to_server, board_ack(link::AckType::check_request), 1000);    // 新請求的 ack 全部掉包
    net.press_check();
    net.run_to(100);
    const std::uint32_t newer = net.press_check().request_id;

    net.run_to(1100);

    int newer_sends = 0;
    for (const Sent<CheckRequest>& sent : net.server_sent_of<CheckRequest>()) {
        newer_sends += sent.message.request_id == newer ? 1 : 0;
    }
    CHECK(newer_sends == 4);  // 100 ms 送出，300 ms 間隔重送 3 次，晚到的舊 ack（約 510 ms）不影響
}
