#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <variant>
#include <vector>

#include "core/config.h"
#include "core/decision_core.h"
#include "link/depth_reader.h"
#include "link/depth_tcp.h"
#include "link/messages.h"
#include "link/recording.h"

namespace dev_board::link {

// on_tcp_bytes 的結果
struct TcpOutcome {
    // 資料錯亂（§4）時是錯的那個表頭，呼叫端印出來讓人看是哪一邊設錯
    std::optional<DepthHeader> corrupt_header;
    // 這次切出的完整幀數（只交最新一幀給核心，被丟掉的舊幀也算）。只收到半個表頭時是 0：
    // 開發板程式要等完整的一幀才算連線恢復，不然表頭分兩次送來的錯亂來源每秒會印一次「連上」（M2 03 review 第四輪 A1）
    int frames = 0;
    // 要送給 server 的 datagram（核心這次回的高度），依序送出
    std::vector<Datagram> to_server;
    // 資料錯亂：呼叫端要關掉這條連線、重連
    bool reconnect() const { return corrupt_header.has_value(); }
};

// 開發板端的通訊邏輯：拿掉 socket 的開發板程式（M2 spec「模組」）。事件進、要送給 server 的 datagram 出。
// 跟核心一樣不開 socket、不讀時鐘，「現在」由呼叫端帶進來（CODING_STANDARDS A-1、A-2）
class BoardLink {
public:
    // session_id 是開發板程式這次啟動隨機產生的（§9.1）
    BoardLink(const Config& config, std::uint32_t session_id);

    // 時間前進。核心要求至少每 timing.interpolation_max_ms 呼叫一次（decision_core.h），
    // now 不能比上一次小。回傳要送給 server 的 datagram，依序送出
    std::vector<Datagram> on_tick(Now now);

    // 從深度的 TCP 連線收到的位元組（§4），可以在任意位置切開。一次收到好幾幀時只把最新一幀交給核心，
    // 被丟掉的舊幀也算進 heartbeat 的 fps。呼叫端每次輪到讀取時把 socket 收得到的全部讀完再一起交進來。
    // 表頭錯亂（payload_size 跟 width × height × 2 對不上，或尺寸跟設定檔 camera.depth 不同）時要求重連，
    // 這條連線之後收到的位元組都不收，直到 on_tcp_connected
    TcpOutcome on_tcp_bytes(const std::uint8_t* data, std::size_t size, Now now);
    // 收到一個 MAVLink datagram（§4，PX4 onboard instance）：只取 ATTITUDE、LOCAL_POSITION_NED，其他忽略。
    // 解不出來的位元組也忽略（網路收到的資料，不是呼叫端的錯，C-1）。回傳要送給 server 的 datagram，依序送出
    std::vector<Datagram> on_mavlink(const std::uint8_t* data, std::size_t size, Now now);
    // 收到 server 的一個 datagram（§9.1）：推薦、確認的請求這次只回 ack，下一個事件（時間前進、深度、MAVLink）
    // 一開頭才用這次的 now 交給核心，結果在那個或之後的事件送出（帶請求的 session_id）。所以 ack 不用等推薦算完，
    // 呼叫端要在請求之後照常時間前進（開發板程式每 50 ms 一次）。
    // 解不出來的位元組忽略（網路收到的資料，C-1）。回傳要送給 server 的 datagram（ack），依序送出
    std::vector<Datagram> on_server_datagram(const std::uint8_t* data, std::size_t size, Now now);
    // 深度的 TCP 連線斷了、重連成功：丟掉切到一半的幀，從下一個表頭開始切
    void on_tcp_disconnected(Now now);
    void on_tcp_connected(Now now);

    // 錄檔（M2 spec Q3、Q10）：之後交給這個 link 的每個輸入（on_* 的參數和 now）在處理之前先寫進 writer，
    // 寫不進去丟 RecordingError。writer 的 session_id 要跟建立時給的一樣，離線回放才重現得出同樣的 datagram。
    // 在第一個輸入之前呼叫，writer 要比這個 link 活得久
    void record_to(RecordingWriter& writer);

private:
    // 交給核心的請求：結果要帶它的 session_id（§9.1 request_session_id）
    struct Asked {
        std::uint32_t request_id;
        std::uint32_t session_id;
    };

    // server 的訊息交給核心（std::visit 用）
    struct HandleServer {
        BoardLink& link;
        std::uint32_t session_id;
        Now now;
        std::vector<Datagram>& to_server;
        void operator()(const SuggestRequest& request) const;
        void operator()(const CheckRequest& request) const;
        void operator()(const Ack& ack) const;
    };

    // 收到、還沒交給核心的請求
    struct Queued {
        std::variant<SuggestRequest, CheckRequest> request;
        std::uint32_t session_id;
        Now now;
    };

    // 排著的請求交給核心，結果接在 to_server 後面（std::visit 用）
    struct FeedRequest {
        BoardLink& link;
        std::uint32_t session_id;
        Now received_at;  // 收到請求的時間：交給核心用
        Now sent_at;      // 現在這個事件的時間：結果在這時送出，重送的 300 ms 從這時算
        std::vector<Datagram>& to_server;
        void operator()(const SuggestRequest& request) const;
        void operator()(const CheckRequest& request) const;
    };

    // §9.1 去重：request_id 要不要交給核心。ack 先回了；回傳 false 的是重複的或比同類指令目前最大的還小的：
    // 已算完的（快取裡有）重送結果，其他只有 ack。回傳 true 的記成這一類目前最大的 request_id。
    // newest 是這一類指令目前最大的 request_id（推薦、確認各一個）
    bool admit(AckType result_type, std::uint32_t request_id, std::optional<std::uint32_t>& newest, Now now,
               std::vector<Datagram>& to_server);
    // 收到 server 的任何訊息：session_id 跟上次不同就是 server 重啟了（§9.1），清掉記住的 request_id 和結果快取
    void note_server_session(std::uint32_t session_id);

    // 排著的請求交給核心，結果接在 to_server 後面。每個事件一開頭呼叫，now 是這個事件的時間
    void feed_requests(Now now, std::vector<Datagram>& to_server);

    // 姿態、位置交給核心（std::visit 用）
    struct FeedCore {
        BoardLink& link;
        Now now;
        Results operator()(const Attitude& attitude) const;
        Results operator()(const Position& position) const;
    };

    // 核心這次回的結果裡要送給 server 的，接在 to_server 後面
    void send_results(const Results& results, Now now, std::vector<Datagram>& to_server);
    // 結果編成 datagram 接在 to_server 後面；請求是 server 目前的 session 的就記進快取（§9.1）
    void send_result(AckType type, std::uint32_t request_id, std::uint32_t request_session_id,
                     BoardMessage::Payload result, Now now, std::vector<Datagram>& to_server);
    // 加上外層欄位（seq 遞增）編成 datagram
    Datagram encode(BoardMessage::Payload payload);

    // 已算完、帶 server 目前的 session 的結果：請求重複送達時重送（§9.1 最近 16 筆），
    // 也用來重送沒收到 ack 的結果（300 ms、最多 3 次）。被擠出快取的結果不再重送
    struct Cached {
        AckType type;  // 結果的種類，跟 server 回的 ack 的 ack_type 一樣：drop_suggestion、drop_check
        std::uint32_t request_id;
        BoardMessage::Payload result;  // DropSuggestion 或 DropCheck
        bool acked = false;            // server 回過 ack
        int resends = 0;               // 沒收到 ack 重送過幾次
        Now next_resend;               // 最近一次送出之後 300 ms：這之前不重送
    };
    // 沒收到 ack、也還沒重送滿 3 次的結果，300 ms 到了就重送，接在 to_server 後面（§9.1）
    void resend_unacked(Now now, std::vector<Datagram>& to_server);

    // 錄檔打開時，輸入先寫進去再處理
    void record(InputKind kind, Now now, const std::uint8_t* data = nullptr, std::size_t size = 0);

    RecordingWriter* recorder_ = nullptr;  // 沒有打開錄檔是空的
    DecisionCore core_;
    depth::Reader depth_;
    std::uint32_t session_id_;
    std::uint32_t seq_ = 0;  // 下一則訊息的 seq，所有種類共用一個（§9.1 每個發送端各自遞增）
    std::optional<Now> next_heartbeat_;  // 下一則 heartbeat 最早的時間；還沒送過是空的
    std::optional<std::uint32_t> server_session_;  // server 最近一則訊息的 session_id；還沒收過是空的
    // 這個 server session 裡，同一類指令（推薦、確認）目前最大的 request_id（§9.1）
    std::optional<std::uint32_t> newest_suggest_id_;
    std::optional<std::uint32_t> newest_check_id_;
    std::deque<Cached> cache_;  // 舊的在前
    std::vector<Queued> requests_;  // 還沒交給核心的請求，舊的在前
    // 結果是哪個請求的，照核心的約定（decision_core.h）推：不能只看 request_id，server 重啟後
    // 新的 session 會用到同樣的 request_id（review A1），同一個請求也可能重複送達（review S1）
    Asked suggestion_{};  // 最後交給核心的推薦請求：新的一定取代舊的，推薦的結果都是它的
    std::optional<Asked> check_;  // 核心等待中的確認請求，跟核心的一樣：接受時設、回結果時清掉
    std::deque<Now> frames_at_;  // 最近從 TCP 切出的每一幀的本機時間，舊的在前
    // §9.1 外層的 timestamp：最後一次已知的 sim time（只來自深度幀和 PX4，最後收到的那一筆），從沒收過是空的
    std::optional<std::uint64_t> sim_time_ms_;
};

}  // namespace dev_board::link
