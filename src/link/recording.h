#pragma once

#include <cstddef>
#include <cstdint>
#include <iosfwd>
#include <optional>
#include <stdexcept>
#include <vector>

#include "core/decision_core.h"

// 錄檔（M2 spec Q3、Q10）：開發板端 link 的每個輸入加上它的「現在」，寫成一個檔案。
// 離線回放和回放程式讀它。檔案是二進位、little-endian：
//
//   檔頭   "DBRC"（4 bytes）、格式版本 u16（目前 2）、開發板這次的 session_id u32、設定檔 camera.depth 的寬 u16、高 u16
//   每個輸入  種類 u8、現在 i64（steady_clock 從它的起點算起的奈秒）、資料長度 u32、資料
//
// 資料只有 tcp_bytes、mavlink、server_datagram 有（收到的位元組原樣），其他種類的長度是 0。
// session_id 放在檔頭：離線回放要用同一個 session_id，送出的 datagram 才跟當時一模一樣。
// 設定檔不在檔裡：離線回放、回放程式要用錄的時候同一份設定檔（各個門檻都會影響結果）。只有 camera.depth 的尺寸
// 記在檔頭、讀的時候檢查：尺寸不同時每一幀都被判成錯亂，輸出看起來合理、其實整個是錯的。門檻改了檢查不到
// 檔案格式改了要把版本加 1，讀到不認得的版本是 RecordingError。
// 不開 socket、不讀時鐘（CODING_STANDARDS A-1）：讀寫的 stream 由呼叫端開
namespace dev_board::link {

// 錄檔寫不進去、或讀到的檔案不是這個格式（版本不對、種類不認得、長度離譜）。訊息說明哪裡不對
struct RecordingError : std::runtime_error {
    using std::runtime_error::runtime_error;
};

// 開發板端 link 的輸入種類（M2 spec「模組」）
enum class InputKind {
    tcp_bytes,           // 從深度的 TCP 連線收到的位元組
    mavlink,             // 一個 MAVLink datagram
    server_datagram,     // server 的一個 datagram
    tick,                // 時間前進
    tcp_disconnected,    // 深度的 TCP 連線斷了
    tcp_connected,       // 深度的 TCP 連線連上了
};

// 錄下來的一個輸入
struct RecordedInput {
    InputKind kind;
    Now now;                          // 呼叫端帶給 link 的本機單調時鐘
    std::vector<std::uint8_t> bytes;  // tcp_bytes、mavlink、server_datagram 的內容，其他種類是空的
};

class RecordingWriter {
public:
    // 馬上寫檔頭。寫不進去丟 RecordingError
    // depth_width、depth_height 是這次用的設定檔的 camera.depth 尺寸，寫進檔頭
    RecordingWriter(std::ostream& out, std::uint32_t session_id, int depth_width, int depth_height);

    // 寫一個輸入。data、size 是 tcp_bytes、mavlink、server_datagram 的內容，其他種類傳 nullptr、0。
    // 寫不進去（磁碟滿了）丟 RecordingError：少寫的錄檔不能拿來重現，要停下來讓人知道。
    // 時間前進寫完就 flush，程式被殺掉時最多少一個時間前進之後的幾筆
    void write(InputKind kind, Now now, const std::uint8_t* data, std::size_t size);

private:
    std::ostream& out_;
};

class RecordingReader {
public:
    // 讀檔頭。不是錄檔、版本不認得丟 RecordingError
    explicit RecordingReader(std::istream& in);

    // 錄的時候開發板端 link 的 session_id
    std::uint32_t session_id() const { return session_id_; }
    // 錄的時候設定檔的 camera.depth 尺寸
    int depth_width() const { return depth_width_; }
    int depth_height() const { return depth_height_; }
    // 現在用的設定檔的 camera.depth 尺寸跟錄的時候不同就丟 RecordingError，訊息有兩邊的尺寸：
    // 尺寸不同時每一幀都會被判成錯亂，離線回放印出來的結果看起來合理、其實整個是錯的
    void require_depth_size(int width, int height) const;

    // 下一個輸入；讀完了是空的。種類不認得、資料長度超過 kMaxInputBytes 丟 RecordingError。
    // 最後一個輸入寫到一半（程式被殺掉）時回空的，truncated() 變成 true：前面讀到的照常能用
    std::optional<RecordedInput> next();
    // 檔案結尾有寫到一半的輸入
    bool truncated() const { return truncated_; }

private:
    std::istream& in_;
    std::uint32_t session_id_ = 0;
    int depth_width_ = 0;
    int depth_height_ = 0;
    bool truncated_ = false;
};

// 一個輸入的資料最長多少 bytes：擋掉壞檔的長度欄位（一次 recv 不會超過 socket 的接收緩衝，遠小於這個數字）
constexpr std::size_t kMaxInputBytes = 64 * 1024 * 1024;

}  // namespace dev_board::link
