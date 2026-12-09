#pragma once

#include <optional>
#include <string>

#include "link/messages.h"

namespace dev_board::link {

// 公尺印到公釐；沒有值印 "null"（§9.3 的寫法）
std::string metres_text(const std::optional<double>& metres);

// ack 印成「ack ack_type=… request_id=…」，ack_type 用 spec 的字串（§9.2）
std::string describe_ack(const Ack& ack);

// 開發板送給 server 的一則訊息印成一行：「type 欄位=值… session_id=… seq=… timestamp=…」，欄位名稱照 §9.2。
// ok=true 時不印 counts、ok=false 時不印位置欄位（§9.2 不送）；沒有值印 null。
// 不含收到的時間：同一串訊息每次印出來都一樣，假 server 的檔案和離線回放的輸出可以逐行比對（M2 spec user story 14、16）
std::string describe(const BoardMessage& message);

// 開發板送出的一個 datagram 解碼後印成一行（同上）。解不出來印「undecodable datagram: N bytes」
std::string describe(const Datagram& datagram);

}  // namespace dev_board::link
