#pragma once

#include <iosfwd>
#include <vector>

#include "core/config.h"
#include "link/messages.h"

namespace dev_board::link {

// 離線回放的結果
struct OfflineReplay {
    // 開發板端 link 要送給 server 的 datagram，照錄檔裡輸入的順序、送出的順序
    std::vector<Datagram> sent;
    // 錄檔最後一個輸入寫到一半（RecordingReader::truncated）
    bool truncated = false;
};

// 離線回放（M2 spec Q10）：讀錄檔，照裡面的順序和「現在」把每個輸入餵給一個新的開發板端 link，
// 不開 socket、不讀時鐘。link 的 session_id 用檔頭裡的，所以同一份錄檔（和同一份設定檔）每次回放送出的 datagram
// 一模一樣，也跟錄的當時送出的一樣。config 要用錄的時候那一份。
// 不是錄檔、讀到壞的輸入、config 的 camera.depth 尺寸跟錄的時候不同丟 RecordingError
OfflineReplay replay_offline(std::istream& recording, const Config& config);

}  // namespace dev_board::link
