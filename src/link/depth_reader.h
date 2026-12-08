#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "core/config.h"
#include "core/decision_core.h"
#include "link/depth_tcp.h"

// link 內部用，不是公開介面：從 TCP 收到的位元組切出深度幀（dev_board_spec.md §4 接收端）
namespace dev_board::link::depth {

class Reader {
public:
    // expected 是設定檔的 camera.depth：尺寸不同的幀當成資料錯亂（M2 03 的決定）
    explicit Reader(const Intrinsics& expected);

    struct Read {
        std::optional<DepthFrame> newest;  // 這次切出的最後一幀；一幀都沒切完是空的
        int frames = 0;                    // 這次切出幾幀，含被丟掉的舊幀
        // 資料錯亂時是錯的那個表頭：這條連線之後的位元組都不收，要斷線重連
        std::optional<DepthHeader> corrupt;
    };

    Read feed(const std::uint8_t* data, std::size_t size);
    // 斷線或重連成功：丟掉切到一半的資料，從下一個表頭開始切
    void reset();

private:
    bool expected(const DepthHeader& header) const;

    int width_;
    int height_;
    std::vector<std::uint8_t> buffer_;  // 還沒切完的位元組，從一個表頭的開頭算起
};

}  // namespace dev_board::link::depth
