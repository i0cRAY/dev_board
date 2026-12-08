#pragma once

#include <cstdint>
#include <vector>

// link 內部用，不是公開介面：little-endian 的整數讀寫。§4 的 TCP 表頭和暫定編碼（M2 spec）都是 little-endian，
// 一個欄位一個欄位讀寫，不把位元組直接當成 struct（編譯器補的 padding 會讓大小對不上）
namespace dev_board::link::little_endian {

// value 的低 count 個位元組依序接在 out 後面，低位元組在前
inline void put(std::vector<std::uint8_t>& out, std::uint64_t value, int count) {
    for (int i = 0; i < count; ++i) {
        out.push_back(static_cast<std::uint8_t>(value >> (8 * i)));
    }
}

// 從 bytes 讀 count 個位元組，低位元組在前。呼叫端負責 bytes 至少有 count 個
inline std::uint64_t get(const std::uint8_t* bytes, int count) {
    std::uint64_t value = 0;
    for (int i = 0; i < count; ++i) {
        value |= static_cast<std::uint64_t>(bytes[i]) << (8 * i);
    }
    return value;
}

}  // namespace dev_board::link::little_endian
