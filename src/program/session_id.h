#pragma once

#include <cstdint>
#include <random>

// 各支程式共用：§9.1 的 session_id。只用在有 main 的程式，函式庫不用（CODING_STANDARDS A-1）
namespace dev_board::program {

// §9.1：程式每次啟動時隨機產生（32-bit），執行期間不變
inline std::uint32_t random_session_id() {
    std::random_device device;
    return std::uniform_int_distribution<std::uint32_t>{}(device);
}

}  // namespace dev_board::program
