#include "link/recording.h"

#include <array>
#include <chrono>
#include <cstring>
#include <istream>
#include <ostream>
#include <string>

#include "link/little_endian.h"

namespace dev_board::link {

namespace {

constexpr std::array<char, 4> kMagic = {'D', 'B', 'R', 'C'};
// 檔案格式的版本，格式改了要加 1（recording.h）
constexpr std::uint16_t kFormatVersion = 2;
// 檔頭：magic、版本 u16、session_id u32、camera.depth 的寬 u16、高 u16
constexpr std::size_t kHeaderBytes = 4 + 2 + 4 + 2 + 2;
// 檔頭各欄位的位置
constexpr std::size_t kVersionOffset = 4;
constexpr std::size_t kSessionIdOffset = 6;
constexpr std::size_t kDepthWidthOffset = 10;
constexpr std::size_t kDepthHeightOffset = 12;
// 每個輸入的固定部分：種類 u8、現在 i64、資料長度 u32
constexpr std::size_t kInputHeaderBytes = 1 + 8 + 4;

// 種類和檔案裡的代碼的對應，只寫這一份（CODING_STANDARDS G-3）。代碼不能改，改了舊的錄檔就讀不了
std::uint8_t to_code(InputKind kind) {
    switch (kind) {
        case InputKind::tcp_bytes: return 1;
        case InputKind::mavlink: return 2;
        case InputKind::server_datagram: return 3;
        case InputKind::tick: return 4;
        case InputKind::tcp_disconnected: return 5;
        case InputKind::tcp_connected: return 6;
    }
    return 0;
}

std::optional<InputKind> from_code(std::uint8_t code) {
    for (const InputKind kind : {InputKind::tcp_bytes, InputKind::mavlink, InputKind::server_datagram, InputKind::tick,
                                 InputKind::tcp_disconnected, InputKind::tcp_connected}) {
        if (to_code(kind) == code) {
            return kind;
        }
    }
    return std::nullopt;
}

// 讀滿 size 個 bytes；檔案不夠長回 false
bool read_exact(std::istream& in, std::uint8_t* out, std::size_t size) {
    in.read(reinterpret_cast<char*>(out), static_cast<std::streamsize>(size));
    return static_cast<std::size_t>(in.gcount()) == size;
}

}  // namespace

RecordingWriter::RecordingWriter(std::ostream& out, std::uint32_t session_id, int depth_width, int depth_height)
    : out_(out) {
    std::vector<std::uint8_t> header(kMagic.begin(), kMagic.end());
    little_endian::put(header, kFormatVersion, 2);
    little_endian::put(header, session_id, 4);
    little_endian::put(header, static_cast<std::uint64_t>(depth_width), 2);
    little_endian::put(header, static_cast<std::uint64_t>(depth_height), 2);
    out_.write(reinterpret_cast<const char*>(header.data()), static_cast<std::streamsize>(header.size()));
    if (!out_) {
        throw RecordingError("cannot write the recording header");
    }
}

void RecordingWriter::write(InputKind kind, Now now, const std::uint8_t* data, std::size_t size) {
    // 固定部分和資料分兩次寫，不用把大的資料複製到一個暫存的 vector
    std::vector<std::uint8_t> header{to_code(kind)};
    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count();
    little_endian::put(header, static_cast<std::uint64_t>(ns), 8);
    little_endian::put(header, size, 4);
    out_.write(reinterpret_cast<const char*>(header.data()), static_cast<std::streamsize>(header.size()));
    if (size > 0) {
        out_.write(reinterpret_cast<const char*>(data), static_cast<std::streamsize>(size));
    }
    if (kind == InputKind::tick) {
        out_.flush();
    }
    if (!out_) {
        throw RecordingError("cannot write the recording");
    }
}

RecordingReader::RecordingReader(std::istream& in) : in_(in) {
    // 先讀到版本為止：舊版（版本 1）的檔頭比較短，沒有後面的欄位，不能因為讀不滿就說不是錄檔
    std::array<std::uint8_t, kHeaderBytes> header{};
    if (!read_exact(in_, header.data(), kVersionOffset + 2) ||
        std::memcmp(header.data(), kMagic.data(), kMagic.size()) != 0) {
        throw RecordingError("not a recording (bad header)");
    }
    const auto version = static_cast<std::uint16_t>(little_endian::get(header.data() + kVersionOffset, 2));
    if (version != kFormatVersion) {
        throw RecordingError("recording format version " + std::to_string(version) + ", this program reads version " +
                             std::to_string(kFormatVersion));
    }
    if (!read_exact(in_, header.data() + kVersionOffset + 2, kHeaderBytes - (kVersionOffset + 2))) {
        throw RecordingError("not a recording (bad header)");
    }
    session_id_ = static_cast<std::uint32_t>(little_endian::get(header.data() + kSessionIdOffset, 4));
    depth_width_ = static_cast<int>(little_endian::get(header.data() + kDepthWidthOffset, 2));
    depth_height_ = static_cast<int>(little_endian::get(header.data() + kDepthHeightOffset, 2));
}

void RecordingReader::require_depth_size(int width, int height) const {
    if (width != depth_width_ || height != depth_height_) {
        throw RecordingError("recording was made with camera.depth " + std::to_string(depth_width_) + "x" +
                             std::to_string(depth_height_) + ", the config has " + std::to_string(width) + "x" +
                             std::to_string(height) + ": use the config file the recording was made with");
    }
}

std::optional<RecordedInput> RecordingReader::next() {
    std::array<std::uint8_t, kInputHeaderBytes> header{};
    in_.read(reinterpret_cast<char*>(header.data()), static_cast<std::streamsize>(header.size()));
    const auto got = static_cast<std::size_t>(in_.gcount());
    if (got == 0) {
        return std::nullopt;
    }
    if (got < header.size()) {
        truncated_ = true;
        return std::nullopt;
    }
    const std::optional<InputKind> kind = from_code(header[0]);
    if (!kind) {
        throw RecordingError("unknown input kind " + std::to_string(header[0]) + " in the recording");
    }
    const auto ns = static_cast<std::int64_t>(little_endian::get(header.data() + 1, 8));
    const std::uint64_t size = little_endian::get(header.data() + 9, 4);
    if (size > kMaxInputBytes) {
        throw RecordingError("input of " + std::to_string(size) + " bytes in the recording is too long");
    }
    RecordedInput input{*kind, Now{} + std::chrono::nanoseconds(ns), std::vector<std::uint8_t>(size)};
    if (!read_exact(in_, input.bytes.data(), input.bytes.size())) {
        truncated_ = true;
        return std::nullopt;
    }
    return input;
}

}  // namespace dev_board::link
