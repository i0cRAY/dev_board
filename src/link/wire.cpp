#include "link/wire.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <variant>

// M2 spec「暫定編碼」：little-endian；開頭一個 u8 訊息種類，接著 §9.1 的外層欄位；每種訊息固定長度。
// 暫定版只在開發板自己的程式之間用，不提給 server 組（M2 spec Q1）

namespace dev_board::link::wire {

namespace {

// 訊息種類，依 §9.2 表格的順序從 1 排。暫定，等 server 組（§13）
enum class MessageType : std::uint8_t {
    suggest_request = 1,
    check_request = 2,
    ack = 3,
    height = 4,
    drop_suggestion = 5,
    drop_check = 6,
    heartbeat = 7,
};

// DataState ↔ 線上代碼只寫在這裡（CODING_STANDARDS G-3），編碼、解碼都查它：
// 代碼 = 在陣列裡的索引 = decision_core.h 的宣告順序（暫定編碼）
constexpr std::array<DataState, 3> kDataStateCodes{DataState::ok, DataState::no_depth, DataState::no_px4};

// type u8、session_id u32、seq u32、timestamp（旗標 u8＋u64）
constexpr std::size_t kEnvelopeBytes = 1 + 4 + 4 + 1 + 8;
// 外層＋state u8、fps u16
constexpr std::size_t kHeartbeatBytes = kEnvelopeBytes + 1 + 2;

// 整數欄位「沒有值」的旗標（暫定編碼）
constexpr std::uint8_t kAbsent = 0;
constexpr std::uint8_t kPresent = 1;

class Writer {
public:
    explicit Writer(std::size_t size) { bytes_.reserve(size); }

    void u8(std::uint8_t value) { bytes_.push_back(value); }
    void u16(std::uint16_t value) { little_endian(value, 2); }
    void u32(std::uint32_t value) { little_endian(value, 4); }
    void u64(std::uint64_t value) { little_endian(value, 8); }
    // 整數欄位前面加旗標；沒有值時旗標 0，數值照樣佔位填 0（固定長度）
    void optional_u64(const std::optional<std::uint64_t>& value) {
        u8(value ? kPresent : kAbsent);
        u64(value.value_or(0));
    }

    Datagram take() { return std::move(bytes_); }

private:
    void little_endian(std::uint64_t value, int count) {
        for (int i = 0; i < count; ++i) {
            bytes_.push_back(static_cast<std::uint8_t>(value >> (8 * i)));
        }
    }

    Datagram bytes_;
};

// 呼叫前已確認長度夠。讀到不認得的旗標時 valid() 變成 false
class Reader {
public:
    explicit Reader(const Datagram& bytes) : bytes_(bytes) {}

    bool valid() const { return valid_; }

    std::uint8_t u8() { return bytes_[at_++]; }
    std::uint16_t u16() { return static_cast<std::uint16_t>(little_endian(2)); }
    std::uint32_t u32() { return static_cast<std::uint32_t>(little_endian(4)); }
    std::uint64_t u64() { return little_endian(8); }
    std::optional<std::uint64_t> optional_u64() {
        const std::uint8_t flag = u8();
        const std::uint64_t value = u64();
        if (flag != kAbsent && flag != kPresent) {
            valid_ = false;
        }
        if (flag != kPresent) {
            return std::nullopt;
        }
        return value;
    }

private:
    std::uint64_t little_endian(int count) {
        std::uint64_t value = 0;
        for (int i = 0; i < count; ++i) {
            value |= static_cast<std::uint64_t>(bytes_[at_++]) << (8 * i);
        }
        return value;
    }

    const Datagram& bytes_;
    std::size_t at_ = 0;
    bool valid_ = true;
};

std::uint8_t code(DataState state) {
    std::uint8_t index = 0;
    while (kDataStateCodes[index] != state) {
        ++index;
    }
    return index;
}

// 不認得的代碼回空的：先擋掉再轉成 enum
std::optional<DataState> data_state(std::uint8_t code) {
    if (code >= kDataStateCodes.size()) {
        return std::nullopt;
    }
    return kDataStateCodes[code];
}

void write_envelope(Writer& writer, MessageType type, const Envelope& envelope) {
    writer.u8(static_cast<std::uint8_t>(type));
    writer.u32(envelope.session_id);
    writer.u32(envelope.seq);
    writer.optional_u64(envelope.timestamp_ms);
}

}  // namespace

Datagram encode(const BoardMessage& message) {
    const auto& heartbeat = std::get<Heartbeat>(message.payload);
    Writer writer(kHeartbeatBytes);
    write_envelope(writer, MessageType::heartbeat, message.envelope);
    writer.u8(code(heartbeat.state));
    writer.u16(heartbeat.fps);
    return writer.take();
}

std::optional<BoardMessage> decode_board_message(const Datagram& datagram) {
    if (datagram.empty() || datagram[0] != static_cast<std::uint8_t>(MessageType::heartbeat) ||
        datagram.size() != kHeartbeatBytes) {
        return std::nullopt;
    }
    Reader reader(datagram);
    reader.u8();
    BoardMessage message{};
    message.envelope.session_id = reader.u32();
    message.envelope.seq = reader.u32();
    message.envelope.timestamp_ms = reader.optional_u64();
    const std::optional<DataState> state = data_state(reader.u8());
    const std::uint16_t fps = reader.u16();
    if (!reader.valid() || !state) {
        return std::nullopt;
    }
    message.payload = Heartbeat{*state, fps};
    return message;
}

}  // namespace dev_board::link::wire
