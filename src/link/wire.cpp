#include "link/wire.h"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <utility>
#include <variant>

#include "link/little_endian.h"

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

// type u8、session_id u32、seq u32、timestamp（旗標 u8＋u64）
constexpr std::size_t kEnvelopeBytes = 1 + 4 + 4 + 1 + 8;
// 外層＋agl f32
constexpr std::size_t kHeightBytes = kEnvelopeBytes + 4;
// 外層＋state u8、fps u16
constexpr std::size_t kHeartbeatBytes = kEnvelopeBytes + 1 + 2;

// 整數欄位「沒有值」的旗標（暫定編碼）
constexpr std::uint8_t kAbsent = 0;
constexpr std::uint8_t kPresent = 1;

class Writer {
public:
    explicit Writer(std::size_t size) { bytes_.reserve(size); }

    void u8(std::uint8_t value) { bytes_.push_back(value); }
    void u16(std::uint16_t value) { little_endian::put(bytes_, value, 2); }
    void u32(std::uint32_t value) { little_endian::put(bytes_, value, 4); }
    void u64(std::uint64_t value) { little_endian::put(bytes_, value, 8); }
    // IEEE 754 單精度的位元照 u32 寫
    void f32(float value) {
        std::uint32_t bits = 0;
        std::memcpy(&bits, &value, sizeof(bits));
        u32(bits);
    }
    // 浮點數欄位「沒有值」填 NaN（暫定編碼）
    void optional_f32(const std::optional<double>& value) {
        f32(value ? static_cast<float>(*value) : std::numeric_limits<float>::quiet_NaN());
    }
    // 整數欄位前面加旗標；沒有值時旗標 0，數值照樣佔位填 0（固定長度）
    void optional_u64(const std::optional<std::uint64_t>& value) {
        u8(value ? kPresent : kAbsent);
        u64(value.value_or(0));
    }

    Datagram take() { return std::move(bytes_); }

private:
    Datagram bytes_;
};

// 呼叫前已確認長度夠。讀到不認得的旗標時 valid() 變成 false
class Reader {
public:
    explicit Reader(const Datagram& bytes) : bytes_(bytes) {}

    bool valid() const { return valid_; }

    std::uint8_t u8() { return bytes_[at_++]; }
    std::uint16_t u16() { return static_cast<std::uint16_t>(take(2)); }
    std::uint32_t u32() { return static_cast<std::uint32_t>(take(4)); }
    std::uint64_t u64() { return take(8); }
    float f32() {
        const std::uint32_t bits = u32();
        float value = 0;
        std::memcpy(&value, &bits, sizeof(value));
        return value;
    }
    std::optional<double> optional_f32() {
        const float value = f32();
        if (std::isnan(value)) {
            return std::nullopt;
        }
        return value;
    }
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
    std::uint64_t take(int count) {
        const std::uint64_t value = little_endian::get(bytes_.data() + at_, count);
        at_ += static_cast<std::size_t>(count);
        return value;
    }

    const Datagram& bytes_;
    std::size_t at_ = 0;
    bool valid_ = true;
};

// DataState ↔ 線上代碼只寫在這個 switch（CODING_STANDARDS G-3），編碼、解碼都查它。
// 代碼照 decision_core.h 的宣告順序從 0 排（暫定編碼）。switch 不寫 default，enum 加了成員時
// -Wswitch 會指出這裡要改（G-5）。不是 enum 成員的值（從整數硬轉過來的）回空的
constexpr std::optional<std::uint8_t> code(DataState state) {
    switch (state) {
        case DataState::ok: return 0;
        case DataState::no_depth: return 1;
        case DataState::no_px4: return 2;
    }
    return std::nullopt;
}

// data_state() 把代碼直接轉成 enum 的值，所以代碼要等於宣告值。server 組定的代碼跟宣告順序不同時，
// 這裡會在編譯時報錯，data_state() 要改成另外查
// 每個能放進 u8 的值都看一次，不用另外列成員：是成員的（code() 有值）代碼要等於它的值
constexpr bool codes_match_declaration() {
    for (int value = 0; value <= UINT8_MAX; ++value) {
        const std::optional<std::uint8_t> wire_code = code(static_cast<DataState>(value));
        if (wire_code && *wire_code != value) {
            return false;
        }
    }
    return true;
}
static_assert(codes_match_declaration(), "data_state() 假設線上代碼等於 DataState 的宣告值");

// 不認得的代碼回空的：先擋掉再當成 enum 用。代碼就是宣告順序，所以先轉成 enum 的值，
// 再用 code() 確認它是成員、而且代碼對得上（enum class 的底層型別是 int，0～255 都能轉）
std::optional<DataState> data_state(std::uint8_t wire_code) {
    const auto candidate = static_cast<DataState>(wire_code);
    if (code(candidate) != wire_code) {
        return std::nullopt;
    }
    return candidate;
}

void write_envelope(Writer& writer, MessageType type, const Envelope& envelope) {
    writer.u8(static_cast<std::uint8_t>(type));
    writer.u32(envelope.session_id);
    writer.u32(envelope.seq);
    writer.optional_u64(envelope.timestamp_ms);
}

// 每種 payload 寫成固定長度的一則（暫定編碼）
struct EncodePayload {
    const Envelope& envelope;

    Datagram operator()(const Height& height) const {
        Writer writer(kHeightBytes);
        write_envelope(writer, MessageType::height, envelope);
        writer.optional_f32(height.agl);
        return writer.take();
    }

    Datagram operator()(const Heartbeat& heartbeat) const {
        Writer writer(kHeartbeatBytes);
        write_envelope(writer, MessageType::heartbeat, envelope);
        writer.u8(*code(heartbeat.state));  // DataState 的成員一定有代碼
        writer.u16(heartbeat.fps);
        return writer.take();
    }
};

}  // namespace

Datagram encode(const BoardMessage& message) {
    return std::visit(EncodePayload{message.envelope}, message.payload);
}

namespace {

// 呼叫前已確認長度；解不出來回空的
std::optional<BoardMessage::Payload> read_height(Reader& reader) { return Height{reader.optional_f32()}; }

std::optional<BoardMessage::Payload> read_heartbeat(Reader& reader) {
    const std::optional<DataState> state = data_state(reader.u8());
    const std::uint16_t fps = reader.u16();
    if (!state) {
        return std::nullopt;
    }
    return Heartbeat{*state, fps};
}

// 訊息種類對應的長度和讀法；開發板不送的種類回空的
struct BoardPayloadFormat {
    std::size_t bytes;
    std::optional<BoardMessage::Payload> (*read)(Reader&);
};

std::optional<BoardPayloadFormat> board_payload_format(std::uint8_t type) {
    if (type == static_cast<std::uint8_t>(MessageType::height)) {
        return BoardPayloadFormat{kHeightBytes, read_height};
    }
    if (type == static_cast<std::uint8_t>(MessageType::heartbeat)) {
        return BoardPayloadFormat{kHeartbeatBytes, read_heartbeat};
    }
    return std::nullopt;
}

}  // namespace

std::optional<BoardMessage> decode_board_message(const Datagram& datagram) {
    if (datagram.empty()) {
        return std::nullopt;
    }
    const std::optional<BoardPayloadFormat> format = board_payload_format(datagram[0]);
    if (!format || datagram.size() != format->bytes) {
        return std::nullopt;
    }
    Reader reader(datagram);
    reader.u8();
    BoardMessage message{};
    message.envelope.session_id = reader.u32();
    message.envelope.seq = reader.u32();
    message.envelope.timestamp_ms = reader.optional_u64();
    std::optional<BoardMessage::Payload> payload = format->read(reader);
    if (!reader.valid() || !payload) {
        return std::nullopt;
    }
    message.payload = std::move(*payload);
    return message;
}

}  // namespace dev_board::link::wire
