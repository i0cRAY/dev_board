#include "link/wire.h"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <map>
#include <type_traits>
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
    void boolean(bool value) { u8(value ? 1 : 0); }
    // 整數欄位前面加旗標；沒有值時旗標 0，數值照樣佔位填 0（固定長度）
    void optional_u64(const std::optional<std::uint64_t>& value) {
        u8(value ? kPresent : kAbsent);
        u64(value.value_or(0));
    }
    // i32 照二補數的位元寫
    void optional_i32(const std::optional<std::int32_t>& value) {
        u8(value ? kPresent : kAbsent);
        u32(static_cast<std::uint32_t>(value.value_or(0)));
    }
    void optional_u8(const std::optional<std::uint8_t>& value) {
        u8(value ? kPresent : kAbsent);
        u8(value.value_or(0));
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
    // 0、1 以外的值當成解不出來
    bool boolean() {
        const std::uint8_t value = u8();
        if (value > 1) {
            valid_ = false;
        }
        return value == 1;
    }
    std::optional<std::uint64_t> optional_u64() {
        const bool present = flag();
        const std::uint64_t value = u64();
        return present ? std::optional<std::uint64_t>(value) : std::nullopt;
    }
    std::optional<std::int32_t> optional_i32() {
        const bool present = flag();
        // 二補數的位元轉回 i32：先用 i64 算，不靠實作定義的 u32 → i32 轉換
        const auto value = static_cast<std::int64_t>(u32());
        const std::int64_t signed_value = value > INT32_MAX ? value - (std::int64_t{1} << 32) : value;
        return present ? std::optional<std::int32_t>(static_cast<std::int32_t>(signed_value)) : std::nullopt;
    }
    std::optional<std::uint8_t> optional_u8() {
        const bool present = flag();
        const std::uint8_t value = u8();
        return present ? std::optional<std::uint8_t>(value) : std::nullopt;
    }

private:
    // 「沒有值」的旗標；不認得的旗標當成解不出來
    bool flag() {
        const std::uint8_t value = u8();
        if (value != kAbsent && value != kPresent) {
            valid_ = false;
        }
        return value == kPresent;
    }

    std::uint64_t take(int count) {
        const std::uint64_t value = little_endian::get(bytes_.data() + at_, count);
        at_ += static_cast<std::size_t>(count);
        return value;
    }

    const Datagram& bytes_;
    std::size_t at_ = 0;
    bool valid_ = true;
};

// enum ↔ 線上代碼只寫在下面這幾個 switch（CODING_STANDARDS G-3），編碼、解碼都查它們。
// 代碼照 enum 的宣告順序從 0 排（暫定編碼：CheckReason 是 §7 平手的順序，SuggestReason 是 §9.2 的順序）。
// switch 不寫 default，enum 加了成員時 -Wswitch 會指出這裡要改（G-5）。不是 enum 成員的值（從整數硬轉過來的）回空的
constexpr std::optional<std::uint8_t> code(DataState state) {
    switch (state) {
        case DataState::ok: return 0;
        case DataState::no_depth: return 1;
        case DataState::no_px4: return 2;
    }
    return std::nullopt;
}

constexpr std::optional<std::uint8_t> code(CheckReason reason) {
    switch (reason) {
        case CheckReason::hole: return 0;
        case CheckReason::rough: return 1;
        case CheckReason::slope: return 2;
        case CheckReason::invalid_depth: return 3;
        case CheckReason::too_low: return 4;
        case CheckReason::too_high: return 5;
        case CheckReason::tilted: return 6;
        case CheckReason::moving: return 7;
        case CheckReason::no_depth: return 8;
        case CheckReason::no_px4: return 9;
    }
    return std::nullopt;
}

constexpr std::optional<std::uint8_t> code(SuggestReason reason) {
    switch (reason) {
        case SuggestReason::no_depth: return 0;
        case SuggestReason::no_px4: return 1;
        case SuggestReason::tilted: return 2;
        case SuggestReason::too_low: return 3;
        case SuggestReason::too_high: return 4;
        case SuggestReason::invalid_depth: return 5;
        case SuggestReason::terrain: return 6;
        case SuggestReason::excluded: return 7;
    }
    return std::nullopt;
}

constexpr std::optional<std::uint8_t> code(AckType type) {
    switch (type) {
        case AckType::suggest_request: return 0;
        case AckType::check_request: return 1;
        case AckType::drop_suggestion: return 2;
        case AckType::drop_check: return 3;
    }
    return std::nullopt;
}

// from_code() 把代碼直接轉成 enum 的值，counts 的陣列也用代碼當索引，所以代碼要等於宣告值、從 0 連續排到底。
// server 組定的代碼跟宣告順序不同時，這裡會在編譯時報錯，from_code() 和 counts 要改成另外查。
// 每個能放進 u8 的值都看一次，不用另外列成員：是成員的（code() 有值）代碼要等於它的值
template <typename Enum>
constexpr bool codes_match_declaration() {
    for (int value = 0; value <= UINT8_MAX; ++value) {
        const std::optional<std::uint8_t> wire_code = code(static_cast<Enum>(value));
        if (wire_code && *wire_code != value) {
            return false;
        }
    }
    return true;
}
static_assert(codes_match_declaration<DataState>(), "from_code() 假設線上代碼等於 DataState 的宣告值");
static_assert(codes_match_declaration<CheckReason>(), "from_code() 假設線上代碼等於 CheckReason 的宣告值");
static_assert(codes_match_declaration<SuggestReason>(), "from_code() 假設線上代碼等於 SuggestReason 的宣告值");
static_assert(codes_match_declaration<AckType>(), "from_code() 假設線上代碼等於 AckType 的宣告值");

// enum 有幾個成員：代碼從 0 連續排，數到第一個不是成員的值為止
template <typename Enum>
constexpr std::size_t member_count() {
    std::size_t count = 0;
    while (count <= UINT8_MAX && code(static_cast<Enum>(count))) {
        ++count;
    }
    return count;
}

// 不認得的代碼回空的：先擋掉再當成 enum 用。代碼就是宣告順序，所以先轉成 enum 的值，
// 再用 code() 確認它是成員、而且代碼對得上（enum class 的底層型別是 int，0～255 都能轉）
template <typename Enum>
std::optional<Enum> from_code(std::uint8_t wire_code) {
    const auto candidate = static_cast<Enum>(wire_code);
    if (code(candidate) != wire_code) {
        return std::nullopt;
    }
    return candidate;
}

// 旗標＋代碼；旗標說有值但代碼不認得時 valid 變成 false
template <typename Enum>
std::optional<Enum> read_optional_code(Reader& reader, bool& valid) {
    const std::optional<std::uint8_t> wire_code = reader.optional_u8();
    if (!wire_code) {
        return std::nullopt;
    }
    const std::optional<Enum> value = from_code<Enum>(*wire_code);
    valid = valid && value.has_value();
    return value;
}

template <typename Enum>
std::optional<std::uint8_t> optional_code(const std::optional<Enum>& value) {
    return value ? code(*value) : std::nullopt;
}

// counts 是固定陣列，每個原因一格（索引是代碼），沒出現填 0（暫定編碼）
template <typename Reason>
constexpr std::size_t counts_bytes() {
    return member_count<Reason>() * 4;
}

template <typename Reason>
void write_counts(Writer& writer, const std::map<Reason, int>& counts) {
    for (std::size_t wire_code = 0; wire_code < member_count<Reason>(); ++wire_code) {
        const auto found = counts.find(static_cast<Reason>(wire_code));
        // 核心的數量不會是負的
        writer.u32(found == counts.end() ? 0 : static_cast<std::uint32_t>(found->second));
    }
}

// 讀回每一格；listed 決定 0 的那一格要不要列出來
template <typename Reason>
std::map<Reason, int> read_counts(Reader& reader, bool (*listed)(Reason)) {
    std::map<Reason, int> counts;
    for (std::size_t wire_code = 0; wire_code < member_count<Reason>(); ++wire_code) {
        const auto reason = static_cast<Reason>(wire_code);
        // 一格最多是 u32 的上限，超過 int 的當成 int 的上限（一個請求的位置數、幀數不會這麼多）
        const std::uint32_t count = reader.u32();
        const int value = count > static_cast<std::uint32_t>(INT32_MAX) ? INT32_MAX : static_cast<int>(count);
        if (value != 0 || listed(reason)) {
            counts[reason] = value;
        }
    }
    return counts;
}

// 每種 payload 的訊息種類、長度和讀寫：編碼、解碼都查這張表，種類和 payload 的對應只寫一次（M2 04 review S6）。
// read 在呼叫前已確認長度；解不出來回空的
template <typename Payload>
struct Format;

template <>
struct Format<Height> {
    static constexpr MessageType kType = MessageType::height;
    // 外層＋agl f32
    static constexpr std::size_t kBytes = kEnvelopeBytes + 4;
    static void write(Writer& writer, const Height& height) { writer.optional_f32(height.agl); }
    static std::optional<Height> read(Reader& reader) { return Height{reader.optional_f32()}; }
};

template <>
struct Format<Heartbeat> {
    static constexpr MessageType kType = MessageType::heartbeat;
    // 外層＋state u8、fps u16
    static constexpr std::size_t kBytes = kEnvelopeBytes + 1 + 2;
    static void write(Writer& writer, const Heartbeat& heartbeat) {
        writer.u8(*code(heartbeat.state));  // DataState 的成員一定有代碼
        writer.u16(heartbeat.fps);
    }
    static std::optional<Heartbeat> read(Reader& reader) {
        const std::optional<DataState> state = from_code<DataState>(reader.u8());
        const std::uint16_t fps = reader.u16();
        if (!state) {
            return std::nullopt;
        }
        return Heartbeat{*state, fps};
    }
};

template <>
struct Format<SuggestRequest> {
    static constexpr MessageType kType = MessageType::suggest_request;
    // 外層＋request_id u32、exclude_last u8
    static constexpr std::size_t kBytes = kEnvelopeBytes + 4 + 1;
    static void write(Writer& writer, const SuggestRequest& request) {
        writer.u32(request.request_id);
        writer.boolean(request.exclude_last);
    }
    static std::optional<SuggestRequest> read(Reader& reader) {
        SuggestRequest request;
        request.request_id = reader.u32();
        request.exclude_last = reader.boolean();
        return request;
    }
};

template <>
struct Format<CheckRequest> {
    static constexpr MessageType kType = MessageType::check_request;
    // 外層＋request_id u32
    static constexpr std::size_t kBytes = kEnvelopeBytes + 4;
    static void write(Writer& writer, const CheckRequest& request) { writer.u32(request.request_id); }
    static std::optional<CheckRequest> read(Reader& reader) { return CheckRequest{reader.u32()}; }
};

template <>
struct Format<Ack> {
    static constexpr MessageType kType = MessageType::ack;
    // 外層＋ack_type u8、request_id u32
    static constexpr std::size_t kBytes = kEnvelopeBytes + 1 + 4;
    static void write(Writer& writer, const Ack& ack) {
        writer.u8(*code(ack.ack_type));  // AckType 的成員一定有代碼
        writer.u32(ack.request_id);
    }
    static std::optional<Ack> read(Reader& reader) {
        const std::optional<AckType> type = from_code<AckType>(reader.u8());
        const std::uint32_t request_id = reader.u32();
        if (!type) {
            return std::nullopt;
        }
        return Ack{*type, request_id};
    }
};

// §9.2 counts 的慣例：drop_suggestion 找不到時固定列這四個原因（§8.6 第 4 項），0 也列；其他的沒出現就不列
constexpr bool listed_when_zero(SuggestReason reason) {
    return reason == SuggestReason::too_high || reason == SuggestReason::invalid_depth ||
           reason == SuggestReason::terrain || reason == SuggestReason::excluded;
}

template <>
struct Format<DropSuggestion> {
    static constexpr MessageType kType = MessageType::drop_suggestion;
    // 外層＋request_id u32、request_session_id u32、frame_timestamp（旗標＋u64）、ok u8、
    // pixel_u、pixel_v（旗標＋i32）、forward_m、right_m、north_m、east_m、down_m、depth_m、height_diff_m（f32）、
    // reason（旗標＋u8）、counts（每個原因一格 u32）
    static constexpr std::size_t kBytes =
        kEnvelopeBytes + 4 + 4 + 9 + 1 + 5 + 5 + 7 * 4 + 2 + counts_bytes<SuggestReason>();

    // ok=false 時位置欄位照送：浮點數填 NaN、pixel 的旗標設成沒有值（暫定編碼）
    static void write(Writer& writer, const DropSuggestion& suggestion) {
        writer.u32(suggestion.request_id);
        writer.u32(suggestion.request_session_id);
        writer.optional_u64(suggestion.frame_timestamp);
        writer.boolean(suggestion.ok);
        const std::optional<DropPoint>& point = suggestion.point;
        writer.optional_i32(point ? std::optional<std::int32_t>(point->pixel_u) : std::nullopt);
        writer.optional_i32(point ? std::optional<std::int32_t>(point->pixel_v) : std::nullopt);
        for (const double DropPoint::*metres : kPointMetres) {
            writer.optional_f32(point ? std::optional<double>((*point).*metres) : std::nullopt);
        }
        writer.optional_f32(point ? point->height_diff_m : std::nullopt);
        writer.optional_u8(optional_code(suggestion.reason));
        write_counts(writer, suggestion.counts);
    }

    static std::optional<DropSuggestion> read(Reader& reader) {
        DropSuggestion suggestion{};
        suggestion.request_id = reader.u32();
        suggestion.request_session_id = reader.u32();
        suggestion.frame_timestamp = reader.optional_u64();
        suggestion.ok = reader.boolean();
        DropPoint point{};
        const std::optional<std::int32_t> pixel_u = reader.optional_i32();
        const std::optional<std::int32_t> pixel_v = reader.optional_i32();
        for (double DropPoint::*metres : kPointMetres) {
            point.*metres = reader.f32();
        }
        point.height_diff_m = reader.optional_f32();
        bool valid = true;
        suggestion.reason = read_optional_code<SuggestReason>(reader, valid);
        std::map<SuggestReason, int> counts = read_counts<SuggestReason>(reader, listed_when_zero);
        if (!valid) {
            return std::nullopt;
        }
        // §9.2：找到時才有位置欄位、找不到時才有 counts
        if (suggestion.ok) {
            if (!pixel_u || !pixel_v) {
                return std::nullopt;
            }
            point.pixel_u = *pixel_u;
            point.pixel_v = *pixel_v;
            suggestion.point = point;
        } else {
            suggestion.counts = std::move(counts);
        }
        return suggestion;
    }

private:
    // 一定有值的公尺欄位，照線上的順序（height_diff_m 可能沒有值，另外寫）
    static constexpr double DropPoint::*kPointMetres[] = {&DropPoint::forward_m, &DropPoint::right_m,
                                                          &DropPoint::north_m,   &DropPoint::east_m,
                                                          &DropPoint::down_m,    &DropPoint::depth_m};
};

// §9.2 counts 的慣例：drop_check 只列出現過的原因（解碼端看 0 判斷，M2 spec「暫定編碼」）
constexpr bool listed_when_zero(CheckReason) { return false; }

template <>
struct Format<DropCheck> {
    static constexpr MessageType kType = MessageType::drop_check;
    // 外層＋request_id u32、request_session_id u32、frame_timestamp（旗標＋u64）、ok u8、reason（旗標＋u8）、
    // counts（每個原因一格 u32）
    static constexpr std::size_t kBytes = kEnvelopeBytes + 4 + 4 + 9 + 1 + 2 + counts_bytes<CheckReason>();

    static void write(Writer& writer, const DropCheck& check) {
        writer.u32(check.request_id);
        writer.u32(check.request_session_id);
        writer.optional_u64(check.frame_timestamp);
        writer.boolean(check.ok);
        writer.optional_u8(optional_code(check.reason));
        write_counts(writer, check.counts);
    }

    static std::optional<DropCheck> read(Reader& reader) {
        DropCheck check{};
        check.request_id = reader.u32();
        check.request_session_id = reader.u32();
        check.frame_timestamp = reader.optional_u64();
        check.ok = reader.boolean();
        bool valid = true;
        check.reason = read_optional_code<CheckReason>(reader, valid);
        check.counts = read_counts<CheckReason>(reader, listed_when_zero);
        if (!valid) {
            return std::nullopt;
        }
        return check;
    }
};

void write_envelope(Writer& writer, MessageType type, const Envelope& envelope) {
    writer.u8(static_cast<std::uint8_t>(type));
    writer.u32(envelope.session_id);
    writer.u32(envelope.seq);
    writer.optional_u64(envelope.timestamp_ms);
}

// 一則訊息照它 payload 的格式寫成固定長度的 datagram
template <typename Message>
Datagram encode_message(const Message& message) {
    return std::visit(
        [&message](const auto& payload) {
            using Payload = std::decay_t<decltype(payload)>;
            Writer writer(Format<Payload>::kBytes);
            write_envelope(writer, Format<Payload>::kType, message.envelope);
            Format<Payload>::write(writer, payload);
            return writer.take();
        },
        message.payload);
}

// 種類是 Payload 的話照它的格式讀進 payload。種類不是它時回 false，讓下一種試
template <typename Payload, typename Variant>
bool read_if(const Datagram& datagram, Reader& reader, std::optional<Variant>& payload) {
    if (datagram[0] != static_cast<std::uint8_t>(Format<Payload>::kType)) {
        return false;
    }
    if (datagram.size() == Format<Payload>::kBytes) {
        if (std::optional<Payload> read = Format<Payload>::read(reader)) {
            payload = std::move(*read);
        }
    }
    return true;
}

// Variant 的每一種 payload 都試一次（一個方向會收到的種類）
template <typename Variant>
struct PayloadReader;

template <typename... Payloads>
struct PayloadReader<std::variant<Payloads...>> {
    static std::optional<std::variant<Payloads...>> read(const Datagram& datagram, Reader& reader) {
        std::optional<std::variant<Payloads...>> payload;
        (read_if<Payloads>(datagram, reader, payload) || ...);
        return payload;
    }
};

// 解不出來（太短、長度不對、不認得的訊息種類或代碼）回空的
template <typename Message>
std::optional<Message> decode_message(const Datagram& datagram) {
    if (datagram.size() < kEnvelopeBytes) {
        return std::nullopt;
    }
    Reader reader(datagram);
    reader.u8();
    Message message{};
    message.envelope.session_id = reader.u32();
    message.envelope.seq = reader.u32();
    message.envelope.timestamp_ms = reader.optional_u64();
    std::optional<typename Message::Payload> payload =
        PayloadReader<typename Message::Payload>::read(datagram, reader);
    if (!reader.valid() || !payload) {
        return std::nullopt;
    }
    message.payload = std::move(*payload);
    return message;
}

}  // namespace

Datagram encode(const BoardMessage& message) { return encode_message(message); }

Datagram encode(const ServerMessage& message) { return encode_message(message); }

std::optional<BoardMessage> decode_board_message(const Datagram& datagram) {
    return decode_message<BoardMessage>(datagram);
}

std::optional<ServerMessage> decode_server_message(const Datagram& datagram) {
    return decode_message<ServerMessage>(datagram);
}

}  // namespace dev_board::link::wire
