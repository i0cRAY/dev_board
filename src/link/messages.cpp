#include "link/messages.h"

namespace dev_board::link {

// AckType 和 spec 字串的對應只寫在這裡（CODING_STANDARDS G-3）。switch 不寫 default（G-5）；
// 最後的 return 只有不是 enum 成員的值才會走到
std::string_view to_string(AckType type) {
    switch (type) {
        case AckType::suggest_request: return "suggest_request";
        case AckType::check_request: return "check_request";
        case AckType::drop_suggestion: return "drop_suggestion";
        case AckType::drop_check: return "drop_check";
    }
    return "?";
}

}  // namespace dev_board::link
