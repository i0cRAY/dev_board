#include "core/decision_core.h"

// enum 和 spec 字串的對應只寫在這裡（CODING_STANDARDS G-3）。switch 不寫 default，
// enum 加了成員時 -Wswitch 會指出這裡要改（G-5）。最後的 return 只是讓編譯器知道每條路都有回傳：
// 只有不是 enum 成員的值（例如從整數硬轉過來的）才會走到

namespace dev_board {

// §7、§9.2 drop_check 的 reason
std::string_view to_string(CheckReason reason) {
    switch (reason) {
        case CheckReason::hole: return "hole";
        case CheckReason::rough: return "rough";
        case CheckReason::slope: return "slope";
        case CheckReason::invalid_depth: return "invalid_depth";
        case CheckReason::too_low: return "too_low";
        case CheckReason::too_high: return "too_high";
        case CheckReason::tilted: return "tilted";
        case CheckReason::moving: return "moving";
        case CheckReason::no_depth: return "no_depth";
        case CheckReason::no_px4: return "no_px4";
    }
    return "?";
}

// §8.6、§9.2 drop_suggestion 的 reason
std::string_view to_string(SuggestReason reason) {
    switch (reason) {
        case SuggestReason::no_depth: return "no_depth";
        case SuggestReason::no_px4: return "no_px4";
        case SuggestReason::tilted: return "tilted";
        case SuggestReason::too_low: return "too_low";
        case SuggestReason::too_high: return "too_high";
        case SuggestReason::invalid_depth: return "invalid_depth";
        case SuggestReason::terrain: return "terrain";
        case SuggestReason::excluded: return "excluded";
    }
    return "?";
}

// §9.2 heartbeat 的 state
std::string_view to_string(DataState state) {
    switch (state) {
        case DataState::ok: return "ok";
        case DataState::no_depth: return "no_depth";
        case DataState::no_px4: return "no_px4";
    }
    return "?";
}

}  // namespace dev_board
