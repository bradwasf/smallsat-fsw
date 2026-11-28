#include "fsw/mode/mode_manager.hpp"

#include "fsw/dict/events.hpp"

namespace fsw {

ModeResult ModeManager::request(dict::Mode target, dict::ModeChangeReason reason, const ModeContext& context) {
    if (target == mode_) {
        return ModeResult::kAlreadyInMode;
    }
    const auto trigger = static_cast<std::uint8_t>((1U << static_cast<std::uint8_t>(reason)) &
                                                   static_cast<std::uint8_t>(~kTriggerAutonomous));
    ModeResult result = ModeResult::kNoTransition;
    for (const ModeTransition& row : kModeTransitions) {
        if (row.from != mode_ || row.to != target || (row.triggers & trigger) == 0) {
            continue;
        }
        if (row.guard(context)) {
            change_to(target, reason);
            return ModeResult::kChanged;
        }
        result = ModeResult::kGuardFailed;
    }
    dict::event::mode_rejected(events_, static_cast<std::uint32_t>(mode_), static_cast<std::uint32_t>(target),
                               static_cast<std::uint32_t>(reason));
    return result;
}

ModeResult ModeManager::run_autonomous(const ModeContext& context) {
    for (const ModeTransition& row : kModeTransitions) {
        if (row.from == mode_ && (row.triggers & kTriggerAutonomous) != 0 && row.guard(context)) {
            change_to(row.to, dict::ModeChangeReason::kAutonomous);
            return ModeResult::kChanged;
        }
    }
    return ModeResult::kNoTransition;
}

void ModeManager::change_to(dict::Mode target, dict::ModeChangeReason reason) {
    actions_.on_mode_exit(mode_);
    previous_ = mode_;
    mode_ = target;
    entered_us_ = clock_.now_us();
    ++transition_count_;
    dict::event::mode_change(events_, static_cast<std::uint32_t>(previous_), static_cast<std::uint32_t>(target),
                             static_cast<std::uint32_t>(reason));
    actions_.on_mode_entry(target);
}

}
