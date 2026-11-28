#include "fsw/fdir/watchdog.hpp"

#include "fsw/dict/events.hpp"

namespace fsw {

void SoftwareWatchdog::watch(std::uint8_t rate_group, std::uint32_t max_silence_us, std::uint64_t now_us) {
    if (rate_group < groups_.size()) {
        groups_[rate_group] = Group{true, max_silence_us, now_us};
    }
}

void SoftwareWatchdog::on_rate_group_complete(std::uint8_t rate_group, std::uint64_t now_us) {
    if (rate_group < groups_.size()) {
        groups_[rate_group].last_checkin_us = now_us;
    }
}

void SoftwareWatchdog::on_frame_complete(std::uint64_t now_us) {
    for (std::size_t i = 0; i < groups_.size(); ++i) {
        const Group& group = groups_[i];
        if (!group.watched) {
            continue;
        }
        const std::uint64_t silence_us = now_us - group.last_checkin_us;
        if (silence_us > group.max_silence_us) {
            if (starved_frames_ == 0) {
                dict::event::watchdog_starved(events_, static_cast<std::uint32_t>(i),
                                              static_cast<std::uint32_t>(silence_us / 1000U));
            }
            ++starved_frames_;
            return;
        }
    }
    timer_.pet();
    ++pets_;
}

}
