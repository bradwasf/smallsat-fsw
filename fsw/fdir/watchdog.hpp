#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "fsw/core/event_log.hpp"
#include "fsw/hal/devices.hpp"
#include "fsw/sched/cyclic_executive.hpp"

namespace fsw {

class SoftwareWatchdog final : public FrameObserver {
public:
    SoftwareWatchdog(EventLog& events, hal::WatchdogTimer& timer) : events_(events), timer_(timer) {}

    void watch(std::uint8_t rate_group, std::uint32_t max_silence_us, std::uint64_t now_us);

    void on_rate_group_complete(std::uint8_t rate_group, std::uint64_t now_us) override;
    void on_frame_complete(std::uint64_t now_us) override;

    [[nodiscard]] std::uint32_t pets() const { return pets_; }
    [[nodiscard]] std::uint32_t starved_frames() const { return starved_frames_; }

private:
    struct Group {
        bool watched{false};
        std::uint32_t max_silence_us{0};
        std::uint64_t last_checkin_us{0};
    };

    EventLog& events_;
    hal::WatchdogTimer& timer_;
    std::array<Group, CyclicExecutive::kMaxRateGroups> groups_{};
    std::uint32_t pets_{0};
    std::uint32_t starved_frames_{0};
};

}
