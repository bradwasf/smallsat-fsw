#pragma once

#include <cstdint>

#include "fsw/core/clock.hpp"

namespace fsw::posix {

class SteadyClock final : public Clock {
public:
    SteadyClock();
    [[nodiscard]] std::uint64_t now_ns() const override;

    void sleep_until_us(std::uint64_t deadline_us) const;

private:
    std::uint64_t origin_ns_{0};
};

class PeriodicTimer {
public:
    PeriodicTimer(const SteadyClock& clock, std::uint32_t period_us)
        : clock_(clock), period_us_(period_us), next_deadline_us_(clock.now_us() + period_us) {}

    std::uint32_t wait_next();

private:
    const SteadyClock& clock_;
    std::uint32_t period_us_;
    std::uint64_t next_deadline_us_;
};

}
