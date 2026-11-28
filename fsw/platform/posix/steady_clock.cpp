#include "fsw/platform/posix/steady_clock.hpp"

#include <ctime>

#if defined(__APPLE__)
#include <mach/mach_time.h>
#endif

namespace fsw::posix {

namespace {

constexpr std::uint64_t kNanosPerSecond = 1'000'000'000U;

[[nodiscard]] std::uint64_t monotonic_ns() {
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<std::uint64_t>(ts.tv_sec) * kNanosPerSecond + static_cast<std::uint64_t>(ts.tv_nsec);
}

}

SteadyClock::SteadyClock() : origin_ns_(monotonic_ns()) {}

std::uint64_t SteadyClock::now_ns() const {
    return monotonic_ns() - origin_ns_;
}

void SteadyClock::sleep_until_us(std::uint64_t deadline_us) const {
    const std::uint64_t deadline_ns = origin_ns_ + deadline_us * kNanosPerMicro;
#if defined(__APPLE__)
    const std::uint64_t now_ns = monotonic_ns();
    if (deadline_ns <= now_ns) {
        return;
    }
    mach_timebase_info_data_t timebase{};
    mach_timebase_info(&timebase);
    const std::uint64_t ticks = (deadline_ns - now_ns) * timebase.denom / timebase.numer;
    mach_wait_until(mach_absolute_time() + ticks);
#else
    timespec deadline{};
    deadline.tv_sec = static_cast<time_t>(deadline_ns / kNanosPerSecond);
    deadline.tv_nsec = static_cast<long>(deadline_ns % kNanosPerSecond);
    for (int attempt = 0; attempt < 16; ++attempt) {
        if (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &deadline, nullptr) == 0) {
            break;
        }
    }
#endif
}

std::uint32_t PeriodicTimer::wait_next() {
    clock_.sleep_until_us(next_deadline_us_);
    const std::uint64_t now_us = clock_.now_us();
    std::uint32_t missed = 0;
    if (now_us >= next_deadline_us_ + period_us_) {
        missed = static_cast<std::uint32_t>((now_us - next_deadline_us_) / period_us_);
    }
    next_deadline_us_ += static_cast<std::uint64_t>(missed + 1U) * period_us_;
    return missed;
}

}
