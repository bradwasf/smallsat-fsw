#pragma once

#include <cstdint>

namespace fsw {

inline constexpr std::uint64_t kMicrosPerSecond = 1'000'000U;

inline constexpr std::uint64_t kNanosPerMicro = 1000U;

class Clock {
public:
    [[nodiscard]] virtual std::uint64_t now_ns() const = 0;
    [[nodiscard]] std::uint64_t now_us() const { return now_ns() / kNanosPerMicro; }

protected:
    Clock() = default;
    ~Clock() = default;
    Clock(const Clock&) = default;
    Clock& operator=(const Clock&) = default;
};

class SimClock final : public Clock {
public:
    [[nodiscard]] std::uint64_t now_ns() const override { return now_us_ * kNanosPerMicro; }
    void set_us(std::uint64_t now_us) { now_us_ = now_us; }
    void advance_us(std::uint64_t delta_us) { now_us_ += delta_us; }

private:
    std::uint64_t now_us_{0};
};

}
