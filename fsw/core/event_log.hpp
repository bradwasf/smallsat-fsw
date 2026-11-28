#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "fsw/core/clock.hpp"
#include "fsw/core/result.hpp"
#include "fsw/core/ring_buffer.hpp"

namespace fsw {

enum class Severity : std::uint8_t { kDebug = 0, kInfo = 1, kWarning = 2, kError = 3, kCritical = 4 };

inline constexpr std::size_t kSeverityCount = 5;
inline constexpr std::size_t kEventArgCount = 4;

struct EventRecord {
    std::uint64_t time_us{0};
    std::uint16_t id{0};
    Severity severity{Severity::kDebug};
    std::array<std::uint32_t, kEventArgCount> args{};
};

class EventLog {
public:
    static constexpr std::size_t kCapacity = 128;

    explicit EventLog(const Clock& clock) : clock_(clock) {}

    void raise(std::uint16_t id, Severity severity, std::uint32_t a0 = 0, std::uint32_t a1 = 0, std::uint32_t a2 = 0,
               std::uint32_t a3 = 0);

    [[nodiscard]] Result<EventRecord> pop() { return pending_.pop(); }
    [[nodiscard]] std::size_t pending() const { return pending_.size(); }

    [[nodiscard]] std::uint32_t raised_total() const { return raised_total_; }
    [[nodiscard]] std::uint32_t dropped_total() const { return dropped_total_; }
    [[nodiscard]] std::uint32_t count(Severity severity) const {
        return by_severity_[static_cast<std::size_t>(severity)];
    }

private:
    const Clock& clock_;
    RingBuffer<EventRecord, kCapacity> pending_{};
    std::array<std::uint32_t, kSeverityCount> by_severity_{};
    std::uint32_t raised_total_{0};
    std::uint32_t dropped_total_{0};
};

}
