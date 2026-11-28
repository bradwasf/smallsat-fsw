#include "fsw/core/event_log.hpp"

namespace fsw {

void EventLog::raise(std::uint16_t id, Severity severity, std::uint32_t a0, std::uint32_t a1, std::uint32_t a2,
                     std::uint32_t a3) {
    ++raised_total_;
    const auto index = static_cast<std::size_t>(severity);
    if (index < kSeverityCount) {
        ++by_severity_[index];
    }
    const EventRecord record{clock_.now_us(), id, severity, {a0, a1, a2, a3}};
    if (!pending_.push(record).ok()) {
        ++dropped_total_;
    }
}

}
