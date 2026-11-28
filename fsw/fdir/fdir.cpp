#include "fsw/fdir/fdir.hpp"

#include <cmath>

#include "fsw/dict/events.hpp"

namespace fsw {

namespace {

[[nodiscard]] dict::FdirResponse response_for(dict::FaultId fault) {
    for (const FaultResponseConfig& entry : kResponseTable) {
        if (entry.fault == fault) {
            return entry.response;
        }
    }
    return dict::FdirResponse::kFlagOnly;
}

}

void Fdir::evaluate(std::span<const MonitorSample> samples, bool responses_enabled) {
    for (const MonitorSample& sample : samples) {
        const auto index = static_cast<std::size_t>(sample.id);
        if (index >= kMonitorTable.size()) {
            continue;
        }
        const MonitorConfig& config = kMonitorTable[index];
        MonitorState& state = state_[index];

        if (!sample.enabled) {
            state.count = 0;
            state.primed = false;
            state.tripped = false;
            continue;
        }

        bool failing = false;
        switch (config.kind) {
            case MonitorKind::kUpperLimit:
                failing = !(sample.value <= sample.limit);
                break;
            case MonitorKind::kStale:
                failing = state.primed && sample.generation == state.previous_generation;
                break;
            case MonitorKind::kRateOfChange:
                failing = state.primed && !(std::fabs(sample.value - state.previous_value) <= sample.limit);
                break;
        }
        state.previous_value = sample.value;
        state.previous_generation = sample.generation;
        state.primed = true;

        if (!failing) {
            state.count = 0;
            state.tripped = false;
            continue;
        }
        if (state.count < config.persistence) {
            ++state.count;
        }
        if (state.count >= config.persistence && !state.tripped) {
            state.tripped = true;
            if (!is_latched(config.fault)) {
                dict::event::monitor_tripped(events_, static_cast<std::uint32_t>(config.id),
                                             static_cast<std::uint32_t>(config.fault),
                                             static_cast<float>(sample.value));
            }
            latch(config.fault, responses_enabled);
        }
    }
}

void Fdir::raise(dict::FaultId fault, bool responses_enabled) {
    latch(fault, responses_enabled);
}

void Fdir::latch(dict::FaultId fault, bool responses_enabled) {
    if (is_latched(fault)) {
        return;
    }
    latched_ |= fault_bit(fault);
    if (!responses_enabled) {
        return;
    }
    const dict::FdirResponse response = response_for(fault);
    if (response != dict::FdirResponse::kFlagOnly) {
        dict::event::fault_response(events_, static_cast<std::uint32_t>(fault), static_cast<std::uint32_t>(response));
        responder_.respond(fault, response);
    }
}

void Fdir::clear(std::uint32_t mask) {
    latched_ &= ~mask;
    for (std::size_t i = 0; i < kMonitorTable.size(); ++i) {
        if ((fault_bit(kMonitorTable[i].fault) & mask) != 0) {
            state_[i] = MonitorState{};
        }
    }
    dict::event::faults_cleared(events_, mask);
}

std::uint32_t Fdir::active() const {
    std::uint32_t active = 0;
    for (std::size_t i = 0; i < kMonitorTable.size(); ++i) {
        if (state_[i].tripped) {
            active |= fault_bit(kMonitorTable[i].fault);
        }
    }
    return active;
}

}
