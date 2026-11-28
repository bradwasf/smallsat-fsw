#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

#include "fsw/core/event_log.hpp"
#include "fsw/dict/enums.hpp"

namespace fsw {

enum class MonitorKind : std::uint8_t {
    kUpperLimit,
    kStale,
    kRateOfChange,
};

struct MonitorConfig {
    dict::MonitorId id;
    MonitorKind kind;
    dict::FaultId fault;
    std::uint16_t persistence;
};

struct MonitorSample {
    dict::MonitorId id{};
    double value{0.0};
    double limit{0.0};
    std::uint32_t generation{0};
    bool enabled{true};
};

struct FaultResponseConfig {
    dict::FaultId fault;
    dict::FdirResponse response;
};

inline constexpr std::array<MonitorConfig, dict::kMonitorIdCount> kMonitorTable{{
    {dict::MonitorId::kGyroAStale, MonitorKind::kStale, dict::FaultId::kGyroAFault, 10},
    {dict::MonitorId::kGyroAFrozen, MonitorKind::kUpperLimit, dict::FaultId::kGyroAFault, 1},
    {dict::MonitorId::kGyroAJump, MonitorKind::kRateOfChange, dict::FaultId::kGyroAFault, 3},
    {dict::MonitorId::kGyroBStale, MonitorKind::kStale, dict::FaultId::kGyroBFault, 10},
    {dict::MonitorId::kGyroBFrozen, MonitorKind::kUpperLimit, dict::FaultId::kGyroBFault, 1},
    {dict::MonitorId::kGyroBJump, MonitorKind::kRateOfChange, dict::FaultId::kGyroBFault, 3},
    {dict::MonitorId::kGyroDisagree, MonitorKind::kUpperLimit, dict::FaultId::kGyroDisagree, 100},
    {dict::MonitorId::kMagStale, MonitorKind::kStale, dict::FaultId::kMagStale, 20},
    {dict::MonitorId::kWheel0Residual, MonitorKind::kUpperLimit, dict::FaultId::kWheel0Fault, 5},
    {dict::MonitorId::kWheel1Residual, MonitorKind::kUpperLimit, dict::FaultId::kWheel1Fault, 5},
    {dict::MonitorId::kWheel2Residual, MonitorKind::kUpperLimit, dict::FaultId::kWheel2Fault, 5},
    {dict::MonitorId::kWheel3Residual, MonitorKind::kUpperLimit, dict::FaultId::kWheel3Fault, 5},
    {dict::MonitorId::kAttitudeError, MonitorKind::kUpperLimit, dict::FaultId::kAttitudeError, 600},
    {dict::MonitorId::kBodyRate, MonitorKind::kUpperLimit, dict::FaultId::kBodyRateHigh, 50},
    {dict::MonitorId::kWheelMomentum, MonitorKind::kUpperLimit, dict::FaultId::kWheelMomentumHigh, 100},
}};

inline constexpr std::array<FaultResponseConfig, dict::kFaultIdCount> kResponseTable{{
    {dict::FaultId::kGyroAFault, dict::FdirResponse::kSwitchGyro},
    {dict::FaultId::kGyroBFault, dict::FdirResponse::kSwitchGyro},
    {dict::FaultId::kGyroBothFailed, dict::FdirResponse::kEnterSafe},
    {dict::FaultId::kGyroDisagree, dict::FdirResponse::kFlagOnly},
    {dict::FaultId::kMagStale, dict::FdirResponse::kFlagOnly},
    {dict::FaultId::kWheel0Fault, dict::FdirResponse::kDisableWheel},
    {dict::FaultId::kWheel1Fault, dict::FdirResponse::kDisableWheel},
    {dict::FaultId::kWheel2Fault, dict::FdirResponse::kDisableWheel},
    {dict::FaultId::kWheel3Fault, dict::FdirResponse::kDisableWheel},
    {dict::FaultId::kAttitudeError, dict::FdirResponse::kEnterSafe},
    {dict::FaultId::kBodyRateHigh, dict::FdirResponse::kEnterSafe},
    {dict::FaultId::kWheelMomentumHigh, dict::FdirResponse::kFlagOnly},
    {dict::FaultId::kParamImageInvalid, dict::FdirResponse::kFlagOnly},
}};

[[nodiscard]] constexpr std::uint32_t fault_bit(dict::FaultId fault) {
    return 1U << static_cast<std::uint8_t>(fault);
}

class FaultResponder {
public:
    virtual void respond(dict::FaultId fault, dict::FdirResponse response) = 0;

protected:
    ~FaultResponder() = default;
};

class Fdir {
public:
    Fdir(EventLog& events, FaultResponder& responder) : events_(events), responder_(responder) {}

    void evaluate(std::span<const MonitorSample> samples, bool responses_enabled);

    void raise(dict::FaultId fault, bool responses_enabled);

    void clear(std::uint32_t mask);

    [[nodiscard]] std::uint32_t latched() const { return latched_; }
    [[nodiscard]] std::uint32_t active() const;
    [[nodiscard]] bool is_latched(dict::FaultId fault) const { return (latched_ & fault_bit(fault)) != 0; }
    [[nodiscard]] std::uint16_t persistence_count(dict::MonitorId id) const {
        return state_[static_cast<std::size_t>(id)].count;
    }

private:
    struct MonitorState {
        std::uint16_t count{0};
        double previous_value{0.0};
        std::uint32_t previous_generation{0};
        bool primed{false};
        bool tripped{false};
    };

    void latch(dict::FaultId fault, bool responses_enabled);

    EventLog& events_;
    FaultResponder& responder_;
    std::array<MonitorState, dict::kMonitorIdCount> state_{};
    std::uint32_t latched_{0};
};

}
