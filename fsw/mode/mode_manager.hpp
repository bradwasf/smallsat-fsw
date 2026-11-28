#pragma once

#include <array>
#include <cstdint>

#include "fsw/core/clock.hpp"
#include "fsw/core/event_log.hpp"
#include "fsw/dict/enums.hpp"

namespace fsw {

struct ModeContext {
    std::uint64_t time_in_mode_us{0};
    bool safe_boot_required{false};
    bool magnetometer_valid{false};
    bool gyro_available{false};
    bool detumbled{false};
    bool wheels_available{false};
    bool estimator_converged{false};
    bool faults_latched{false};
};

using ModeGuard = bool (*)(const ModeContext&);

enum ModeTrigger : std::uint8_t {
    kTriggerCommand = 1U << static_cast<std::uint8_t>(dict::ModeChangeReason::kCommand),
    kTriggerAutonomous = 1U << static_cast<std::uint8_t>(dict::ModeChangeReason::kAutonomous),
    kTriggerFdir = 1U << static_cast<std::uint8_t>(dict::ModeChangeReason::kFdir),
};

struct ModeTransition {
    dict::Mode from;
    dict::Mode to;
    std::uint8_t triggers;
    ModeGuard guard;
};

namespace mode_guards {

inline constexpr std::uint64_t kBootDurationUs = 5'000'000U;

constexpr bool always(const ModeContext&) {
    return true;
}
constexpr bool safe_boot(const ModeContext& c) {
    return c.safe_boot_required;
}
constexpr bool boot_complete(const ModeContext& c) {
    return !c.safe_boot_required && c.time_in_mode_us >= kBootDurationUs && c.magnetometer_valid;
}
constexpr bool wheel_control_ready(const ModeContext& c) {
    return c.gyro_available && c.wheels_available;
}
constexpr bool detumble_complete(const ModeContext& c) {
    return c.detumbled && wheel_control_ready(c);
}
constexpr bool pointing_ready(const ModeContext& c) {
    return wheel_control_ready(c) && c.estimator_converged;
}
constexpr bool faults_cleared(const ModeContext& c) {
    return !c.faults_latched;
}

}

inline constexpr std::array<ModeTransition, 13> kModeTransitions{{
    {dict::Mode::kBoot, dict::Mode::kSafe, kTriggerAutonomous, mode_guards::safe_boot},
    {dict::Mode::kBoot, dict::Mode::kDetumble, kTriggerAutonomous, mode_guards::boot_complete},
    {dict::Mode::kDetumble, dict::Mode::kSunSafe, kTriggerAutonomous, mode_guards::detumble_complete},
    {dict::Mode::kDetumble, dict::Mode::kSunSafe, kTriggerCommand, mode_guards::wheel_control_ready},
    {dict::Mode::kDetumble, dict::Mode::kSafe, kTriggerCommand | kTriggerFdir, mode_guards::always},
    {dict::Mode::kSunSafe, dict::Mode::kNominalPointing, kTriggerCommand, mode_guards::pointing_ready},
    {dict::Mode::kSunSafe, dict::Mode::kDetumble, kTriggerCommand, mode_guards::always},
    {dict::Mode::kSunSafe, dict::Mode::kSafe, kTriggerCommand | kTriggerFdir, mode_guards::always},
    {dict::Mode::kNominalPointing, dict::Mode::kSunSafe, kTriggerCommand, mode_guards::always},
    {dict::Mode::kNominalPointing, dict::Mode::kDetumble, kTriggerCommand, mode_guards::always},
    {dict::Mode::kNominalPointing, dict::Mode::kSafe, kTriggerCommand | kTriggerFdir, mode_guards::always},
    {dict::Mode::kSafe, dict::Mode::kDetumble, kTriggerCommand, mode_guards::faults_cleared},
    {dict::Mode::kSafe, dict::Mode::kSunSafe, kTriggerCommand, mode_guards::faults_cleared},
}};

class ModeActions {
public:
    virtual void on_mode_exit(dict::Mode mode) = 0;
    virtual void on_mode_entry(dict::Mode mode) = 0;

protected:
    ~ModeActions() = default;
};

enum class ModeResult : std::uint8_t {
    kChanged,
    kAlreadyInMode,
    kNoTransition,
    kGuardFailed,
};

class ModeManager {
public:
    ModeManager(const Clock& clock, EventLog& events, ModeActions& actions)
        : clock_(clock), events_(events), actions_(actions), entered_us_(clock.now_us()) {}

    [[nodiscard]] dict::Mode mode() const { return mode_; }
    [[nodiscard]] dict::Mode previous_mode() const { return previous_; }
    [[nodiscard]] std::uint64_t time_in_mode_us() const { return clock_.now_us() - entered_us_; }
    [[nodiscard]] std::uint32_t transition_count() const { return transition_count_; }

    ModeResult request(dict::Mode target, dict::ModeChangeReason reason, const ModeContext& context);

    ModeResult run_autonomous(const ModeContext& context);

private:
    void change_to(dict::Mode target, dict::ModeChangeReason reason);

    const Clock& clock_;
    EventLog& events_;
    ModeActions& actions_;
    dict::Mode mode_{dict::Mode::kBoot};
    dict::Mode previous_{dict::Mode::kBoot};
    std::uint64_t entered_us_;
    std::uint32_t transition_count_{0};
};

}
