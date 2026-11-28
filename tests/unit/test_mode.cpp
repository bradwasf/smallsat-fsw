#include <gtest/gtest.h>

#include <map>
#include <string>
#include <tuple>
#include <vector>

#include "fsw/dict/events.hpp"
#include "fsw/mode/mode_manager.hpp"

using namespace fsw;
using dict::Mode;
using dict::ModeChangeReason;

namespace {

struct Actions final : ModeActions {
    std::vector<std::pair<char, Mode>> calls;
    void on_mode_exit(Mode mode) override { calls.emplace_back('x', mode); }
    void on_mode_entry(Mode mode) override { calls.emplace_back('e', mode); }
};

struct Fixture {
    SimClock clock;
    EventLog events{clock};
    Actions actions;
    ModeManager manager{clock, events, actions};

    void drive_to(Mode mode) {
        ModeContext all{};
        all.time_in_mode_us = 1'000'000'000;
        all.magnetometer_valid = all.gyro_available = all.detumbled = true;
        all.wheels_available = all.estimator_converged = true;
        if (mode == Mode::kBoot) {
            return;
        }
        manager.run_autonomous(all);
        if (mode == Mode::kDetumble) {
            return;
        }
        if (mode == Mode::kSafe) {
            manager.request(Mode::kSafe, ModeChangeReason::kCommand, all);
            return;
        }
        manager.request(Mode::kSunSafe, ModeChangeReason::kCommand, all);
        if (mode == Mode::kNominalPointing) {
            manager.request(Mode::kNominalPointing, ModeChangeReason::kCommand, all);
        }
    }
};

ModeContext permissive() {
    ModeContext c{};
    c.time_in_mode_us = 1'000'000'000;
    c.safe_boot_required = false;
    c.magnetometer_valid = true;
    c.gyro_available = true;
    c.detumbled = true;
    c.wheels_available = true;
    c.estimator_converged = true;
    c.faults_latched = false;
    return c;
}

ModeContext restrictive() {
    ModeContext c{};
    c.faults_latched = true;
    return c;
}

constexpr Mode kAllModes[] = {Mode::kBoot, Mode::kDetumble, Mode::kSunSafe, Mode::kNominalPointing, Mode::kSafe};
constexpr ModeChangeReason kAllReasons[] = {ModeChangeReason::kCommand, ModeChangeReason::kAutonomous,
                                            ModeChangeReason::kFdir};

const std::map<std::tuple<Mode, Mode, ModeChangeReason>, char> kExpected{
    {{Mode::kDetumble, Mode::kSunSafe, ModeChangeReason::kCommand}, 'G'},
    {{Mode::kDetumble, Mode::kSafe, ModeChangeReason::kCommand}, 'A'},
    {{Mode::kDetumble, Mode::kSafe, ModeChangeReason::kFdir}, 'A'},
    {{Mode::kSunSafe, Mode::kNominalPointing, ModeChangeReason::kCommand}, 'G'},
    {{Mode::kSunSafe, Mode::kDetumble, ModeChangeReason::kCommand}, 'A'},
    {{Mode::kSunSafe, Mode::kSafe, ModeChangeReason::kCommand}, 'A'},
    {{Mode::kSunSafe, Mode::kSafe, ModeChangeReason::kFdir}, 'A'},
    {{Mode::kNominalPointing, Mode::kSunSafe, ModeChangeReason::kCommand}, 'A'},
    {{Mode::kNominalPointing, Mode::kDetumble, ModeChangeReason::kCommand}, 'A'},
    {{Mode::kNominalPointing, Mode::kSafe, ModeChangeReason::kCommand}, 'A'},
    {{Mode::kNominalPointing, Mode::kSafe, ModeChangeReason::kFdir}, 'A'},
    {{Mode::kSafe, Mode::kDetumble, ModeChangeReason::kCommand}, 'G'},
    {{Mode::kSafe, Mode::kSunSafe, ModeChangeReason::kCommand}, 'G'},
};

}

TEST(ModeManager, ExhaustiveRequestMatrix) {
    int allowed = 0;
    for (const Mode from : kAllModes) {
        for (const Mode to : kAllModes) {
            for (const ModeChangeReason reason : kAllReasons) {
                const auto expected = kExpected.find({from, to, reason});
                const char kind = expected == kExpected.end() ? '-' : expected->second;

                for (const bool guards_pass : {true, false}) {
                    Fixture f;
                    f.drive_to(from);
                    ASSERT_EQ(f.manager.mode(), from);
                    const ModeResult result = f.manager.request(to, reason, guards_pass ? permissive() : restrictive());
                    const std::string where = "from " + std::to_string(static_cast<int>(from)) + " to " +
                                              std::to_string(static_cast<int>(to)) + " reason " +
                                              std::to_string(static_cast<int>(reason)) +
                                              (guards_pass ? " guards pass" : " guards fail");
                    if (from == to) {
                        EXPECT_EQ(result, ModeResult::kAlreadyInMode) << where;
                        EXPECT_EQ(f.manager.mode(), from) << where;
                    } else if (kind == 'A' || (kind == 'G' && guards_pass)) {
                        EXPECT_EQ(result, ModeResult::kChanged) << where;
                        EXPECT_EQ(f.manager.mode(), to) << where;
                        EXPECT_EQ(f.manager.previous_mode(), from) << where;
                        allowed += guards_pass ? 1 : 0;
                    } else if (kind == 'G') {
                        EXPECT_EQ(result, ModeResult::kGuardFailed) << where;
                        EXPECT_EQ(f.manager.mode(), from) << where;
                    } else {
                        EXPECT_EQ(result, ModeResult::kNoTransition) << where;
                        EXPECT_EQ(f.manager.mode(), from) << where;
                    }
                }
            }
        }
    }
    EXPECT_EQ(allowed, static_cast<int>(kExpected.size()));
}

TEST(ModeManager, AutonomousTransitions) {
    {
        Fixture f;
        ModeContext c = permissive();
        c.time_in_mode_us = mode_guards::kBootDurationUs - 1;
        EXPECT_EQ(f.manager.run_autonomous(c), ModeResult::kNoTransition);
        c.time_in_mode_us = mode_guards::kBootDurationUs;
        c.magnetometer_valid = false;
        EXPECT_EQ(f.manager.run_autonomous(c), ModeResult::kNoTransition);
        c.magnetometer_valid = true;
        EXPECT_EQ(f.manager.run_autonomous(c), ModeResult::kChanged);
        EXPECT_EQ(f.manager.mode(), Mode::kDetumble);
    }
    {
        Fixture f;
        ModeContext c = permissive();
        c.safe_boot_required = true;
        c.time_in_mode_us = 0;
        EXPECT_EQ(f.manager.run_autonomous(c), ModeResult::kChanged);
        EXPECT_EQ(f.manager.mode(), Mode::kSafe);
    }
    for (const int missing : {0, 1, 2, 3}) {
        Fixture f;
        f.drive_to(Mode::kDetumble);
        ModeContext c = permissive();
        c.detumbled = missing != 1;
        c.gyro_available = missing != 2;
        c.wheels_available = missing != 3;
        f.manager.run_autonomous(c);
        EXPECT_EQ(f.manager.mode(), missing == 0 ? Mode::kSunSafe : Mode::kDetumble) << missing;
    }
    for (const Mode mode : {Mode::kSunSafe, Mode::kNominalPointing, Mode::kSafe}) {
        Fixture f;
        f.drive_to(mode);
        EXPECT_EQ(f.manager.run_autonomous(permissive()), ModeResult::kNoTransition);
        EXPECT_EQ(f.manager.run_autonomous(restrictive()), ModeResult::kNoTransition);
        EXPECT_EQ(f.manager.mode(), mode);
    }
}

TEST(ModeManager, GuardDetails) {
    for (const int missing : {0, 1, 2, 3}) {
        Fixture f;
        f.drive_to(Mode::kSunSafe);
        ModeContext c = permissive();
        c.estimator_converged = missing != 1;
        c.gyro_available = missing != 2;
        c.wheels_available = missing != 3;
        const ModeResult result = f.manager.request(Mode::kNominalPointing, ModeChangeReason::kCommand, c);
        EXPECT_EQ(result, missing == 0 ? ModeResult::kChanged : ModeResult::kGuardFailed) << missing;
    }
    Fixture f;
    f.drive_to(Mode::kSafe);
    ModeContext c = permissive();
    c.faults_latched = true;
    EXPECT_EQ(f.manager.request(Mode::kDetumble, ModeChangeReason::kCommand, c), ModeResult::kGuardFailed);
    c.faults_latched = false;
    EXPECT_EQ(f.manager.request(Mode::kDetumble, ModeChangeReason::kCommand, c), ModeResult::kChanged);
}

TEST(ModeManager, EntryExitActionsEventsAndTimeInMode) {
    Fixture f;
    f.clock.set_us(7'000'000);
    f.manager.run_autonomous(permissive());
    ASSERT_EQ(f.actions.calls.size(), 2U);
    EXPECT_EQ(f.actions.calls[0], (std::pair<char, Mode>{'x', Mode::kBoot}));
    EXPECT_EQ(f.actions.calls[1], (std::pair<char, Mode>{'e', Mode::kDetumble}));

    const auto event = f.events.pop();
    ASSERT_TRUE(event.ok());
    EXPECT_EQ(event.value().id, static_cast<std::uint16_t>(dict::EventId::kModeChange));
    EXPECT_EQ(event.value().args[0], static_cast<std::uint32_t>(Mode::kBoot));
    EXPECT_EQ(event.value().args[1], static_cast<std::uint32_t>(Mode::kDetumble));
    EXPECT_EQ(event.value().args[2], static_cast<std::uint32_t>(ModeChangeReason::kAutonomous));

    f.clock.set_us(9'500'000);
    EXPECT_EQ(f.manager.time_in_mode_us(), 2'500'000U);
    EXPECT_EQ(f.manager.transition_count(), 1U);

    f.manager.request(Mode::kNominalPointing, ModeChangeReason::kCommand, permissive());
    EXPECT_EQ(f.actions.calls.size(), 2U);
    const auto rejected = f.events.pop();
    ASSERT_TRUE(rejected.ok());
    EXPECT_EQ(rejected.value().id, static_cast<std::uint16_t>(dict::EventId::kModeRejected));
}
