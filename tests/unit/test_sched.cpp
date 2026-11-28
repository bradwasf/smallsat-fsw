#include <gtest/gtest.h>

#include <vector>

#include "fsw/dict/events.hpp"
#include "fsw/fdir/watchdog.hpp"
#include "fsw/sched/cyclic_executive.hpp"

using namespace fsw;

namespace {

constexpr std::uint32_t kBasePeriodUs = 10'000;

struct Fixture {
    SimClock clock;
    EventLog events{clock};
    CyclicExecutive executive{clock, events, kBasePeriodUs};
    std::vector<int> trace;
    std::uint32_t stall_us{0};

    struct TaskContext {
        Fixture* fixture;
        int id;
        std::uint32_t cost_us;
    };
    std::vector<TaskContext> contexts;

    Fixture() { contexts.reserve(16); }

    static void run(void* raw) {
        auto* context = static_cast<TaskContext*>(raw);
        context->fixture->trace.push_back(context->id);
        context->fixture->clock.advance_us(context->cost_us);
    }

    void add(int id, std::uint8_t group, std::uint32_t cost_us, std::uint32_t budget_us) {
        contexts.push_back({this, id, cost_us});
        ASSERT_TRUE(
            executive.add_task({static_cast<std::uint8_t>(id), group, &Fixture::run, &contexts.back(), budget_us})
                .ok());
    }

    void tick() {
        const std::uint64_t start = executive.tick() * kBasePeriodUs;
        clock.set_us(start);
        executive.run_frame();
    }

    std::uint32_t count_events(dict::EventId id) {
        std::uint32_t count = 0;
        for (auto record = events.pop(); record.ok(); record = events.pop()) {
            if (record.value().id == static_cast<std::uint16_t>(id)) {
                ++count;
            }
        }
        return count;
    }
};

}

TEST(CyclicExecutive, RateGroupsRunAtDerivedRatesInDeterministicOrder) {
    Fixture f;
    const auto fast = f.executive.add_rate_group({1, 0}).value();
    const auto medium = f.executive.add_rate_group({10, 1}).value();
    const auto slow = f.executive.add_rate_group({100, 5}).value();
    f.add(20, medium, 0, 0);
    f.add(10, fast, 0, 0);
    f.add(30, slow, 0, 0);
    f.add(11, fast, 0, 0);
    f.add(21, medium, 0, 0);

    for (int i = 0; i < 200; ++i) {
        f.tick();
    }
    EXPECT_EQ(f.executive.task_stats(1).runs, 200U);
    EXPECT_EQ(f.executive.task_stats(0).runs, 20U);
    EXPECT_EQ(f.executive.task_stats(2).runs, 2U);

    const std::vector<int> first_ticks(f.trace.begin(), f.trace.begin() + 6);
    EXPECT_EQ(first_ticks, (std::vector<int>{10, 11, 10, 11, 20, 21}));

    f.trace.clear();
    f.executive.skip_ticks(5);
    f.tick();
    EXPECT_EQ(f.trace, (std::vector<int>{10, 11, 30}));
}

TEST(CyclicExecutive, SameInputsGiveIdenticalTraces) {
    auto run = [] {
        Fixture f;
        const auto fast = f.executive.add_rate_group({1, 0}).value();
        const auto medium = f.executive.add_rate_group({4, 3}).value();
        f.add(1, fast, 100, 0);
        f.add(2, medium, 300, 0);
        f.add(3, fast, 50, 0);
        for (int i = 0; i < 64; ++i) {
            f.tick();
        }
        return f.trace;
    };
    EXPECT_EQ(run(), run());
}

TEST(CyclicExecutive, RejectsBadConfiguration) {
    Fixture f;
    EXPECT_EQ(f.executive.add_rate_group({0, 0}).error(), Error::kInvalidArgument);
    EXPECT_EQ(f.executive.add_rate_group({10, 10}).error(), Error::kInvalidArgument);
    const auto group = f.executive.add_rate_group({1, 0}).value();
    EXPECT_EQ(f.executive.add_task({0, group, nullptr, nullptr, 0}).error(), Error::kInvalidArgument);
    EXPECT_EQ(f.executive.add_task({0, 3, &Fixture::run, nullptr, 0}).error(), Error::kInvalidArgument);
    EXPECT_EQ(f.executive.rate_group_period_us(group), kBasePeriodUs);
    EXPECT_EQ(f.executive.rate_group_period_us(9), 0U);
}

TEST(CyclicExecutive, ExecutionTimeStatistics) {
    Fixture f;
    const auto fast = f.executive.add_rate_group({1, 0}).value();
    f.add(1, fast, 0, 0);
    auto& cost = f.contexts.back().cost_us;
    for (const std::uint32_t c : {200U, 400U, 600U}) {
        cost = c;
        f.tick();
    }
    const ExecStats& stats = f.executive.task_stats(0);
    EXPECT_EQ(stats.runs, 3U);
    EXPECT_EQ(stats.min_ns, 200'000U);
    EXPECT_EQ(stats.max_ns, 600'000U);
    EXPECT_EQ(stats.mean_ns(), 400'000U);
    EXPECT_EQ(stats.last_ns, 600'000U);
    EXPECT_EQ(f.executive.frame_stats().max_ns, 600'000U);
}

TEST(CyclicExecutive, DeadlineMonitorRaisesTaskOverrunEvent) {
    Fixture f;
    const auto fast = f.executive.add_rate_group({1, 0}).value();
    f.add(7, fast, 500, 1000);
    f.tick();
    EXPECT_EQ(f.executive.task_stats(0).overruns, 0U);
    EXPECT_EQ(f.events.pending(), 0U);

    f.contexts.back().cost_us = 1500;
    f.tick();
    EXPECT_EQ(f.executive.task_stats(0).overruns, 1U);
    const auto record = f.events.pop();
    ASSERT_TRUE(record.ok());
    EXPECT_EQ(record.value().id, static_cast<std::uint16_t>(dict::EventId::kTaskOverrun));
    EXPECT_EQ(record.value().args[0], 7U);
    EXPECT_EQ(record.value().args[1], 1500U);
    EXPECT_EQ(record.value().args[2], 1000U);
    EXPECT_EQ(f.executive.frame_stats().overruns, 0U) << "task overran its budget but the frame still fit";
}

TEST(CyclicExecutive, FrameOverrunIsDetectedAndReportIsThrottled) {
    Fixture f;
    const auto fast = f.executive.add_rate_group({1, 0}).value();
    f.add(1, fast, 12'000, 0);
    for (int i = 0; i < 250; ++i) {
        f.tick();
    }
    EXPECT_EQ(f.executive.frame_stats().overruns, 250U);
    EXPECT_EQ(f.count_events(dict::EventId::kFrameOverrun), 3U);
}

namespace {

struct FakeTimer final : hal::WatchdogTimer {
    int pets{0};
    void pet() override { ++pets; }
};

}

TEST(SoftwareWatchdog, PetsOnlyWhileEveryRateGroupChecksIn) {
    Fixture f;
    FakeTimer timer;
    SoftwareWatchdog watchdog{f.events, timer};
    const auto fast = f.executive.add_rate_group({1, 0}).value();
    const auto slow = f.executive.add_rate_group({10, 0}).value();
    f.add(1, fast, 100, 0);
    f.add(2, slow, 100, 0);
    f.executive.set_observer(&watchdog);
    watchdog.watch(fast, 3 * kBasePeriodUs, 0);
    watchdog.watch(slow, 30 * kBasePeriodUs, 0);

    for (int i = 0; i < 100; ++i) {
        f.tick();
    }
    EXPECT_EQ(timer.pets, 100);
    EXPECT_EQ(watchdog.starved_frames(), 0U);
}

TEST(SoftwareWatchdog, StarvedRateGroupStopsPettingAndRaisesEventOnce) {
    Fixture f;
    FakeTimer timer;
    SoftwareWatchdog watchdog{f.events, timer};
    const auto fast = f.executive.add_rate_group({1, 0}).value();
    f.add(1, fast, 100, 0);
    f.executive.set_observer(&watchdog);
    watchdog.watch(fast, 3 * kBasePeriodUs, 0);
    watchdog.watch(1, 20 * kBasePeriodUs, 0);

    for (int i = 0; i < 20; ++i) {
        f.tick();
    }
    const int pets_while_healthy = timer.pets;
    EXPECT_EQ(pets_while_healthy, 20);
    for (int i = 0; i < 30; ++i) {
        f.tick();
    }
    EXPECT_EQ(timer.pets, pets_while_healthy) << "no pets once the silent group exceeds its window";
    EXPECT_EQ(watchdog.starved_frames(), 30U);
    EXPECT_EQ(f.count_events(dict::EventId::kWatchdogStarved), 1U);
}
