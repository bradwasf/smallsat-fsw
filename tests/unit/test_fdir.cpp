#include <gtest/gtest.h>

#include <bit>
#include <cmath>
#include <vector>

#include "fsw/dict/events.hpp"
#include "fsw/fdir/fdir.hpp"

using namespace fsw;
using dict::FaultId;
using dict::FdirResponse;
using dict::MonitorId;

namespace {

struct Recorder final : FaultResponder {
    std::vector<std::pair<FaultId, FdirResponse>> calls;
    void respond(FaultId fault, FdirResponse response) override { calls.emplace_back(fault, response); }
};

struct Fixture {
    SimClock clock;
    EventLog events{clock};
    Recorder responder;
    Fdir fdir{events, responder};

    void limit(MonitorId id, double value, double limit_value, bool enabled = true, bool responses = true) {
        const MonitorSample sample{id, value, limit_value, 0, enabled};
        fdir.evaluate(std::span{&sample, 1}, responses);
    }
    void stale(MonitorId id, std::uint32_t generation) {
        const MonitorSample sample{id, 0.0, 0.0, generation, true};
        fdir.evaluate(std::span{&sample, 1}, true);
    }
    void jump(MonitorId id, double value, double limit_value) {
        const MonitorSample sample{id, value, limit_value, 0, true};
        fdir.evaluate(std::span{&sample, 1}, true);
    }
};

std::uint16_t persistence_of(MonitorId id) {
    return kMonitorTable[static_cast<std::size_t>(id)].persistence;
}

}

TEST(FdirTables, MonitorTableIsIndexedByMonitorIdAndResponsesCoverEveryFault) {
    for (std::size_t i = 0; i < kMonitorTable.size(); ++i) {
        EXPECT_EQ(static_cast<std::size_t>(kMonitorTable[i].id), i);
        EXPECT_GT(kMonitorTable[i].persistence, 0);
    }
    for (std::uint8_t fault = 0; fault < dict::kFaultIdCount; ++fault) {
        int rows = 0;
        for (const auto& row : kResponseTable) {
            rows += row.fault == static_cast<FaultId>(fault) ? 1 : 0;
        }
        EXPECT_EQ(rows, 1) << "fault " << int{fault} << " must have exactly one response";
    }
}

TEST(Fdir, LimitMonitorNeedsFullPersistence) {
    Fixture f;
    const auto n = persistence_of(MonitorId::kWheel0Residual);
    for (int i = 0; i < n - 1; ++i) {
        f.limit(MonitorId::kWheel0Residual, 20.0, 15.0);
    }
    EXPECT_EQ(f.fdir.latched(), 0U);
    EXPECT_EQ(f.fdir.persistence_count(MonitorId::kWheel0Residual), n - 1);

    f.limit(MonitorId::kWheel0Residual, 1.0, 15.0);
    EXPECT_EQ(f.fdir.persistence_count(MonitorId::kWheel0Residual), 0);
    for (int i = 0; i < n - 1; ++i) {
        f.limit(MonitorId::kWheel0Residual, 20.0, 15.0);
    }
    EXPECT_EQ(f.fdir.latched(), 0U);

    f.limit(MonitorId::kWheel0Residual, 20.0, 15.0);
    EXPECT_TRUE(f.fdir.is_latched(FaultId::kWheel0Fault));
    ASSERT_EQ(f.responder.calls.size(), 1U);
    EXPECT_EQ(f.responder.calls[0].first, FaultId::kWheel0Fault);
    EXPECT_EQ(f.responder.calls[0].second, FdirResponse::kDisableWheel);
}

TEST(Fdir, ValueExactlyAtLimitDoesNotTripAndNanDoes) {
    Fixture f;
    for (int i = 0; i < 20; ++i) {
        f.limit(MonitorId::kWheel1Residual, 15.0, 15.0);
    }
    EXPECT_EQ(f.fdir.latched(), 0U);
    for (int i = 0; i < persistence_of(MonitorId::kWheel1Residual); ++i) {
        f.limit(MonitorId::kWheel1Residual, std::nan(""), 15.0);
    }
    EXPECT_TRUE(f.fdir.is_latched(FaultId::kWheel1Fault)) << "NaN must be treated as a violation";
}

TEST(Fdir, StaleMonitorTripsWhenGenerationStopsAdvancing) {
    Fixture f;
    std::uint32_t generation = 1;
    for (int i = 0; i < 50; ++i) {
        f.stale(MonitorId::kGyroAStale, generation++);
    }
    EXPECT_EQ(f.fdir.latched(), 0U);
    const std::uint32_t frozen = generation - 1;
    const auto n = persistence_of(MonitorId::kGyroAStale);
    for (int i = 0; i < n - 1; ++i) {
        f.stale(MonitorId::kGyroAStale, frozen);
    }
    EXPECT_EQ(f.fdir.latched(), 0U);
    f.stale(MonitorId::kGyroAStale, frozen);
    EXPECT_TRUE(f.fdir.is_latched(FaultId::kGyroAFault));
    ASSERT_EQ(f.responder.calls.size(), 1U);
    EXPECT_EQ(f.responder.calls.back().second, FdirResponse::kSwitchGyro);
}

TEST(Fdir, RateOfChangeMonitorIgnoresSlowChangesAndFirstSample) {
    Fixture f;
    f.jump(MonitorId::kGyroAJump, 100.0, 0.5);
    for (int i = 0; i < 100; ++i) {
        f.jump(MonitorId::kGyroAJump, 100.0 + 0.4 * (i + 1), 0.5);
    }
    EXPECT_EQ(f.fdir.latched(), 0U);

    double value = 0.0;
    for (int i = 0; i < persistence_of(MonitorId::kGyroAJump); ++i) {
        value = (i % 2 == 0) ? 10.0 : -10.0;
        f.jump(MonitorId::kGyroAJump, value, 0.5);
    }
    EXPECT_TRUE(f.fdir.is_latched(FaultId::kGyroAFault));
}

TEST(Fdir, FaultLatchesResponseRunsOnceAndActiveFollowsTheMonitor) {
    Fixture f;
    for (int i = 0; i < 10; ++i) {
        f.limit(MonitorId::kWheel2Residual, 99.0, 15.0);
    }
    EXPECT_TRUE(f.fdir.is_latched(FaultId::kWheel2Fault));
    EXPECT_EQ(f.fdir.active(), fault_bit(FaultId::kWheel2Fault));
    EXPECT_EQ(f.responder.calls.size(), 1U) << "response runs once per latch";

    f.limit(MonitorId::kWheel2Residual, 0.0, 15.0);
    EXPECT_EQ(f.fdir.active(), 0U);
    EXPECT_TRUE(f.fdir.is_latched(FaultId::kWheel2Fault));

    for (int i = 0; i < 10; ++i) {
        f.limit(MonitorId::kWheel2Residual, 99.0, 15.0);
    }
    EXPECT_EQ(f.responder.calls.size(), 1U);

    f.fdir.clear(fault_bit(FaultId::kWheel2Fault));
    EXPECT_EQ(f.fdir.latched(), 0U);
    for (int i = 0; i < 10; ++i) {
        f.limit(MonitorId::kWheel2Residual, 99.0, 15.0);
    }
    EXPECT_EQ(f.responder.calls.size(), 2U);
}

TEST(Fdir, DisabledMonitorResetsAndDisabledResponsesStillLatch) {
    Fixture f;
    for (int i = 0; i < 3; ++i) {
        f.limit(MonitorId::kWheel3Residual, 99.0, 15.0);
    }
    f.limit(MonitorId::kWheel3Residual, 99.0, 15.0, false);
    EXPECT_EQ(f.fdir.persistence_count(MonitorId::kWheel3Residual), 0);

    for (int i = 0; i < 10; ++i) {
        f.limit(MonitorId::kWheel3Residual, 99.0, 15.0, true, false);
    }
    EXPECT_TRUE(f.fdir.is_latched(FaultId::kWheel3Fault)) << "detection is independent of the response enable";
    EXPECT_TRUE(f.responder.calls.empty());
}

TEST(Fdir, FlagOnlyFaultsNeverCallTheResponder) {
    Fixture f;
    f.fdir.raise(FaultId::kParamImageInvalid, true);
    EXPECT_TRUE(f.fdir.is_latched(FaultId::kParamImageInvalid));
    EXPECT_TRUE(f.responder.calls.empty());

    f.fdir.raise(FaultId::kGyroBothFailed, true);
    ASSERT_EQ(f.responder.calls.size(), 1U);
    EXPECT_EQ(f.responder.calls[0].second, FdirResponse::kEnterSafe);
}

TEST(Fdir, RaisesMonitorAndResponseEvents) {
    Fixture f;
    for (int i = 0; i < 10; ++i) {
        f.limit(MonitorId::kWheel0Residual, 42.5, 15.0);
    }
    const auto tripped = f.events.pop();
    ASSERT_TRUE(tripped.ok());
    EXPECT_EQ(tripped.value().id, static_cast<std::uint16_t>(dict::EventId::kMonitorTripped));
    EXPECT_EQ(tripped.value().args[0], static_cast<std::uint32_t>(MonitorId::kWheel0Residual));
    EXPECT_EQ(std::bit_cast<float>(tripped.value().args[2]), 42.5F);
    const auto response = f.events.pop();
    ASSERT_TRUE(response.ok());
    EXPECT_EQ(response.value().id, static_cast<std::uint16_t>(dict::EventId::kFaultResponse));
    EXPECT_EQ(f.events.pending(), 0U) << "one event pair per fault, not one per evaluation";
}
