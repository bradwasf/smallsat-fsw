#include <gtest/gtest.h>

#include "fsw/core/event_log.hpp"

using namespace fsw;

TEST(EventLog, RecordsIdSeverityTimeAndArguments) {
    SimClock clock;
    EventLog log{clock};
    clock.set_us(1'234'567);
    log.raise(0x42, Severity::kWarning, 1, 2, 3, 4);

    ASSERT_EQ(log.pending(), 1U);
    const auto record = log.pop();
    ASSERT_TRUE(record.ok());
    EXPECT_EQ(record.value().id, 0x42);
    EXPECT_EQ(record.value().severity, Severity::kWarning);
    EXPECT_EQ(record.value().time_us, 1'234'567U);
    EXPECT_EQ(record.value().args[0], 1U);
    EXPECT_EQ(record.value().args[3], 4U);
    EXPECT_EQ(log.pop().error(), Error::kEmpty);
}

TEST(EventLog, CountsBySeverity) {
    SimClock clock;
    EventLog log{clock};
    log.raise(1, Severity::kInfo);
    log.raise(2, Severity::kInfo);
    log.raise(3, Severity::kCritical);
    EXPECT_EQ(log.raised_total(), 3U);
    EXPECT_EQ(log.count(Severity::kInfo), 2U);
    EXPECT_EQ(log.count(Severity::kCritical), 1U);
    EXPECT_EQ(log.count(Severity::kError), 0U);
}

TEST(EventLog, OverflowDropsNewestAndKeepsFirstEvents) {
    SimClock clock;
    EventLog log{clock};
    const std::uint32_t total = EventLog::kCapacity + 10;
    for (std::uint32_t i = 0; i < total; ++i) {
        log.raise(static_cast<std::uint16_t>(i), Severity::kError);
    }
    EXPECT_EQ(log.raised_total(), total);
    EXPECT_EQ(log.dropped_total(), 10U);
    EXPECT_EQ(log.pending(), EventLog::kCapacity);
    EXPECT_EQ(log.pop().value().id, 0) << "the first event of the burst must survive";
}
