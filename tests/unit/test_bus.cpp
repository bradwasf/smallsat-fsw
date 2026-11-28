#include <gtest/gtest.h>

#include "fsw/bus/bus.hpp"

namespace {

struct Attitude {
    double angle{0.0};
};
struct Rate {
    double value{0.0};
};
struct Request {
    int id{0};
};

}

template <>
struct fsw::TopicQueueDepth<Request> : std::integral_constant<std::size_t, 3> {};

using namespace fsw;

namespace {

using TestBus = Bus<Attitude, Rate, Request>;

template <typename B, typename M>
concept CanPublish = requires(B bus, M message) { bus.publish(message); };
template <typename B, typename M>
concept CanSend = requires(B bus, M message) { bus.send(message); };
struct Unregistered {};
static_assert(CanPublish<TestBus, Attitude>);
static_assert(!CanPublish<TestBus, Unregistered>);
static_assert(!CanPublish<TestBus, Request>, "queued topics are sent, not published");
static_assert(CanSend<TestBus, Request>);
static_assert(!CanSend<TestBus, Attitude>);
static_assert(TestBus::kTopicCount == 3);

}

TEST(Bus, LatestValueAndGeneration) {
    SimClock clock;
    TestBus bus{clock};
    EXPECT_EQ(bus.generation<Attitude>(), 0U);
    EXPECT_EQ(bus.latest<Attitude>().angle, 0.0);

    bus.publish(Attitude{1.5});
    bus.publish(Attitude{2.5});
    EXPECT_EQ(bus.generation<Attitude>(), 2U);
    EXPECT_EQ(bus.latest<Attitude>().angle, 2.5);
    EXPECT_EQ(bus.generation<Rate>(), 0U) << "topics are independent";
}

TEST(Bus, StalenessQueries) {
    SimClock clock;
    TestBus bus{clock};
    EXPECT_TRUE(bus.is_stale<Rate>(1'000'000)) << "never published counts as stale";

    clock.set_us(5'000);
    bus.publish(Rate{0.1});
    EXPECT_FALSE(bus.is_stale<Rate>(1'000));
    clock.set_us(6'000);
    EXPECT_EQ(bus.age_us<Rate>(), 1'000U);
    EXPECT_FALSE(bus.is_stale<Rate>(1'000));
    clock.set_us(6'001);
    EXPECT_TRUE(bus.is_stale<Rate>(1'000));
}

TEST(Bus, SubscriptionSeesEachSampleOnceAndCountsMisses) {
    SimClock clock;
    TestBus bus{clock};
    Subscription<Attitude> subscription;
    Attitude sample;

    EXPECT_FALSE(subscription.poll(bus, sample));
    bus.publish(Attitude{1.0});
    EXPECT_TRUE(subscription.poll(bus, sample));
    EXPECT_EQ(sample.angle, 1.0);
    EXPECT_FALSE(subscription.poll(bus, sample)) << "no new sample";

    bus.publish(Attitude{2.0});
    bus.publish(Attitude{3.0});
    bus.publish(Attitude{4.0});
    EXPECT_TRUE(subscription.poll(bus, sample));
    EXPECT_EQ(sample.angle, 4.0) << "latest-value semantics";
    EXPECT_EQ(subscription.missed(), 2U);
}

TEST(Bus, QueuedTopicIsFifoBoundedAndCountsDrops) {
    SimClock clock;
    TestBus bus{clock};
    EXPECT_TRUE(bus.send(Request{1}).ok());
    EXPECT_TRUE(bus.send(Request{2}).ok());
    EXPECT_TRUE(bus.send(Request{3}).ok());
    EXPECT_EQ(bus.send(Request{4}).error(), Error::kFull);
    EXPECT_EQ(bus.dropped<Request>(), 1U);
    EXPECT_EQ(bus.queued<Request>(), 3U);
    EXPECT_EQ(bus.receive<Request>().value().id, 1);
    EXPECT_EQ(bus.receive<Request>().value().id, 2);
    EXPECT_EQ(bus.receive<Request>().value().id, 3);
    EXPECT_EQ(bus.receive<Request>().error(), Error::kEmpty);
}
