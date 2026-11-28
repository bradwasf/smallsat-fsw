#include <gtest/gtest.h>

#include <set>

#include "fsw/core/block_pool.hpp"
#include "fsw/core/ring_buffer.hpp"
#include "fsw/core/spsc_queue.hpp"
#include "fsw/core/static_vector.hpp"

using namespace fsw;

TEST(StaticVector, PushPopAndCapacity) {
    StaticVector<int, 3> v;
    EXPECT_TRUE(v.empty());
    EXPECT_TRUE(v.push_back(1).ok());
    EXPECT_TRUE(v.push_back(2).ok());
    EXPECT_TRUE(v.push_back(3).ok());
    EXPECT_TRUE(v.full());
    EXPECT_EQ(v.push_back(4).error(), Error::kFull);
    EXPECT_EQ(v.size(), 3U);
    EXPECT_EQ(v[1], 2);
    EXPECT_TRUE(v.pop_back().ok());
    EXPECT_EQ(v.size(), 2U);
    v.clear();
    EXPECT_EQ(v.pop_back().error(), Error::kEmpty);
}

TEST(StaticVector, EraseKeepsOrder) {
    StaticVector<int, 5> v;
    for (int i = 0; i < 5; ++i) {
        ASSERT_TRUE(v.push_back(i).ok());
    }
    EXPECT_TRUE(v.erase(1).ok());
    EXPECT_EQ(v.size(), 4U);
    EXPECT_EQ(v[0], 0);
    EXPECT_EQ(v[1], 2);
    EXPECT_EQ(v[3], 4);
    EXPECT_EQ(v.erase(4).error(), Error::kOutOfRange);
    EXPECT_EQ(v.at(9).error(), Error::kOutOfRange);
    EXPECT_EQ(v.at(0).value(), 0);
}

TEST(StaticVector, UsableInConstantExpressions) {
    constexpr auto sum = [] {
        StaticVector<int, 4> v;
        static_cast<void>(v.push_back(1));
        static_cast<void>(v.push_back(2));
        static_cast<void>(v.push_back(3));
        int total = 0;
        for (const int x : v) {
            total += x;
        }
        return total;
    }();
    static_assert(sum == 6);
    EXPECT_EQ(sum, 6);
}

TEST(RingBuffer, FifoOrderAcrossWrap) {
    RingBuffer<int, 4> ring;
    for (int round = 0; round < 10; ++round) {
        EXPECT_TRUE(ring.push(round * 2).ok());
        EXPECT_TRUE(ring.push(round * 2 + 1).ok());
        EXPECT_EQ(ring.pop().value(), round * 2);
        EXPECT_EQ(ring.pop().value(), round * 2 + 1);
    }
    EXPECT_TRUE(ring.empty());
    EXPECT_EQ(ring.pop().error(), Error::kEmpty);
}

TEST(RingBuffer, PushRejectsWhenFullAndKeepsOldest) {
    RingBuffer<int, 3> ring;
    for (int i = 0; i < 3; ++i) {
        EXPECT_TRUE(ring.push(i).ok());
    }
    EXPECT_EQ(ring.push(99).error(), Error::kFull);
    EXPECT_EQ(ring.peek().value(), 0);
    EXPECT_EQ(ring.peek(2).value(), 2);
    EXPECT_EQ(ring.peek(3).error(), Error::kOutOfRange);
}

TEST(RingBuffer, PushOverwriteKeepsNewest) {
    RingBuffer<int, 3> ring;
    for (int i = 0; i < 3; ++i) {
        EXPECT_FALSE(ring.push_overwrite(i));
    }
    EXPECT_TRUE(ring.push_overwrite(3));
    EXPECT_TRUE(ring.push_overwrite(4));
    EXPECT_EQ(ring.size(), 3U);
    EXPECT_EQ(ring.pop().value(), 2);
    EXPECT_EQ(ring.pop().value(), 3);
    EXPECT_EQ(ring.pop().value(), 4);
}

TEST(SpscQueue, SingleThreadSemantics) {
    SpscQueue<int, 3> queue;
    EXPECT_EQ(queue.pop().error(), Error::kEmpty);
    EXPECT_TRUE(queue.push(1).ok());
    EXPECT_TRUE(queue.push(2).ok());
    EXPECT_TRUE(queue.push(3).ok());
    EXPECT_EQ(queue.push(4).error(), Error::kFull);
    EXPECT_EQ(queue.size_approx(), 3U);
    EXPECT_EQ(queue.pop().value(), 1);
    EXPECT_TRUE(queue.push(4).ok());
    EXPECT_EQ(queue.pop().value(), 2);
    EXPECT_EQ(queue.pop().value(), 3);
    EXPECT_EQ(queue.pop().value(), 4);
    EXPECT_EQ(queue.size_approx(), 0U);
}

TEST(BlockPool, AcquireUntilExhaustedThenReuse) {
    BlockPool<16, 4> pool;
    std::set<std::uint16_t> handles;
    for (int i = 0; i < 4; ++i) {
        const auto handle = pool.acquire();
        ASSERT_TRUE(handle.ok());
        handles.insert(handle.value());
    }
    EXPECT_EQ(handles.size(), 4U) << "handles must be distinct";
    EXPECT_EQ(pool.acquire().error(), Error::kFull);
    EXPECT_EQ(pool.used(), 4U);
    EXPECT_EQ(pool.high_water(), 4U);

    EXPECT_TRUE(pool.release(2).ok());
    EXPECT_EQ(pool.available(), 1U);
    const auto again = pool.acquire();
    ASSERT_TRUE(again.ok());
    EXPECT_EQ(again.value(), 2U);
}

TEST(BlockPool, RejectsDoubleReleaseAndBadHandle) {
    BlockPool<8, 2> pool;
    const auto handle = pool.acquire();
    ASSERT_TRUE(handle.ok());
    EXPECT_TRUE(pool.release(handle.value()).ok());
    EXPECT_EQ(pool.release(handle.value()).error(), Error::kInvalidArgument);
    EXPECT_EQ(pool.release(7).error(), Error::kOutOfRange);
    EXPECT_EQ(pool.used(), 0U);
}

TEST(BlockPool, BlocksDoNotOverlap) {
    BlockPool<8, 3> pool;
    const auto a = pool.acquire().value();
    const auto b = pool.acquire().value();
    for (auto& byte : pool.block(a)) {
        byte = 0xAA;
    }
    for (auto& byte : pool.block(b)) {
        byte = 0x55;
    }
    for (const auto byte : pool.block(a)) {
        EXPECT_EQ(byte, 0xAA);
    }
}
