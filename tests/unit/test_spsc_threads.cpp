#include <gtest/gtest.h>

#include <array>
#include <atomic>
#include <cstdint>
#include <thread>

#include "fsw/comms/link.hpp"
#include "fsw/core/spsc_queue.hpp"

using namespace fsw;

TEST(SpscQueueThreads, EveryItemArrivesOnceInOrder) {
    constexpr std::uint64_t kItems = 2'000'000;
    SpscQueue<std::uint64_t, 64> queue;
    std::atomic<bool> start{false};

    std::thread producer([&] {
        while (!start.load()) {
        }
        for (std::uint64_t i = 0; i < kItems;) {
            if (queue.push(i).ok()) {
                ++i;
            }
        }
    });

    std::uint64_t expected = 0;
    std::uint64_t out_of_order = 0;
    start.store(true);
    while (expected < kItems) {
        const auto item = queue.pop();
        if (!item.ok()) {
            continue;
        }
        if (item.value() != expected) {
            ++out_of_order;
        }
        ++expected;
    }
    producer.join();

    EXPECT_EQ(out_of_order, 0U);
    EXPECT_EQ(queue.pop().error(), Error::kEmpty);
}

TEST(SpscQueueThreads, MultiWordPayloadIsNeverTorn) {
    struct Sample {
        std::uint64_t a;
        std::uint64_t b;
    };
    constexpr std::uint64_t kItems = 500'000;
    SpscQueue<Sample, 8> queue;

    std::thread producer([&] {
        for (std::uint64_t i = 0; i < kItems;) {
            if (queue.push(Sample{i, ~i}).ok()) {
                ++i;
            }
        }
    });

    std::uint64_t received = 0;
    std::uint64_t torn = 0;
    while (received < kItems) {
        const auto item = queue.pop();
        if (item.ok()) {
            if (item.value().b != ~item.value().a) {
                ++torn;
            }
            ++received;
        }
    }
    producer.join();
    EXPECT_EQ(torn, 0U);
}

TEST(LoopbackLinkThreads, ByteStreamSurvivesConcurrentUse) {
    constexpr std::size_t kBytes = 1'000'000;
    LoopbackLink<256> link;

    std::thread flight([&] {
        std::size_t sent = 0;
        while (sent < kBytes) {
            std::array<std::uint8_t, 7> chunk{};
            for (std::size_t i = 0; i < chunk.size(); ++i) {
                chunk[i] = static_cast<std::uint8_t>((sent + i) & 0xFFU);
            }
            if (link.send(chunk).ok()) {
                sent += chunk.size();
            }
        }
    });

    std::size_t received = 0;
    std::size_t errors = 0;
    std::array<std::uint8_t, 64> buffer{};
    while (received < kBytes) {
        const std::size_t count = link.ground_receive(buffer);
        for (std::size_t i = 0; i < count; ++i) {
            if (buffer[i] != static_cast<std::uint8_t>((received + i) & 0xFFU)) {
                ++errors;
            }
        }
        received += count;
    }
    flight.join();
    EXPECT_EQ(errors, 0U);
}
