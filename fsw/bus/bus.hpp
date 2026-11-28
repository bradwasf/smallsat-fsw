#pragma once

#include <cstddef>
#include <cstdint>
#include <tuple>
#include <type_traits>

#include "fsw/core/clock.hpp"
#include "fsw/core/result.hpp"
#include "fsw/core/ring_buffer.hpp"

namespace fsw {

template <typename M>
struct TopicQueueDepth : std::integral_constant<std::size_t, 0> {};

namespace detail {

template <typename M>
struct LatestSlot {
    M value{};
    std::uint32_t generation{0};
    std::uint64_t stamp_us{0};
};

template <typename M>
struct QueueSlot {
    RingBuffer<M, TopicQueueDepth<M>::value == 0 ? 1 : TopicQueueDepth<M>::value> queue{};
    std::uint32_t dropped{0};
};

template <typename M>
using Slot = std::conditional_t<(TopicQueueDepth<M>::value > 0), QueueSlot<M>, LatestSlot<M>>;

}

template <typename... Messages>
class Bus {
    template <typename M>
    static constexpr bool kRegistered = (std::is_same_v<M, Messages> || ...);
    template <typename M>
    static constexpr bool kQueued = TopicQueueDepth<M>::value > 0;

public:
    explicit Bus(const Clock& clock) : clock_(clock) {}

    static constexpr std::size_t kTopicCount = sizeof...(Messages);

    template <typename M>
        requires(kRegistered<M> && !kQueued<M>)
    void publish(const M& message) {
        auto& slot = std::get<detail::LatestSlot<M>>(slots_);
        slot.value = message;
        slot.stamp_us = clock_.now_us();
        slot.generation = slot.generation == UINT32_MAX ? 1U : slot.generation + 1U;
    }

    template <typename M>
        requires(kRegistered<M> && !kQueued<M>)
    [[nodiscard]] const M& latest() const {
        return std::get<detail::LatestSlot<M>>(slots_).value;
    }

    template <typename M>
        requires(kRegistered<M> && !kQueued<M>)
    [[nodiscard]] std::uint32_t generation() const {
        return std::get<detail::LatestSlot<M>>(slots_).generation;
    }

    template <typename M>
        requires(kRegistered<M> && !kQueued<M>)
    [[nodiscard]] std::uint64_t age_us() const {
        return clock_.now_us() - std::get<detail::LatestSlot<M>>(slots_).stamp_us;
    }

    template <typename M>
        requires(kRegistered<M> && !kQueued<M>)
    [[nodiscard]] bool is_stale(std::uint64_t max_age_us) const {
        return generation<M>() == 0 || age_us<M>() > max_age_us;
    }

    template <typename M>
        requires(kRegistered<M> && kQueued<M>)
    [[nodiscard]] Status send(const M& message) {
        auto& slot = std::get<detail::QueueSlot<M>>(slots_);
        const Status status = slot.queue.push(message);
        if (!status.ok()) {
            ++slot.dropped;
        }
        return status;
    }

    template <typename M>
        requires(kRegistered<M> && kQueued<M>)
    [[nodiscard]] Result<M> receive() {
        return std::get<detail::QueueSlot<M>>(slots_).queue.pop();
    }

    template <typename M>
        requires(kRegistered<M> && kQueued<M>)
    [[nodiscard]] std::size_t queued() const {
        return std::get<detail::QueueSlot<M>>(slots_).queue.size();
    }

    template <typename M>
        requires(kRegistered<M> && kQueued<M>)
    [[nodiscard]] std::uint32_t dropped() const {
        return std::get<detail::QueueSlot<M>>(slots_).dropped;
    }

private:
    const Clock& clock_;
    std::tuple<detail::Slot<Messages>...> slots_{};
};

template <typename M>
class Subscription {
public:
    template <typename BusType>
    [[nodiscard]] bool poll(const BusType& bus, M& out) {
        const std::uint32_t generation = bus.template generation<M>();
        if (generation == seen_) {
            return false;
        }
        missed_ = seen_ == 0 ? 0U : generation - seen_ - 1U;
        seen_ = generation;
        out = bus.template latest<M>();
        return true;
    }

    [[nodiscard]] std::uint32_t missed() const { return missed_; }

private:
    std::uint32_t seen_{0};
    std::uint32_t missed_{0};
};

}
