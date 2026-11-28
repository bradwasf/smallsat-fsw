#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <type_traits>

#include "fsw/core/result.hpp"

namespace fsw {

template <typename T, std::size_t N>
class SpscQueue {
    static_assert(std::is_trivially_copyable_v<T>);
    static_assert(N > 0);

public:
    SpscQueue() = default;
    SpscQueue(const SpscQueue&) = delete;
    SpscQueue& operator=(const SpscQueue&) = delete;

    [[nodiscard]] static constexpr std::size_t capacity() { return N; }

    [[nodiscard]] Status push(const T& value) {
        const std::size_t tail = tail_.load(std::memory_order_relaxed);
        const std::size_t next = advance(tail);
        if (next == head_.load(std::memory_order_acquire)) {
            return Error::kFull;
        }
        slots_[tail] = value;
        tail_.store(next, std::memory_order_release);
        return kOk;
    }

    [[nodiscard]] Result<T> pop() {
        const std::size_t head = head_.load(std::memory_order_relaxed);
        if (head == tail_.load(std::memory_order_acquire)) {
            return Error::kEmpty;
        }
        const T value = slots_[head];
        head_.store(advance(head), std::memory_order_release);
        return value;
    }

    [[nodiscard]] std::size_t size_approx() const {
        const std::size_t head = head_.load(std::memory_order_acquire);
        const std::size_t tail = tail_.load(std::memory_order_acquire);
        return tail >= head ? tail - head : tail + kSlots - head;
    }

private:
    static constexpr std::size_t kSlots = N + 1;

    [[nodiscard]] static constexpr std::size_t advance(std::size_t index) {
        return index + 1 == kSlots ? 0 : index + 1;
    }

    std::array<T, kSlots> slots_{};
    alignas(64) std::atomic<std::size_t> head_{0};
    alignas(64) std::atomic<std::size_t> tail_{0};
};

}
