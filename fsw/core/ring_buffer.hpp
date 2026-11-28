#pragma once

#include <array>
#include <cstddef>
#include <type_traits>

#include "fsw/core/result.hpp"

namespace fsw {

template <typename T, std::size_t N>
class RingBuffer {
    static_assert(std::is_trivially_destructible_v<T>);
    static_assert(N > 0);

public:
    constexpr RingBuffer() = default;

    [[nodiscard]] constexpr std::size_t size() const { return size_; }
    [[nodiscard]] static constexpr std::size_t capacity() { return N; }
    [[nodiscard]] constexpr bool empty() const { return size_ == 0; }
    [[nodiscard]] constexpr bool full() const { return size_ == N; }

    [[nodiscard]] constexpr Status push(const T& value) {
        if (full()) {
            return Error::kFull;
        }
        data_[wrap(head_ + size_)] = value;
        ++size_;
        return kOk;
    }

    constexpr bool push_overwrite(const T& value) {
        if (full()) {
            data_[head_] = value;
            head_ = wrap(head_ + 1);
            return true;
        }
        data_[wrap(head_ + size_)] = value;
        ++size_;
        return false;
    }

    [[nodiscard]] constexpr Result<T> pop() {
        if (empty()) {
            return Error::kEmpty;
        }
        const T value = data_[head_];
        head_ = wrap(head_ + 1);
        --size_;
        return value;
    }

    [[nodiscard]] constexpr Result<T> peek(std::size_t offset = 0) const {
        if (offset >= size_) {
            return Error::kOutOfRange;
        }
        return data_[wrap(head_ + offset)];
    }

    constexpr void clear() {
        head_ = 0;
        size_ = 0;
    }

private:
    [[nodiscard]] static constexpr std::size_t wrap(std::size_t index) { return index >= N ? index - N : index; }

    std::array<T, N> data_{};
    std::size_t head_{0};
    std::size_t size_{0};
};

}
