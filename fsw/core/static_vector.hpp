#pragma once

#include <array>
#include <cstddef>
#include <type_traits>

#include "fsw/core/result.hpp"

namespace fsw {

template <typename T, std::size_t N>
class StaticVector {
    static_assert(std::is_trivially_destructible_v<T>);
    static_assert(N > 0);

public:
    using value_type = T;
    using iterator = T*;
    using const_iterator = const T*;

    constexpr StaticVector() = default;

    [[nodiscard]] constexpr std::size_t size() const { return size_; }
    [[nodiscard]] static constexpr std::size_t capacity() { return N; }
    [[nodiscard]] constexpr bool empty() const { return size_ == 0; }
    [[nodiscard]] constexpr bool full() const { return size_ == N; }

    [[nodiscard]] constexpr Status push_back(const T& value) {
        if (full()) {
            return Error::kFull;
        }
        data_[size_++] = value;
        return kOk;
    }

    constexpr Status pop_back() {
        if (empty()) {
            return Error::kEmpty;
        }
        --size_;
        return kOk;
    }

    constexpr Status erase(std::size_t index) {
        if (index >= size_) {
            return Error::kOutOfRange;
        }
        for (std::size_t i = index; i + 1 < size_; ++i) {
            data_[i] = data_[i + 1];
        }
        --size_;
        return kOk;
    }

    constexpr void clear() { size_ = 0; }

    [[nodiscard]] constexpr T& operator[](std::size_t index) { return data_[index]; }
    [[nodiscard]] constexpr const T& operator[](std::size_t index) const { return data_[index]; }

    [[nodiscard]] constexpr Result<T> at(std::size_t index) const {
        if (index >= size_) {
            return Error::kOutOfRange;
        }
        return data_[index];
    }

    [[nodiscard]] constexpr iterator begin() { return data_.data(); }
    [[nodiscard]] constexpr iterator end() { return data_.data() + size_; }
    [[nodiscard]] constexpr const_iterator begin() const { return data_.data(); }
    [[nodiscard]] constexpr const_iterator end() const { return data_.data() + size_; }
    [[nodiscard]] constexpr T* data() { return data_.data(); }
    [[nodiscard]] constexpr const T* data() const { return data_.data(); }

private:
    std::array<T, N> data_{};
    std::size_t size_{0};
};

}
