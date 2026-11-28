#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

#include "fsw/core/result.hpp"

namespace fsw {

template <std::size_t BlockSize, std::size_t BlockCount>
class BlockPool {
    static_assert(BlockSize > 0);
    static_assert(BlockCount > 0 && BlockCount < 0xFFFF);

public:
    using Handle = std::uint16_t;
    static constexpr Handle kInvalid = 0xFFFF;

    constexpr BlockPool() {
        for (std::size_t i = 0; i < BlockCount; ++i) {
            next_[i] = static_cast<Handle>(i + 1 < BlockCount ? i + 1 : kInvalid);
        }
    }

    [[nodiscard]] constexpr Result<Handle> acquire() {
        if (free_head_ == kInvalid) {
            return Error::kFull;
        }
        const Handle handle = free_head_;
        free_head_ = next_[handle];
        in_use_[handle] = true;
        ++used_;
        if (used_ > high_water_) {
            high_water_ = used_;
        }
        return handle;
    }

    constexpr Status release(Handle handle) {
        if (handle >= BlockCount) {
            return Error::kOutOfRange;
        }
        if (!in_use_[handle]) {
            return Error::kInvalidArgument;
        }
        in_use_[handle] = false;
        next_[handle] = free_head_;
        free_head_ = handle;
        --used_;
        return kOk;
    }

    [[nodiscard]] constexpr std::span<std::uint8_t, BlockSize> block(Handle handle) {
        return std::span<std::uint8_t, BlockSize>{storage_[handle]};
    }
    [[nodiscard]] constexpr std::span<const std::uint8_t, BlockSize> block(Handle handle) const {
        return std::span<const std::uint8_t, BlockSize>{storage_[handle]};
    }

    [[nodiscard]] constexpr std::size_t used() const { return used_; }
    [[nodiscard]] constexpr std::size_t available() const { return BlockCount - used_; }
    [[nodiscard]] constexpr std::size_t high_water() const { return high_water_; }
    [[nodiscard]] static constexpr std::size_t block_size() { return BlockSize; }
    [[nodiscard]] static constexpr std::size_t block_count() { return BlockCount; }

private:
    std::array<std::array<std::uint8_t, BlockSize>, BlockCount> storage_{};
    std::array<Handle, BlockCount> next_{};
    std::array<bool, BlockCount> in_use_{};
    Handle free_head_{0};
    std::size_t used_{0};
    std::size_t high_water_{0};
};

}
