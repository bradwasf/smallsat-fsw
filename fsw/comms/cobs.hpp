#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

#include "fsw/core/result.hpp"

namespace fsw {

inline constexpr std::uint8_t kCobsDelimiter = 0x00;

[[nodiscard]] constexpr std::size_t cobs_max_encoded_size(std::size_t size) {
    return size + size / 254U + 1U;
}

[[nodiscard]] Result<std::size_t> cobs_encode(std::span<const std::uint8_t> input, std::span<std::uint8_t> output);

[[nodiscard]] Result<std::size_t> cobs_decode(std::span<const std::uint8_t> input, std::span<std::uint8_t> output);

template <std::size_t MaxPacketSize>
class CobsDeframer {
public:
    [[nodiscard]] bool push(std::uint8_t byte) {
        if (byte != kCobsDelimiter) {
            if (fill_ < buffer_.size()) {
                buffer_[fill_++] = byte;
            } else {
                overflow_ = true;
            }
            return false;
        }
        const std::size_t encoded_size = fill_;
        const bool overflow = overflow_;
        fill_ = 0;
        overflow_ = false;
        if (encoded_size == 0 && !overflow) {
            return false;
        }
        if (overflow) {
            ++frame_errors_;
            return false;
        }
        const Result<std::size_t> decoded = cobs_decode(std::span{buffer_}.first(encoded_size), std::span{buffer_});
        if (!decoded.ok() || decoded.value() == 0) {
            ++frame_errors_;
            return false;
        }
        frame_size_ = decoded.value();
        ++frames_;
        return true;
    }

    [[nodiscard]] std::span<const std::uint8_t> frame() const { return std::span{buffer_}.first(frame_size_); }

    [[nodiscard]] std::uint32_t frames() const { return frames_; }
    [[nodiscard]] std::uint32_t frame_errors() const { return frame_errors_; }

private:
    std::array<std::uint8_t, MaxPacketSize + MaxPacketSize / 254U + 1U> buffer_{};
    std::size_t fill_{0};
    std::size_t frame_size_{0};
    std::uint32_t frames_{0};
    std::uint32_t frame_errors_{0};
    bool overflow_{false};
};

}
