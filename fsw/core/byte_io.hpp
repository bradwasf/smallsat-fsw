#pragma once

#include <bit>
#include <cstddef>
#include <cstdint>
#include <span>

namespace fsw {

class ByteWriter {
public:
    constexpr explicit ByteWriter(std::span<std::uint8_t> buffer) : buffer_(buffer) {}

    constexpr void put_u8(std::uint8_t value) {
        if (!reserve(1)) {
            return;
        }
        buffer_[size_++] = value;
    }
    constexpr void put_u16(std::uint16_t value) { put_be(value, 2); }
    constexpr void put_u32(std::uint32_t value) { put_be(value, 4); }
    constexpr void put_u64(std::uint64_t value) { put_be(value, 8); }
    constexpr void put_i8(std::int8_t value) { put_u8(static_cast<std::uint8_t>(value)); }
    constexpr void put_i16(std::int16_t value) { put_u16(static_cast<std::uint16_t>(value)); }
    constexpr void put_i32(std::int32_t value) { put_u32(static_cast<std::uint32_t>(value)); }
    constexpr void put_i64(std::int64_t value) { put_u64(static_cast<std::uint64_t>(value)); }
    constexpr void put_f32(float value) { put_u32(std::bit_cast<std::uint32_t>(value)); }
    constexpr void put_f64(double value) { put_u64(std::bit_cast<std::uint64_t>(value)); }

    constexpr void put_bytes(std::span<const std::uint8_t> bytes) {
        if (!reserve(bytes.size())) {
            return;
        }
        for (const std::uint8_t byte : bytes) {
            buffer_[size_++] = byte;
        }
    }

    [[nodiscard]] constexpr bool ok() const { return ok_; }
    [[nodiscard]] constexpr std::size_t size() const { return size_; }
    [[nodiscard]] constexpr std::size_t remaining() const { return buffer_.size() - size_; }
    [[nodiscard]] constexpr std::span<const std::uint8_t> written() const { return buffer_.first(size_); }

private:
    constexpr bool reserve(std::size_t count) {
        if (!ok_ || count > remaining()) {
            ok_ = false;
            return false;
        }
        return true;
    }

    constexpr void put_be(std::uint64_t value, std::size_t width) {
        if (!reserve(width)) {
            return;
        }
        for (std::size_t i = 0; i < width; ++i) {
            const std::size_t shift = 8U * (width - 1U - i);
            buffer_[size_++] = static_cast<std::uint8_t>((value >> shift) & 0xFFU);
        }
    }

    std::span<std::uint8_t> buffer_;
    std::size_t size_{0};
    bool ok_{true};
};

class ByteReader {
public:
    constexpr explicit ByteReader(std::span<const std::uint8_t> buffer) : buffer_(buffer) {}

    [[nodiscard]] constexpr std::uint8_t get_u8() { return static_cast<std::uint8_t>(get_be(1)); }
    [[nodiscard]] constexpr std::uint16_t get_u16() { return static_cast<std::uint16_t>(get_be(2)); }
    [[nodiscard]] constexpr std::uint32_t get_u32() { return static_cast<std::uint32_t>(get_be(4)); }
    [[nodiscard]] constexpr std::uint64_t get_u64() { return get_be(8); }
    [[nodiscard]] constexpr std::int8_t get_i8() { return static_cast<std::int8_t>(get_u8()); }
    [[nodiscard]] constexpr std::int16_t get_i16() { return static_cast<std::int16_t>(get_u16()); }
    [[nodiscard]] constexpr std::int32_t get_i32() { return static_cast<std::int32_t>(get_u32()); }
    [[nodiscard]] constexpr std::int64_t get_i64() { return static_cast<std::int64_t>(get_u64()); }
    [[nodiscard]] constexpr float get_f32() { return std::bit_cast<float>(get_u32()); }
    [[nodiscard]] constexpr double get_f64() { return std::bit_cast<double>(get_u64()); }

    [[nodiscard]] constexpr std::span<const std::uint8_t> get_bytes(std::size_t count) {
        if (!ok_ || count > remaining()) {
            ok_ = false;
            return {};
        }
        const auto view = buffer_.subspan(position_, count);
        position_ += count;
        return view;
    }

    [[nodiscard]] constexpr bool ok() const { return ok_; }
    [[nodiscard]] constexpr std::size_t position() const { return position_; }
    [[nodiscard]] constexpr std::size_t remaining() const { return buffer_.size() - position_; }

private:
    constexpr std::uint64_t get_be(std::size_t width) {
        if (!ok_ || width > remaining()) {
            ok_ = false;
            return 0;
        }
        std::uint64_t value = 0;
        for (std::size_t i = 0; i < width; ++i) {
            value = (value << 8U) | buffer_[position_++];
        }
        return value;
    }

    std::span<const std::uint8_t> buffer_;
    std::size_t position_{0};
    bool ok_{true};
};

}
