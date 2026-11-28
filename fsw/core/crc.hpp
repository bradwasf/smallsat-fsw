#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace fsw {

namespace detail {

constexpr std::array<std::uint16_t, 256> make_crc16_table() {
    std::array<std::uint16_t, 256> table{};
    for (std::uint32_t i = 0; i < 256; ++i) {
        std::uint32_t crc = i << 8U;
        for (int bit = 0; bit < 8; ++bit) {
            crc = ((crc & 0x8000U) != 0U) ? ((crc << 1U) ^ 0x1021U) : (crc << 1U);
        }
        table[i] = static_cast<std::uint16_t>(crc & 0xFFFFU);
    }
    return table;
}

constexpr std::array<std::uint32_t, 256> make_crc32_table() {
    std::array<std::uint32_t, 256> table{};
    for (std::uint32_t i = 0; i < 256; ++i) {
        std::uint32_t crc = i;
        for (int bit = 0; bit < 8; ++bit) {
            crc = ((crc & 1U) != 0U) ? ((crc >> 1U) ^ 0xEDB88320U) : (crc >> 1U);
        }
        table[i] = crc;
    }
    return table;
}

inline constexpr auto kCrc16Table = make_crc16_table();
inline constexpr auto kCrc32Table = make_crc32_table();

}

inline constexpr std::uint16_t kCrc16Init = 0xFFFFU;

[[nodiscard]] constexpr std::uint16_t crc16_ccitt(std::span<const std::uint8_t> data, std::uint16_t seed = kCrc16Init) {
    std::uint32_t crc = seed;
    for (const std::uint8_t byte : data) {
        const std::uint32_t index = ((crc >> 8U) ^ byte) & 0xFFU;
        crc = ((crc << 8U) ^ detail::kCrc16Table[index]) & 0xFFFFU;
    }
    return static_cast<std::uint16_t>(crc);
}

[[nodiscard]] constexpr std::uint32_t crc32(std::span<const std::uint8_t> data, std::uint32_t seed = 0U) {
    std::uint32_t crc = ~seed;
    for (const std::uint8_t byte : data) {
        crc = (crc >> 8U) ^ detail::kCrc32Table[(crc ^ byte) & 0xFFU];
    }
    return ~crc;
}

}
