#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "fsw/core/crc.hpp"

using namespace fsw;

namespace {
std::vector<std::uint8_t> bytes(std::string_view text) {
    return {text.begin(), text.end()};
}
}

TEST(Crc, Crc16CcittFalseCheckValue) {
    EXPECT_EQ(crc16_ccitt(bytes("123456789")), 0x29B1);
}

TEST(Crc, Crc32IsoHdlcCheckValue) {
    EXPECT_EQ(crc32(bytes("123456789")), 0xCBF43926U);
}

TEST(Crc, EmptyInput) {
    EXPECT_EQ(crc16_ccitt({}), 0xFFFF);
    EXPECT_EQ(crc32({}), 0U);
}

TEST(Crc, IncrementalMatchesOneShot) {
    const auto data = bytes("The quick brown fox jumps over the lazy dog");
    const std::span<const std::uint8_t> all{data};
    for (std::size_t split = 0; split <= data.size(); ++split) {
        EXPECT_EQ(crc16_ccitt(all.subspan(split), crc16_ccitt(all.first(split))), crc16_ccitt(all));
        EXPECT_EQ(crc32(all.subspan(split), crc32(all.first(split))), crc32(all));
    }
}

TEST(Crc, DetectsEverySingleBitError) {
    std::array<std::uint8_t, 24> data{};
    for (std::size_t i = 0; i < data.size(); ++i) {
        data[i] = static_cast<std::uint8_t>(i * 37U + 11U);
    }
    const std::uint16_t good16 = crc16_ccitt(data);
    const std::uint32_t good32 = crc32(data);
    for (std::size_t bit = 0; bit < data.size() * 8; ++bit) {
        data[bit / 8] ^= static_cast<std::uint8_t>(1U << (bit % 8));
        EXPECT_NE(crc16_ccitt(data), good16);
        EXPECT_NE(crc32(data), good32);
        data[bit / 8] ^= static_cast<std::uint8_t>(1U << (bit % 8));
    }
}

TEST(Crc, ComputableAtCompileTime) {
    constexpr std::array<std::uint8_t, 9> digits{'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    static_assert(crc16_ccitt(digits) == 0x29B1);
    static_assert(crc32(digits) == 0xCBF43926U);
}
