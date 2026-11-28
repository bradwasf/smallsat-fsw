#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <limits>

#include "fsw/core/byte_io.hpp"

using namespace fsw;

TEST(ByteIo, BigEndianLayout) {
    std::array<std::uint8_t, 16> buffer{};
    ByteWriter writer{buffer};
    writer.put_u16(0x1234);
    writer.put_u32(0xDEADBEEF);
    writer.put_u8(0x7F);
    ASSERT_TRUE(writer.ok());
    EXPECT_EQ(writer.size(), 7U);
    const std::array<std::uint8_t, 7> expected{0x12, 0x34, 0xDE, 0xAD, 0xBE, 0xEF, 0x7F};
    for (std::size_t i = 0; i < expected.size(); ++i) {
        EXPECT_EQ(buffer[i], expected[i]);
    }
}

TEST(ByteIo, FloatsUseIeee754BigEndian) {
    std::array<std::uint8_t, 12> buffer{};
    ByteWriter writer{buffer};
    writer.put_f32(1.0F);
    writer.put_f64(-2.0);
    EXPECT_EQ(buffer[0], 0x3F);
    EXPECT_EQ(buffer[1], 0x80);
    EXPECT_EQ(buffer[4], 0xC0);
    EXPECT_EQ(buffer[5], 0x00);
}

TEST(ByteIo, RoundTripAllTypes) {
    std::array<std::uint8_t, 64> buffer{};
    ByteWriter writer{buffer};
    writer.put_u8(200);
    writer.put_i8(-100);
    writer.put_u16(60000);
    writer.put_i16(-30000);
    writer.put_u32(4000000000U);
    writer.put_i32(-2000000000);
    writer.put_u64(0xFEDCBA9876543210ULL);
    writer.put_i64(std::numeric_limits<std::int64_t>::min());
    writer.put_f32(3.14159F);
    writer.put_f64(-2.718281828459045);
    ASSERT_TRUE(writer.ok());

    ByteReader reader{writer.written()};
    EXPECT_EQ(reader.get_u8(), 200);
    EXPECT_EQ(reader.get_i8(), -100);
    EXPECT_EQ(reader.get_u16(), 60000);
    EXPECT_EQ(reader.get_i16(), -30000);
    EXPECT_EQ(reader.get_u32(), 4000000000U);
    EXPECT_EQ(reader.get_i32(), -2000000000);
    EXPECT_EQ(reader.get_u64(), 0xFEDCBA9876543210ULL);
    EXPECT_EQ(reader.get_i64(), std::numeric_limits<std::int64_t>::min());
    EXPECT_EQ(reader.get_f32(), 3.14159F);
    EXPECT_EQ(reader.get_f64(), -2.718281828459045);
    EXPECT_TRUE(reader.ok());
    EXPECT_EQ(reader.remaining(), 0U);
}

TEST(ByteIo, WriterOverflowIsStickyAndNeverWritesPastEnd) {
    std::array<std::uint8_t, 5> buffer{0, 0, 0, 0, 0xEE};
    ByteWriter writer{std::span{buffer}.first(4)};
    writer.put_u16(0x0102);
    writer.put_u32(0x03040506);
    EXPECT_FALSE(writer.ok());
    writer.put_u8(0x99);
    EXPECT_FALSE(writer.ok());
    EXPECT_EQ(writer.size(), 2U);
    EXPECT_EQ(buffer[2], 0);
    EXPECT_EQ(buffer[4], 0xEE);
}

TEST(ByteIo, ReaderUnderrunIsStickyAndReturnsZero) {
    const std::array<std::uint8_t, 3> buffer{1, 2, 3};
    ByteReader reader{buffer};
    EXPECT_EQ(reader.get_u16(), 0x0102);
    EXPECT_EQ(reader.get_u32(), 0U);
    EXPECT_FALSE(reader.ok());
    EXPECT_EQ(reader.get_u8(), 0U);
    EXPECT_TRUE(reader.get_bytes(1).empty());
}

TEST(ByteIo, ConstexprRoundTrip) {
    constexpr auto value = [] {
        std::array<std::uint8_t, 8> buffer{};
        ByteWriter writer{buffer};
        writer.put_u32(0xCAFEF00D);
        ByteReader reader{writer.written()};
        return reader.get_u32();
    }();
    static_assert(value == 0xCAFEF00D);
}
