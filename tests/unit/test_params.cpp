#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

#include "fsw/core/byte_io.hpp"
#include "fsw/core/crc.hpp"
#include "fsw/params/param_table.hpp"

using namespace fsw;
namespace param = fsw::dict::param;

TEST(ParamTable, StartsWithDictionaryDefaults) {
    const ParamTable table;
    for (std::uint16_t id = 0; id < dict::kParamCount; ++id) {
        const double value = table.get_as_double(id).value();
        const auto& descriptor = dict::kParams[id];
        if (descriptor.type == dict::ParamType::kF32) {
            EXPECT_FLOAT_EQ(static_cast<float>(value), static_cast<float>(descriptor.default_value)) << id;
        } else {
            EXPECT_EQ(value, descriptor.default_value) << id;
        }
    }
    EXPECT_EQ(table.get(param::kDumpEnable), 1U);
    EXPECT_FLOAT_EQ(table.get(param::kDetumbleExitRateDps), 0.4F);
}

TEST(ParamTable, SetValidatesRangeTypeAndId) {
    ParamTable table;
    EXPECT_TRUE(table.set_from_double(param::kBdotGain.id, 5.0e4).ok());
    EXPECT_FLOAT_EQ(table.get(param::kBdotGain), 5.0e4F);

    EXPECT_EQ(table.set_from_double(param::kBdotGain.id, -1.0).error(), Error::kOutOfRange);
    EXPECT_EQ(table.set_from_double(param::kBdotGain.id, 1.0e9).error(), Error::kOutOfRange);
    EXPECT_EQ(table.set_from_double(param::kBdotGain.id, std::numeric_limits<double>::quiet_NaN()).error(),
              Error::kOutOfRange);
    EXPECT_EQ(table.set_from_double(param::kDumpEnable.id, 0.5).error(), Error::kInvalidArgument);
    EXPECT_EQ(table.set_from_double(param::kDumpEnable.id, 2.0).error(), Error::kOutOfRange);
    EXPECT_EQ(table.set_from_double(9999, 1.0).error(), Error::kNotFound);
    EXPECT_EQ(table.get_as_double(9999).error(), Error::kNotFound);

    EXPECT_FLOAT_EQ(table.get(param::kBdotGain), 5.0e4F) << "failed sets leave the table unchanged";
    EXPECT_EQ(table.get(param::kDumpEnable), 1U);
}

TEST(ParamTable, EveryParameterAcceptsItsLimitsAndRejectsBeyond) {
    for (std::uint16_t id = 0; id < dict::kParamCount; ++id) {
        ParamTable table;
        const auto& d = dict::kParams[id];
        EXPECT_TRUE(table.set_from_double(id, d.min).ok()) << id;
        EXPECT_TRUE(table.set_from_double(id, d.max).ok()) << id;
        const double step = std::max(1.0, std::fabs(d.max) * 1e-3);
        EXPECT_EQ(table.set_from_double(id, d.max + step).error(), Error::kOutOfRange) << id;
        EXPECT_EQ(table.set_from_double(id, d.min - step).error(), Error::kOutOfRange) << id;
    }
}

TEST(ParamTable, ImageRoundTrip) {
    ParamTable source;
    ASSERT_TRUE(source.set_from_double(param::kBdotGain.id, 1.25e5).ok());
    ASSERT_TRUE(source.set_from_double(param::kDumpEnable.id, 0.0).ok());
    std::array<std::uint8_t, ParamTable::kImageSize> image{};
    source.serialize_image(image);

    ParamTable loaded;
    EXPECT_NE(loaded.crc(), source.crc());
    ASSERT_TRUE(loaded.load_image(image).ok());
    EXPECT_EQ(loaded.crc(), source.crc());
    EXPECT_FLOAT_EQ(loaded.get(param::kBdotGain), 1.25e5F);
    EXPECT_EQ(loaded.get(param::kDumpEnable), 0U);
}

TEST(ParamTable, CorruptedImageIsRejectedForEverySingleBitFlip) {
    ParamTable source;
    ASSERT_TRUE(source.set_from_double(param::kPointDamping.id, 0.5).ok());
    std::array<std::uint8_t, ParamTable::kImageSize> image{};
    source.serialize_image(image);

    ParamTable table;
    const std::uint32_t crc_before = table.crc();
    for (std::size_t bit = 0; bit < image.size() * 8; ++bit) {
        auto corrupted = image;
        corrupted[bit / 8] ^= static_cast<std::uint8_t>(1U << (bit % 8));
        EXPECT_FALSE(table.load_image(corrupted).ok()) << "bit " << bit;
    }
    EXPECT_EQ(table.crc(), crc_before) << "rejected images must not modify the table";
}

TEST(ParamTable, RejectsWrongSizeMagicAndOutOfRangeContent) {
    ParamTable source;
    std::array<std::uint8_t, ParamTable::kImageSize> image{};
    source.serialize_image(image);
    ParamTable table;

    EXPECT_EQ(table.load_image(std::span{image}.first(image.size() - 1)).error(), Error::kTruncated);

    auto bad_magic = image;
    bad_magic[0] ^= 0xFF;
    EXPECT_EQ(table.load_image(bad_magic).error(), Error::kMalformed);

    auto bad_value = image;
    ByteWriter value{std::span{bad_value}.subspan(ParamTable::kImageHeaderSize, 4)};
    value.put_f32(-5.0F);
    ByteWriter crc{std::span{bad_value}.subspan(ParamTable::kImageSize - 4)};
    crc.put_u32(crc32(std::span{bad_value}.first(ParamTable::kImageSize - 4)));
    EXPECT_EQ(table.load_image(bad_value).error(), Error::kOutOfRange);
}

TEST(ParamTable, CrcTracksContent) {
    ParamTable table;
    const std::uint32_t before = table.crc();
    ASSERT_TRUE(table.set_from_double(param::kSunDamping.id, 2.0).ok());
    EXPECT_NE(table.crc(), before);
    table.reset_to_defaults();
    EXPECT_EQ(table.crc(), before);
}
