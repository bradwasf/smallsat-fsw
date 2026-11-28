#include "fsw/params/param_table.hpp"

#include <cmath>

#include "fsw/core/byte_io.hpp"
#include "fsw/core/crc.hpp"
#include "fsw/dict/enums.hpp"

namespace fsw {

namespace {

[[nodiscard]] double raw_to_double(dict::ParamType type, std::uint32_t raw) {
    switch (type) {
        case dict::ParamType::kF32:
            return static_cast<double>(std::bit_cast<float>(raw));
        case dict::ParamType::kU32:
            return static_cast<double>(raw);
        case dict::ParamType::kI32:
            return static_cast<double>(std::bit_cast<std::int32_t>(raw));
    }
    return 0.0;
}

[[nodiscard]] Result<std::uint32_t> double_to_raw(const dict::ParamDescriptor& descriptor, double value) {
    // NOLINTNEXTLINE(readability-simplify-boolean-expr)
    if (!(value >= descriptor.min && value <= descriptor.max)) {
        return Error::kOutOfRange;
    }
    switch (descriptor.type) {
        case dict::ParamType::kF32:
            return std::bit_cast<std::uint32_t>(static_cast<float>(value));
        case dict::ParamType::kU32:
            if (value != std::floor(value)) {
                return Error::kInvalidArgument;
            }
            return static_cast<std::uint32_t>(value);
        case dict::ParamType::kI32:
            if (value != std::floor(value)) {
                return Error::kInvalidArgument;
            }
            return std::bit_cast<std::uint32_t>(static_cast<std::int32_t>(value));
    }
    return Error::kInvalidArgument;
}

}

Result<double> ParamTable::get_as_double(std::uint16_t id) const {
    if (id >= dict::kParamCount) {
        return Error::kNotFound;
    }
    return raw_to_double(dict::kParams[id].type, raw_[id]);
}

Status ParamTable::set_from_double(std::uint16_t id, double value) {
    if (id >= dict::kParamCount) {
        return Error::kNotFound;
    }
    const Result<std::uint32_t> raw = double_to_raw(dict::kParams[id], value);
    if (!raw.ok()) {
        return raw.error();
    }
    raw_[id] = raw.value();
    return kOk;
}

void ParamTable::reset_to_defaults() {
    for (std::size_t i = 0; i < dict::kParamCount; ++i) {
        raw_[i] = double_to_raw(dict::kParams[i], dict::kParams[i].default_value).value();
    }
}

std::uint32_t ParamTable::crc() const {
    std::uint32_t crc = 0;
    for (const std::uint32_t raw : raw_) {
        const std::array<std::uint8_t, 4> bytes{
            static_cast<std::uint8_t>(raw >> 24U), static_cast<std::uint8_t>((raw >> 16U) & 0xFFU),
            static_cast<std::uint8_t>((raw >> 8U) & 0xFFU), static_cast<std::uint8_t>(raw & 0xFFU)};
        crc = crc32(bytes, crc);
    }
    return crc;
}

void ParamTable::serialize_image(std::span<std::uint8_t, kImageSize> out) const {
    ByteWriter writer{out};
    writer.put_u32(kImageMagic);
    writer.put_u32(dict::kDictionaryCrc);
    writer.put_u16(static_cast<std::uint16_t>(dict::kParamCount));
    writer.put_u16(0);
    for (const std::uint32_t raw : raw_) {
        writer.put_u32(raw);
    }
    writer.put_u32(crc32(writer.written()));
}

Status ParamTable::load_image(std::span<const std::uint8_t> image) {
    if (image.size() != kImageSize) {
        return Error::kTruncated;
    }
    const std::size_t body_size = kImageSize - 4;
    ByteReader reader{image};
    const std::uint32_t magic = reader.get_u32();
    const std::uint32_t dictionary_crc = reader.get_u32();
    const std::uint16_t count = reader.get_u16();
    static_cast<void>(reader.get_u16());
    if (magic != kImageMagic) {
        return Error::kMalformed;
    }
    ByteReader trailer{image.subspan(body_size)};
    if (trailer.get_u32() != crc32(image.first(body_size))) {
        return Error::kCrcMismatch;
    }
    if (dictionary_crc != dict::kDictionaryCrc || count != dict::kParamCount) {
        return Error::kNotFound;
    }

    std::array<std::uint32_t, dict::kParamCount> candidate{};
    for (std::size_t i = 0; i < dict::kParamCount; ++i) {
        candidate[i] = reader.get_u32();
        const double value = raw_to_double(dict::kParams[i].type, candidate[i]);
        // NOLINTNEXTLINE(readability-simplify-boolean-expr)
        if (!(value >= dict::kParams[i].min && value <= dict::kParams[i].max)) {
            return Error::kOutOfRange;
        }
    }
    raw_ = candidate;
    return kOk;
}

}
