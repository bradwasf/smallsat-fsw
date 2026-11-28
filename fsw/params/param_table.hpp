#pragma once

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <span>

#include "fsw/core/result.hpp"
#include "fsw/dict/params.hpp"

namespace fsw {

class ParamTable {
public:
    static constexpr std::uint32_t kImageMagic = 0x50524D31U;
    static constexpr std::size_t kImageHeaderSize = 12;
    static constexpr std::size_t kImageSize = kImageHeaderSize + 4 * dict::kParamCount + 4;

    ParamTable() { reset_to_defaults(); }

    [[nodiscard]] float get(dict::ParamF32 handle) const { return std::bit_cast<float>(raw_[handle.id]); }
    [[nodiscard]] std::uint32_t get(dict::ParamU32 handle) const { return raw_[handle.id]; }
    [[nodiscard]] std::int32_t get(dict::ParamI32 handle) const { return std::bit_cast<std::int32_t>(raw_[handle.id]); }

    [[nodiscard]] Result<double> get_as_double(std::uint16_t id) const;

    [[nodiscard]] Status set_from_double(std::uint16_t id, double value);

    void reset_to_defaults();

    [[nodiscard]] std::uint32_t crc() const;

    void serialize_image(std::span<std::uint8_t, kImageSize> out) const;

    [[nodiscard]] Status load_image(std::span<const std::uint8_t> image);

private:
    std::array<std::uint32_t, dict::kParamCount> raw_{};
};

}
