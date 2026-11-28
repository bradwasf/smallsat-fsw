#pragma once

#include <cstdint>

#include "fsw/core/math.hpp"

namespace fsw::gnc {

inline constexpr double kGeomagReferenceRadiusM = 6371.2e3;
inline constexpr std::uint32_t kGeomagMaxDegree = 3;

[[nodiscard]] Vec3 geomagnetic_field_ecef(const Vec3& r_ecef_m, std::uint32_t degree);

}
