#pragma once

#include <array>
#include <cstddef>

#include "fsw/core/math.hpp"

namespace fsw::gnc {

inline constexpr std::size_t kWheelCount = 4;
inline constexpr std::size_t kSunSensorCount = 6;
inline constexpr std::size_t kGyroCount = 2;

inline constexpr Vec3 kInertiaKgM2{0.13, 0.10, 0.05};

inline constexpr double kWheelInertiaKgM2 = 5.0e-5;
inline constexpr double kWheelMaxTorqueNm = 2.5e-3;
inline constexpr double kWheelMaxSpeedRps = 628.0;

inline constexpr double kMtqMaxDipoleAm2 = 0.2;

inline constexpr Vec3 kSunAxisBody{1.0, 0.0, 0.0};

inline constexpr double kPyramidCosElevation = 0.816496580927726;
inline constexpr double kPyramidSinElevation = 0.577350269189626;
inline constexpr double kHalfSqrt2 = 0.707106781186548;

inline constexpr std::array<Vec3, kWheelCount> kWheelAxesBody{{
    {kPyramidCosElevation * kHalfSqrt2, kPyramidCosElevation* kHalfSqrt2, kPyramidSinElevation},
    {-kPyramidCosElevation * kHalfSqrt2, kPyramidCosElevation* kHalfSqrt2, kPyramidSinElevation},
    {-kPyramidCosElevation * kHalfSqrt2, -kPyramidCosElevation* kHalfSqrt2, kPyramidSinElevation},
    {kPyramidCosElevation * kHalfSqrt2, -kPyramidCosElevation* kHalfSqrt2, kPyramidSinElevation},
}};

inline constexpr std::array<Vec3, kSunSensorCount> kSunSensorAxesBody{{
    {1.0, 0.0, 0.0},
    {-1.0, 0.0, 0.0},
    {0.0, 1.0, 0.0},
    {0.0, -1.0, 0.0},
    {0.0, 0.0, 1.0},
    {0.0, 0.0, -1.0},
}};

}
