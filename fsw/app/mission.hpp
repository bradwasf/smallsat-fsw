#pragma once

#include <cstdint>

#include "fsw/gnc/ephemeris.hpp"

namespace fsw::app {

inline constexpr std::uint32_t kBasePeriodUs = 10'000;
inline constexpr double kFastPeriodS = 0.01;
inline constexpr double kControlPeriodS = 0.1;

inline constexpr std::uint16_t kMediumDivisor = 10;
inline constexpr std::uint16_t kMediumOffset = 1;
inline constexpr std::uint16_t kSlowDivisor = 100;
inline constexpr std::uint16_t kSlowOffset = 5;

inline constexpr std::uint32_t kFastTaskBudgetUs = 300;
inline constexpr std::uint32_t kMediumTaskBudgetUs = 800;
inline constexpr std::uint32_t kSlowTaskBudgetUs = 800;

inline constexpr std::uint32_t kFastWatchdogUs = 50'000;
inline constexpr std::uint32_t kMediumWatchdogUs = 300'000;
inline constexpr std::uint32_t kSlowWatchdogUs = 3'000'000;

inline constexpr double kDefaultOrbitRadiusM = gnc::kEarthRadiusM + 500.0e3;
inline constexpr double kDefaultInclinationRad = 97.4 * kDegToRad;

[[nodiscard]] gnc::OrbitState default_orbit_state();

inline constexpr std::size_t kNvmParamImageOffset = 0;
inline constexpr std::size_t kNvmBootRecordOffset = 512;
inline constexpr std::size_t kNvmBootRecordSize = 12;
inline constexpr std::uint32_t kBootRecordMagic = 0x424F4F54U;

}
