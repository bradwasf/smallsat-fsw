#pragma once

#include <array>
#include <cstdint>

#include "fsw/bus/bus.hpp"
#include "fsw/core/math.hpp"
#include "fsw/dict/enums.hpp"
#include "fsw/gnc/ephemeris.hpp"
#include "fsw/gnc/spacecraft.hpp"

namespace fsw::app {

struct GyroData {
    Vec3 rate_rps{};
    bool available{false};
    std::uint8_t selected{0};
};

struct MagData {
    Vec3 field_body_t{};
    bool valid{false};
    std::uint32_t sample_count{0};
};

struct SunData {
    Vec3 sun_body{};
    bool valid{false};
};

struct StarTrackerData {
    Quat q_body_to_inertial{};
    bool fresh{false};
};

struct WheelData {
    std::array<double, gnc::kWheelCount> speed_rps{};
};

struct EphemerisData {
    gnc::OrbitState orbit{};
    Vec3 sun_eci{};
    Vec3 field_eci_t{};
    bool valid{false};
};

struct AttitudeData {
    Quat q_body_to_inertial{};
    Vec3 rate_rps{};
    Vec3 gyro_bias_rps{};
    Vec3 sigma_rad{};
    bool initialized{false};
    bool converged{false};
};

struct ControlData {
    Quat q_ref{};
    double attitude_error_rad{0.0};
    Vec3 body_torque_nm{};
    std::array<double, gnc::kWheelCount> wheel_torque_nm{};
    Vec3 dipole_am2{};
    Vec3 wheel_momentum_nms{};
    std::array<double, gnc::kWheelCount> wheel_residual_rps{};
    bool reference_valid{false};
    bool dumping{false};
    bool torque_saturated{false};
};

struct ModeRequest {
    dict::Mode target{dict::Mode::kSafe};
    dict::ModeChangeReason reason{dict::ModeChangeReason::kFdir};
};

}

template <>
struct fsw::TopicQueueDepth<fsw::app::ModeRequest> : std::integral_constant<std::size_t, 4> {};

namespace fsw::app {

using AppBus =
    Bus<GyroData, MagData, SunData, StarTrackerData, WheelData, EphemerisData, AttitudeData, ControlData, ModeRequest>;

}
