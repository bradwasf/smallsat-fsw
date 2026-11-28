#pragma once

#include <array>
#include <cstdint>

#include "fsw/core/math.hpp"
#include "fsw/gnc/spacecraft.hpp"

namespace fsw::gnc {

class BdotController {
public:
    [[nodiscard]] Vec3 update(const Vec3& field_body_t, double dt_s, double gain, double max_dipole_am2);
    void reset() { primed_ = false; }

private:
    static constexpr double kFilterTimeConstantS = 1.0;

    Vec3 previous_field_t_{};
    Vec3 filtered_rate_tps_{};
    bool primed_{false};
};

[[nodiscard]] Vec3 limit_preserving_direction(const Vec3& v, double limit, bool& saturated);

struct PdGains {
    double bandwidth_rps{0.1};
    double damping{1.0};
    double max_rate_rps{0.02};
};

[[nodiscard]] Vec3 sun_pointing_torque(const Vec3& sun_body, bool sun_valid, const Vec3& rate_rps,
                                       const Vec3& sun_axis_body, const Vec3& inertia, const PdGains& gains);

struct PointingCommand {
    Vec3 torque_nm{};
    double error_rad{0.0};
};

class PointingController {
public:
    [[nodiscard]] PointingCommand update(const Quat& q_est, const Quat& q_ref, const Vec3& rate_rps,
                                         const Vec3& rate_ref_in_ref_rps, const Vec3& wheel_momentum_nms,
                                         const Vec3& inertia, const PdGains& gains, double integral_gain, double dt_s);
    void reset() { integral_rad_s_ = {}; }

    static constexpr double kMaxIntegralAccel = 2.0e-3;

private:
    Vec3 integral_rad_s_{};
};

[[nodiscard]] Vec3 momentum_dump_dipole(const Vec3& wheel_momentum_nms, const Vec3& field_body_t, double gain,
                                        double max_dipole_am2);

[[nodiscard]] Vec3 wheel_momentum_body(const std::array<double, kWheelCount>& speed_rps);

class WheelAllocator {
public:
    WheelAllocator() { set_enabled_mask(0x0F); }

    void set_enabled_mask(std::uint8_t mask);
    [[nodiscard]] std::uint8_t enabled_mask() const { return mask_; }
    [[nodiscard]] std::uint8_t enabled_count() const { return count_; }
    [[nodiscard]] bool is_enabled(std::size_t wheel) const {
        return ((static_cast<unsigned>(mask_) >> wheel) & 1U) != 0;
    }

    struct Result {
        std::array<double, kWheelCount> motor_torque_nm{};
        bool saturated{false};
    };

    [[nodiscard]] Result allocate(const Vec3& body_torque_nm, const std::array<double, kWheelCount>& speed_rps,
                                  double bias_speed_rps, double null_gain, double max_torque_nm) const;

private:
    std::uint8_t mask_{0};
    std::uint8_t count_{0};
    Matrix<kWheelCount, 3> pseudo_inverse_{};
};

class WheelObserver {
public:
    double update(double commanded_torque_nm, double measured_speed_rps, double dt_s);
    void reset() { primed_ = false; }

private:
    static constexpr double kCorrectionGainPerS = 0.2;

    double predicted_speed_rps_{0.0};
    bool primed_{false};
};

}
