#include "fsw/gnc/control.hpp"

#include <cmath>

namespace fsw::gnc {

namespace {

constexpr std::array<double, kWheelCount> kNullVector{0.5, -0.5, 0.5, -0.5};

[[nodiscard]] Vec3 scale_each(const Vec3& a, const Vec3& b) {
    return {a.x * b.x, a.y * b.y, a.z * b.z};
}

[[nodiscard]] Vec3 limit_length(const Vec3& v, double max_length) {
    const double length = norm(v);
    return length > max_length ? v * (max_length / length) : v;
}

}

Vec3 limit_preserving_direction(const Vec3& v, double limit, bool& saturated) {
    const double largest = std::fmax(std::fabs(v.x), std::fmax(std::fabs(v.y), std::fabs(v.z)));
    if (largest > limit && largest > 0.0) {
        saturated = true;
        return v * (limit / largest);
    }
    return v;
}

Vec3 BdotController::update(const Vec3& field_body_t, double dt_s, double gain, double max_dipole_am2) {
    if (!primed_) {
        previous_field_t_ = field_body_t;
        filtered_rate_tps_ = {};
        primed_ = true;
        return {};
    }
    const Vec3 raw_rate = (field_body_t - previous_field_t_) / dt_s;
    previous_field_t_ = field_body_t;
    const double alpha = dt_s / (kFilterTimeConstantS + dt_s);
    filtered_rate_tps_ += (raw_rate - filtered_rate_tps_) * alpha;

    bool saturated = false;
    return limit_preserving_direction(filtered_rate_tps_ * (-gain), max_dipole_am2, saturated);
}

Vec3 sun_pointing_torque(const Vec3& sun_body, bool sun_valid, const Vec3& rate_rps, const Vec3& sun_axis_body,
                         const Vec3& inertia, const PdGains& gains) {
    const double kp = gains.bandwidth_rps * gains.bandwidth_rps;
    const double kd = 2.0 * gains.damping * gains.bandwidth_rps;
    Vec3 error{};
    if (sun_valid) {
        const Vec3 axis = cross(sun_axis_body, sun_body);
        const double sine = norm(axis);
        const double angle = std::atan2(sine, dot(sun_axis_body, sun_body));
        const Vec3 unit_axis = sine > 1e-6 ? axis / sine : normalized(cross(sun_axis_body, Vec3{0.0, 0.0, 1.0}));
        error = limit_length(unit_axis * angle, gains.max_rate_rps * kd / kp);
    }
    return scale_each(inertia, error * kp - rate_rps * kd);
}

PointingCommand PointingController::update(const Quat& q_est, const Quat& q_ref, const Vec3& rate_rps,
                                           const Vec3& rate_ref_in_ref_rps, const Vec3& wheel_momentum_nms,
                                           const Vec3& inertia, const PdGains& gains, double integral_gain,
                                           double dt_s) {
    const double kp = gains.bandwidth_rps * gains.bandwidth_rps;
    const double kd = 2.0 * gains.damping * gains.bandwidth_rps;

    const Quat q_err = conjugate(q_ref) * q_est;
    const Vec3 error = to_rotation_vector(q_err);
    const Vec3 rate_ref_body = rotate_inverse(q_err, rate_ref_in_ref_rps);

    const double max_error = gains.max_rate_rps * kd / kp;
    const Vec3 limited_error = limit_length(error, max_error);
    if (integral_gain > 0.0 && norm(error) < max_error) {
        integral_rad_s_ += error * dt_s;
        integral_rad_s_ = limit_length(integral_rad_s_, kMaxIntegralAccel / integral_gain);
    } else if (integral_gain <= 0.0) {
        integral_rad_s_ = {};
    }

    const Vec3 feedback =
        scale_each(inertia, limited_error * (-kp) - (rate_rps - rate_ref_body) * kd - integral_rad_s_ * integral_gain);
    const Vec3 gyroscopic = cross(rate_rps, scale_each(inertia, rate_rps) + wheel_momentum_nms);

    PointingCommand command{};
    command.torque_nm = feedback + gyroscopic;
    command.error_rad = norm(error);
    return command;
}

Vec3 momentum_dump_dipole(const Vec3& wheel_momentum_nms, const Vec3& field_body_t, double gain,
                          double max_dipole_am2) {
    const double field_sq = norm_sq(field_body_t);
    if (field_sq < 1e-14) {
        return {};
    }
    bool saturated = false;
    return limit_preserving_direction(cross(wheel_momentum_nms, field_body_t) * (gain / field_sq), max_dipole_am2,
                                      saturated);
}

Vec3 wheel_momentum_body(const std::array<double, kWheelCount>& speed_rps) {
    Vec3 momentum{};
    for (std::size_t i = 0; i < kWheelCount; ++i) {
        momentum += kWheelAxesBody[i] * (kWheelInertiaKgM2 * speed_rps[i]);
    }
    return momentum;
}

void WheelAllocator::set_enabled_mask(std::uint8_t mask) {
    mask_ = mask & 0x0FU;
    count_ = 0;

    Matrix<3, kWheelCount> axes{};
    for (std::size_t wheel = 0; wheel < kWheelCount; ++wheel) {
        if (!is_enabled(wheel)) {
            continue;
        }
        ++count_;
        for (std::size_t row = 0; row < 3; ++row) {
            axes(row, wheel) = kWheelAxesBody[wheel][row];
        }
    }
    Mat3 gram = axes * axes.transposed();
    if (count_ < 3) {
        constexpr double kDamping = 1e-3;
        for (std::size_t i = 0; i < 3; ++i) {
            gram(i, i) += kDamping;
        }
    }
    Mat3 gram_inverse{};
    pseudo_inverse_ = invert(gram, gram_inverse, 1e-9) ? axes.transposed() * gram_inverse : Matrix<kWheelCount, 3>{};
}

WheelAllocator::Result WheelAllocator::allocate(const Vec3& body_torque_nm,
                                                const std::array<double, kWheelCount>& speed_rps, double bias_speed_rps,
                                                double null_gain, double max_torque_nm) const {
    Result result{};
    const Vec3 wheel_torque = -body_torque_nm;
    double largest = 0.0;
    for (std::size_t wheel = 0; wheel < kWheelCount; ++wheel) {
        result.motor_torque_nm[wheel] = pseudo_inverse_(wheel, 0) * wheel_torque.x +
                                        pseudo_inverse_(wheel, 1) * wheel_torque.y +
                                        pseudo_inverse_(wheel, 2) * wheel_torque.z;
        largest = std::fmax(largest, std::fabs(result.motor_torque_nm[wheel]));
    }
    if (largest > max_torque_nm) {
        result.saturated = true;
        for (double& torque : result.motor_torque_nm) {
            torque *= max_torque_nm / largest;
        }
        return result;
    }

    if (count_ == kWheelCount) {
        double null_speed = 0.0;
        for (std::size_t wheel = 0; wheel < kWheelCount; ++wheel) {
            null_speed += kNullVector[wheel] * speed_rps[wheel];
        }
        const double null_torque = null_gain * kWheelInertiaKgM2 * (2.0 * bias_speed_rps - null_speed);
        const double headroom = (max_torque_nm - largest) / 0.5;
        const double limited = clamp(null_torque, -headroom, headroom);
        for (std::size_t wheel = 0; wheel < kWheelCount; ++wheel) {
            result.motor_torque_nm[wheel] += kNullVector[wheel] * limited;
        }
    }
    return result;
}

double WheelObserver::update(double commanded_torque_nm, double measured_speed_rps, double dt_s) {
    if (!primed_) {
        predicted_speed_rps_ = measured_speed_rps;
        primed_ = true;
        return 0.0;
    }
    predicted_speed_rps_ += (commanded_torque_nm / kWheelInertiaKgM2) * dt_s;
    predicted_speed_rps_ += kCorrectionGainPerS * (measured_speed_rps - predicted_speed_rps_) * dt_s;
    predicted_speed_rps_ = clamp(predicted_speed_rps_, -kWheelMaxSpeedRps, kWheelMaxSpeedRps);
    return std::fabs(measured_speed_rps - predicted_speed_rps_);
}

}
