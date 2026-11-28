#include "sim/plant.hpp"

#include <cmath>

#include "fsw/app/mission.hpp"
#include "fsw/gnc/geomag.hpp"

namespace sim {

namespace {

using fsw::cross;
using fsw::dot;
using fsw::norm;
using fsw::normalized;
using fsw::rotate;
using fsw::rotate_inverse;
using fsw::gnc::kWheelAxesBody;

constexpr double kFrictionSmoothingRps = 1.0;

constexpr std::uint64_t kSlowSensorDivisor = fsw::app::kMediumDivisor;
constexpr std::uint64_t kSlowSensorOffset = fsw::app::kMediumOffset;
constexpr std::uint64_t kStarTrackerDivisor = 20;

Quat scale(const Quat& q, double s) {
    return {q.w * s, q.x * s, q.y * s, q.z * s};
}
Quat add(const Quat& a, const Quat& b) {
    return {a.w + b.w, a.x + b.x, a.y + b.y, a.z + b.z};
}

}

Plant::Plant(const PlantConfig& config)
    : config_(config), gyro_rng_(Rng{config.seed}.fork(1)), slow_rng_(Rng{config.seed}.fork(2)) {
    const bool invertible = fsw::invert(config_.inertia, inertia_inverse_);
    static_cast<void>(invertible);

    orbit_ = fsw::app::default_orbit_state();
    orbit_.r_eci_m += config_.orbit_position_error_m;
    orbit_.v_eci_mps += config_.orbit_velocity_error_mps;
    q_ = normalized(config_.attitude);
    rate_ = config_.rate_rps;
    wheel_speed_ = config_.wheel_speed_rps;

    Rng setup = Rng{config.seed}.fork(3);
    for (std::size_t unit = 0; unit < kGyroCount; ++unit) {
        gyro_bias_[unit] = setup.normal3(config_.gyro_bias_sigma);
        gyro_alignment_[unit] = Mat3::identity() + fsw::skew(setup.normal3(config_.gyro_misalignment_rad));
    }
    mag_bias_ = setup.normal3(config_.mag_bias_sigma_t);
    mag_scale_ = Vec3{1.0, 1.0, 1.0} + setup.normal3(config_.mag_scale_sigma);
    for (double& scale_factor : css_scale_) {
        scale_factor = 1.0 + config_.css_scale_sigma * setup.normal();
    }

    update_environment();
    sample_sensors(fsw::app::kFastPeriodS, 0);
    sample_sensors(fsw::app::kFastPeriodS, kSlowSensorOffset);
}

Vec3 Plant::wheel_momentum_body() const {
    Vec3 momentum{};
    for (std::size_t i = 0; i < kWheelCount; ++i) {
        momentum += kWheelAxesBody[i] * (config_.wheel_inertia * wheel_speed_[i]);
    }
    return momentum;
}

Vec3 Plant::total_momentum_eci() const {
    return rotate(q_, config_.inertia * rate_ + wheel_momentum_body());
}

void Plant::update_environment() {
    const double gmst = config_.gmst0_rad + fsw::gnc::kEarthRotationRps * time_s_;
    sun_eci_ = fsw::gnc::sun_direction_eci(config_.sun_longitude0_rad + fsw::gnc::kSunMeanMotionRps * time_s_);
    field_eci_ = fsw::gnc::ecef_to_eci(
        fsw::gnc::geomagnetic_field_ecef(fsw::gnc::eci_to_ecef(orbit_.r_eci_m, gmst), config_.field_degree), gmst);

    const double along_sun = dot(orbit_.r_eci_m, sun_eci_);
    const double off_axis = norm(orbit_.r_eci_m - sun_eci_ * along_sun);
    eclipse_ = along_sun < 0.0 && off_axis < fsw::gnc::kEarthRadiusM;
}

double Plant::wheel_net_torque(std::size_t wheel, double speed) const {
    if (wheel_seized_[wheel]) {
        return -config_.wheel_seize_torque * std::tanh(speed / kFrictionSmoothingRps);
    }
    const double motor = fsw::clamp(wheel_command_[wheel], -config_.wheel_max_torque, config_.wheel_max_torque);
    const double friction =
        config_.wheel_viscous * speed + config_.wheel_coulomb * std::tanh(speed / kFrictionSmoothingRps);
    double net = motor - friction;
    if ((speed >= config_.wheel_max_speed && net > 0.0) || (speed <= -config_.wheel_max_speed && net < 0.0)) {
        net = 0.0;
    }
    return net;
}

Vec3 Plant::aerodynamic_torque(const State& state) const {
    const Vec3 v_rel_eci = state.v - cross(Vec3{0.0, 0.0, fsw::gnc::kEarthRotationRps}, state.r);
    const double speed = norm(v_rel_eci);
    if (speed < 1.0) {
        return {};
    }
    const Vec3 flow_body = rotate_inverse(state.q, v_rel_eci) / speed;
    const double dynamic_pressure = 0.5 * config_.air_density * speed * speed;
    const Vec3& d = config_.dimensions_m;
    const std::array<double, 3> face_area{d.y * d.z, d.x * d.z, d.x * d.y};

    Vec3 torque{};
    for (std::size_t axis = 0; axis < 3; ++axis) {
        for (const double sign : {1.0, -1.0}) {
            Vec3 normal{};
            normal[axis] = sign;
            const double cosine = dot(normal, flow_body);
            if (cosine <= 0.0) {
                continue;
            }
            const Vec3 force = flow_body * (-dynamic_pressure * config_.drag_coefficient * face_area[axis] * cosine);
            const Vec3 centre = normal * (0.5 * d[axis]) - config_.com_offset_m;
            torque += cross(centre, force);
        }
    }
    return torque;
}

Plant::Derivative Plant::derivative(const State& state, Vec3* disturbance_out) const {
    Derivative dx{};
    dx.r = state.v;
    dx.v = fsw::gnc::gravity_acceleration(state.r);
    dx.q = scale(state.q * Quat{0.0, state.w.x, state.w.y, state.w.z}, 0.5);

    Vec3 wheel_momentum{};
    Vec3 wheel_torque{};
    for (std::size_t i = 0; i < kWheelCount; ++i) {
        const double net = wheel_net_torque(i, state.wheel[i]);
        dx.wheel[i] = net / config_.wheel_inertia;
        wheel_momentum += kWheelAxesBody[i] * (config_.wheel_inertia * state.wheel[i]);
        wheel_torque += kWheelAxesBody[i] * net;
    }

    const double radius = norm(state.r);
    const Vec3 nadir_body = rotate_inverse(state.q, state.r) / (-radius);
    const Vec3 gravity_gradient =
        cross(nadir_body, config_.inertia * nadir_body) * (3.0 * fsw::gnc::kEarthMuM3S2 / (radius * radius * radius));
    const Vec3 field_body = rotate_inverse(state.q, field_eci_);
    Vec3 commanded_dipole{};
    for (std::size_t axis = 0; axis < 3; ++axis) {
        commanded_dipole[axis] = fsw::clamp(dipole_command_[axis], -config_.mtq_max_dipole, config_.mtq_max_dipole);
    }
    const Vec3 residual_magnetic = cross(config_.residual_dipole_am2, field_body);
    const Vec3 disturbance = gravity_gradient + residual_magnetic + aerodynamic_torque(state);
    const Vec3 control = cross(commanded_dipole, field_body);
    if (disturbance_out != nullptr) {
        *disturbance_out = disturbance;
    }

    dx.w = inertia_inverse_ *
           (disturbance + control - cross(state.w, config_.inertia * state.w + wheel_momentum) - wheel_torque);
    return dx;
}

void Plant::step(double dt_s, std::uint64_t tick) {
    update_environment();

    auto advance = [](const State& x, const Derivative& dx, double h) {
        State out = x;
        out.r += dx.r * h;
        out.v += dx.v * h;
        out.q = add(x.q, scale(dx.q, h));
        out.w += dx.w * h;
        for (std::size_t i = 0; i < kWheelCount; ++i) {
            out.wheel[i] += dx.wheel[i] * h;
        }
        return out;
    };

    const State x0{orbit_.r_eci_m, orbit_.v_eci_mps, q_, rate_, wheel_speed_};
    const Derivative k1 = derivative(x0, &disturbance_);
    const Derivative k2 = derivative(advance(x0, k1, 0.5 * dt_s), nullptr);
    const Derivative k3 = derivative(advance(x0, k2, 0.5 * dt_s), nullptr);
    const Derivative k4 = derivative(advance(x0, k3, dt_s), nullptr);

    const double sixth = dt_s / 6.0;
    orbit_.r_eci_m += (k1.r + 2.0 * k2.r + 2.0 * k3.r + k4.r) * sixth;
    orbit_.v_eci_mps += (k1.v + 2.0 * k2.v + 2.0 * k3.v + k4.v) * sixth;
    q_ = normalized(add(q_, scale(add(add(k1.q, scale(k2.q, 2.0)), add(scale(k3.q, 2.0), k4.q)), sixth)));
    rate_ += (k1.w + 2.0 * k2.w + 2.0 * k3.w + k4.w) * sixth;
    for (std::size_t i = 0; i < kWheelCount; ++i) {
        wheel_speed_[i] += (k1.wheel[i] + 2.0 * k2.wheel[i] + 2.0 * k3.wheel[i] + k4.wheel[i]) * sixth;
        wheel_speed_[i] = fsw::clamp(wheel_speed_[i], -config_.wheel_max_speed, config_.wheel_max_speed);
    }
    time_s_ += dt_s;

    sample_sensors(dt_s, tick);
}

void Plant::sample_sensors(double dt_s, std::uint64_t tick) {
    const double white_sigma = config_.gyro_arw / std::sqrt(dt_s);
    const double walk_sigma = config_.gyro_rrw * std::sqrt(dt_s);
    for (std::size_t unit = 0; unit < kGyroCount; ++unit) {
        gyro_bias_[unit] += gyro_rng_.normal3(walk_sigma);
        gyro_out_[unit].rate_rps = gyro_alignment_[unit] * rate_ + gyro_bias_[unit] + gyro_rng_.normal3(white_sigma);
        ++gyro_out_[unit].counter;
    }

    if (tick % kSlowSensorDivisor == kSlowSensorOffset) {
        const Vec3 field_body = rotate_inverse(q_, field_eci_);
        mag_out_ = Vec3{mag_scale_.x * field_body.x, mag_scale_.y * field_body.y, mag_scale_.z * field_body.z} +
                   mag_bias_ + slow_rng_.normal3(config_.mag_noise_t);

        const Vec3 sun_body = rotate_inverse(q_, sun_eci_);
        for (std::size_t head = 0; head < kSunSensorCount; ++head) {
            const double cosine = dot(fsw::gnc::kSunSensorAxesBody[head], sun_body);
            const double lit = (eclipse_ || cosine <= 0.0) ? 0.0 : cosine * css_scale_[head];
            const double reading = lit + config_.css_noise * slow_rng_.normal();
            css_out_[head] = reading > 0.0 ? reading : 0.0;
        }

        for (std::size_t wheel = 0; wheel < kWheelCount; ++wheel) {
            tach_out_[wheel] = wheel_speed_[wheel] + config_.tach_noise_rps * slow_rng_.normal();
        }
    }

    if (tick % kStarTrackerDivisor == kSlowSensorOffset) {
        const Vec3 boresight_eci = rotate(q_, config_.st_boresight_body);
        const double radius = norm(orbit_.r_eci_m);
        const double earth_half_angle = std::asin(fsw::gnc::kEarthRadiusM / radius);
        const bool rate_ok = norm(rate_) < config_.st_max_rate_rps;
        const bool sun_ok = eclipse_ || fsw::angle_between(boresight_eci, sun_eci_) > config_.st_sun_exclusion_rad;
        const bool earth_ok = fsw::angle_between(boresight_eci, orbit_.r_eci_m * -1.0) >
                              earth_half_angle + config_.st_earth_exclusion_rad;
        st_out_.valid = rate_ok && sun_ok && earth_ok;
        if (st_out_.valid) {
            const Vec3 b = normalized(config_.st_boresight_body);
            const Vec3 isotropic = slow_rng_.normal3(config_.st_cross_sigma_rad);
            const Vec3 noise =
                isotropic + b * (dot(isotropic, b) * (config_.st_roll_sigma_rad / config_.st_cross_sigma_rad - 1.0));
            st_out_.q_body_to_inertial = normalized(q_ * fsw::from_rotation_vector(noise));
            ++st_out_.counter;
        }
    }
}

}
