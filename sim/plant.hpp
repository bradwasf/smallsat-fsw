#pragma once

#include <array>
#include <cstdint>

#include "fsw/core/math.hpp"
#include "fsw/gnc/ephemeris.hpp"
#include "fsw/gnc/spacecraft.hpp"
#include "sim/rng.hpp"

namespace sim {

using fsw::Mat3;
using fsw::Quat;
using fsw::Vec3;
using fsw::gnc::kGyroCount;
using fsw::gnc::kSunSensorCount;
using fsw::gnc::kWheelCount;

struct PlantConfig {
    std::uint64_t seed{1};

    Quat attitude{};
    Vec3 rate_rps{};
    std::array<double, kWheelCount> wheel_speed_rps{};
    Vec3 orbit_position_error_m{1500.0, -900.0, 600.0};
    Vec3 orbit_velocity_error_mps{0.8, 1.2, -0.6};

    Mat3 inertia{{0.1350, 0.0020, -0.0015, 0.0020, 0.0960, 0.0010, -0.0015, 0.0010, 0.0520}};

    double wheel_inertia{fsw::gnc::kWheelInertiaKgM2};
    double wheel_max_torque{fsw::gnc::kWheelMaxTorqueNm};
    double wheel_max_speed{fsw::gnc::kWheelMaxSpeedRps};
    double wheel_viscous{2.0e-8};
    double wheel_coulomb{1.0e-5};
    double wheel_seize_torque{5.0e-3};

    double mtq_max_dipole{fsw::gnc::kMtqMaxDipoleAm2};
    Vec3 residual_dipole_am2{0.005, -0.004, 0.008};
    std::uint32_t field_degree{3};

    double air_density{5.0e-13};
    double drag_coefficient{2.2};
    Vec3 dimensions_m{0.1, 0.2, 0.3};
    Vec3 com_offset_m{0.004, -0.006, 0.012};

    double gmst0_rad{1.7440};
    double sun_longitude0_rad{3.1241};

    double gyro_arw{4.36e-5};
    double gyro_rrw{8.0e-8};
    double gyro_bias_sigma{5.2e-4};
    double gyro_misalignment_rad{1.0e-3};
    double mag_noise_t{5.0e-8};
    double mag_bias_sigma_t{1.5e-7};
    double mag_scale_sigma{5.0e-3};
    double css_noise{0.01};
    double css_scale_sigma{0.03};
    double st_cross_sigma_rad{10.0 * fsw::kDegToRad / 3600.0};
    double st_roll_sigma_rad{60.0 * fsw::kDegToRad / 3600.0};
    Vec3 st_boresight_body{0.0, -0.9396926207859084, -0.3420201433256687};
    double st_max_rate_rps{2.0 * fsw::kDegToRad};
    double st_sun_exclusion_rad{30.0 * fsw::kDegToRad};
    double st_earth_exclusion_rad{20.0 * fsw::kDegToRad};
    double tach_noise_rps{0.2};
};

struct GyroOutput {
    Vec3 rate_rps{};
    std::uint32_t counter{0};
};

struct StarTrackerOutput {
    Quat q_body_to_inertial{};
    std::uint32_t counter{0};
    bool valid{false};
};

class Plant {
public:
    explicit Plant(const PlantConfig& config);

    void step(double dt_s, std::uint64_t tick);

    void command_wheel_torque(std::size_t wheel, double torque_nm) { wheel_command_[wheel] = torque_nm; }
    void command_dipole(std::size_t axis, double dipole_am2) { dipole_command_[axis] = dipole_am2; }

    void seize_wheel(std::size_t wheel) { wheel_seized_[wheel] = true; }

    [[nodiscard]] const GyroOutput& gyro(std::size_t unit) const { return gyro_out_[unit]; }
    [[nodiscard]] const Vec3& magnetometer_t() const { return mag_out_; }
    [[nodiscard]] double sun_sensor(std::size_t head) const { return css_out_[head]; }
    [[nodiscard]] const StarTrackerOutput& star_tracker() const { return st_out_; }
    [[nodiscard]] double tachometer_rps(std::size_t wheel) const { return tach_out_[wheel]; }

    [[nodiscard]] double time_s() const { return time_s_; }
    [[nodiscard]] const Quat& attitude() const { return q_; }
    [[nodiscard]] const Vec3& rate_rps() const { return rate_; }
    [[nodiscard]] const std::array<double, kWheelCount>& wheel_speed_rps() const { return wheel_speed_; }
    [[nodiscard]] const fsw::gnc::OrbitState& orbit() const { return orbit_; }
    [[nodiscard]] const Vec3& sun_eci() const { return sun_eci_; }
    [[nodiscard]] const Vec3& field_eci_t() const { return field_eci_; }
    [[nodiscard]] bool in_eclipse() const { return eclipse_; }
    [[nodiscard]] const Vec3& disturbance_torque_nm() const { return disturbance_; }
    [[nodiscard]] const Vec3& gyro_bias_rps(std::size_t unit) const { return gyro_bias_[unit]; }
    [[nodiscard]] Vec3 wheel_momentum_body() const;
    [[nodiscard]] Vec3 total_momentum_eci() const;
    [[nodiscard]] const PlantConfig& config() const { return config_; }

private:
    struct State {
        Vec3 r;
        Vec3 v;
        Quat q;
        Vec3 w;
        std::array<double, kWheelCount> wheel;
    };
    struct Derivative {
        Vec3 r;
        Vec3 v;
        Quat q;
        Vec3 w;
        std::array<double, kWheelCount> wheel;
    };

    [[nodiscard]] Derivative derivative(const State& state, Vec3* disturbance_out) const;
    [[nodiscard]] double wheel_net_torque(std::size_t wheel, double speed) const;
    [[nodiscard]] Vec3 aerodynamic_torque(const State& state) const;
    void update_environment();
    void sample_sensors(double dt_s, std::uint64_t tick);

    PlantConfig config_;
    Mat3 inertia_inverse_{};

    double time_s_{0.0};
    fsw::gnc::OrbitState orbit_{};
    Quat q_{};
    Vec3 rate_{};
    std::array<double, kWheelCount> wheel_speed_{};

    std::array<double, kWheelCount> wheel_command_{};
    std::array<bool, kWheelCount> wheel_seized_{};
    Vec3 dipole_command_{};

    Vec3 sun_eci_{};
    Vec3 field_eci_{};
    bool eclipse_{false};
    Vec3 disturbance_{};

    Rng gyro_rng_;
    Rng slow_rng_;
    std::array<Vec3, kGyroCount> gyro_bias_{};
    std::array<Mat3, kGyroCount> gyro_alignment_{};
    Vec3 mag_bias_{};
    Vec3 mag_scale_{};
    std::array<double, kSunSensorCount> css_scale_{};
    std::array<GyroOutput, kGyroCount> gyro_out_{};
    Vec3 mag_out_{};
    std::array<double, kSunSensorCount> css_out_{};
    StarTrackerOutput st_out_{};
    std::array<double, kWheelCount> tach_out_{};
};

}
