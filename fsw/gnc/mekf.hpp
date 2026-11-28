#pragma once

#include <cstdint>

#include "fsw/core/math.hpp"

namespace fsw::gnc {

struct MekfNoise {
    double sigma_arw{6.0e-5};
    double sigma_rrw{2.0e-7};
};

class Mekf {
public:
    using Covariance = Matrix<6, 6>;

    void initialize(const Quat& q_body_to_inertial, double attitude_sigma_rad, double bias_sigma_rps);
    void reset() { initialized_ = false; }
    [[nodiscard]] bool initialized() const { return initialized_; }

    void propagate(const Vec3& gyro_rate_rps, double dt_s, const MekfNoise& noise);

    bool update_vector(const Vec3& measured_body, const Vec3& reference_inertial, double sigma_rad);

    bool update_attitude(const Quat& measured_body_to_inertial, double sigma_rad);

    void set_bias(const Vec3& bias_rps, double bias_sigma_rps);

    void add_attitude_uncertainty(double sigma_rad);

    [[nodiscard]] const Quat& attitude() const { return q_; }
    [[nodiscard]] const Vec3& bias() const { return bias_; }
    [[nodiscard]] Vec3 attitude_sigma() const;
    [[nodiscard]] Vec3 bias_sigma() const;
    [[nodiscard]] const Covariance& covariance() const { return p_; }
    [[nodiscard]] std::uint32_t consecutive_rejections() const { return consecutive_rejections_; }

    static constexpr double kGate = 25.0;

private:
    bool update(const Mat3& h_attitude, const Vec3& residual, double sigma_rad);

    Quat q_{};
    Vec3 bias_{};
    Covariance p_{};
    bool initialized_{false};
    std::uint32_t consecutive_rejections_{0};
};

[[nodiscard]] bool triad(const Vec3& primary_body, const Vec3& secondary_body, const Vec3& primary_inertial,
                         const Vec3& secondary_inertial, Quat& q_body_to_inertial);

}
