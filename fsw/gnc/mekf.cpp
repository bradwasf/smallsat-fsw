#include "fsw/gnc/mekf.hpp"

#include <cmath>

namespace fsw::gnc {

namespace {

using Gain = Matrix<6, 3>;

void set_block(Mekf::Covariance& target, std::size_t row, std::size_t col, const Mat3& block) {
    for (std::size_t r = 0; r < 3; ++r) {
        for (std::size_t c = 0; c < 3; ++c) {
            target(row + r, col + c) = block(r, c);
        }
    }
}

[[nodiscard]] Mat3 get_block(const Mekf::Covariance& source, std::size_t row, std::size_t col) {
    Mat3 block{};
    for (std::size_t r = 0; r < 3; ++r) {
        for (std::size_t c = 0; c < 3; ++c) {
            block(r, c) = source(row + r, col + c);
        }
    }
    return block;
}

void symmetrize(Mekf::Covariance& p) {
    for (std::size_t r = 0; r < 6; ++r) {
        for (std::size_t c = r + 1; c < 6; ++c) {
            const double mean = 0.5 * (p(r, c) + p(c, r));
            p(r, c) = mean;
            p(c, r) = mean;
        }
    }
}

}

void Mekf::initialize(const Quat& q_body_to_inertial, double attitude_sigma_rad, double bias_sigma_rps) {
    q_ = normalized(q_body_to_inertial);
    p_ = Covariance{};
    for (std::size_t i = 0; i < 3; ++i) {
        p_(i, i) = attitude_sigma_rad * attitude_sigma_rad;
        p_(i + 3, i + 3) = bias_sigma_rps * bias_sigma_rps;
    }
    consecutive_rejections_ = 0;
    initialized_ = true;
}

void Mekf::set_bias(const Vec3& bias_rps, double bias_sigma_rps) {
    bias_ = bias_rps;
    for (std::size_t i = 3; i < 6; ++i) {
        for (std::size_t j = 0; j < 6; ++j) {
            p_(i, j) = 0.0;
            p_(j, i) = 0.0;
        }
        p_(i, i) = bias_sigma_rps * bias_sigma_rps;
    }
}

void Mekf::add_attitude_uncertainty(double sigma_rad) {
    for (std::size_t i = 0; i < 3; ++i) {
        p_(i, i) += sigma_rad * sigma_rad;
    }
}

void Mekf::propagate(const Vec3& gyro_rate_rps, double dt_s, const MekfNoise& noise) {
    if (!initialized_) {
        return;
    }
    const Vec3 rate = gyro_rate_rps - bias_;
    q_ = normalized(q_ * from_rotation_vector(rate * dt_s));

    Covariance phi = Covariance::identity();
    set_block(phi, 0, 0, Mat3::identity() - skew(rate) * dt_s);
    set_block(phi, 0, 3, Mat3::identity() * (-dt_s));

    const double arw2 = noise.sigma_arw * noise.sigma_arw;
    const double rrw2 = noise.sigma_rrw * noise.sigma_rrw;
    const double q_aa = arw2 * dt_s + rrw2 * dt_s * dt_s * dt_s / 3.0;
    const double q_ab = -0.5 * rrw2 * dt_s * dt_s;
    const double q_bb = rrw2 * dt_s;

    p_ = phi * p_ * phi.transposed();
    for (std::size_t i = 0; i < 3; ++i) {
        p_(i, i) += q_aa;
        p_(i, i + 3) += q_ab;
        p_(i + 3, i) += q_ab;
        p_(i + 3, i + 3) += q_bb;
    }
    symmetrize(p_);
}

bool Mekf::update_vector(const Vec3& measured_body, const Vec3& reference_inertial, double sigma_rad) {
    if (!initialized_) {
        return false;
    }
    const Vec3 measured = normalized(measured_body);
    const Vec3 predicted = rotate_inverse(q_, normalized(reference_inertial));
    return update(skew(predicted), measured - predicted, sigma_rad);
}

bool Mekf::update_attitude(const Quat& measured_body_to_inertial, double sigma_rad) {
    if (!initialized_) {
        return false;
    }
    const Vec3 residual = to_rotation_vector(conjugate(q_) * normalized(measured_body_to_inertial));
    return update(Mat3::identity(), residual, sigma_rad);
}

bool Mekf::update(const Mat3& h_attitude, const Vec3& residual, double sigma_rad) {
    const double r = sigma_rad * sigma_rad;
    const Mat3 p_aa = get_block(p_, 0, 0);
    const Mat3 p_ba = get_block(p_, 3, 0);
    const Mat3 h_t = h_attitude.transposed();

    Mat3 s = h_attitude * p_aa * h_t;
    for (std::size_t i = 0; i < 3; ++i) {
        s(i, i) += r;
    }
    Mat3 s_inv{};
    if (!invert(s, s_inv)) {
        return false;
    }

    const Vec3 weighted = s_inv * residual;
    if (dot(residual, weighted) > kGate) {
        ++consecutive_rejections_;
        return false;
    }
    consecutive_rejections_ = 0;

    const Mat3 k_a = p_aa * h_t * s_inv;
    const Mat3 k_b = p_ba * h_t * s_inv;
    const Vec3 delta_a = k_a * residual;
    const Vec3 delta_b = k_b * residual;

    Covariance i_kh = Covariance::identity();
    set_block(i_kh, 0, 0, Mat3::identity() - k_a * h_attitude);
    set_block(i_kh, 3, 0, k_b * h_attitude * (-1.0));
    Gain k{};
    for (std::size_t row = 0; row < 3; ++row) {
        for (std::size_t col = 0; col < 3; ++col) {
            k(row, col) = k_a(row, col);
            k(row + 3, col) = k_b(row, col);
        }
    }
    p_ = i_kh * p_ * i_kh.transposed() + (k * k.transposed()) * r;
    symmetrize(p_);

    q_ = normalized(q_ * from_rotation_vector(delta_a));
    bias_ += delta_b;
    return true;
}

Vec3 Mekf::attitude_sigma() const {
    return {std::sqrt(p_(0, 0)), std::sqrt(p_(1, 1)), std::sqrt(p_(2, 2))};
}

Vec3 Mekf::bias_sigma() const {
    return {std::sqrt(p_(3, 3)), std::sqrt(p_(4, 4)), std::sqrt(p_(5, 5))};
}

bool triad(const Vec3& primary_body, const Vec3& secondary_body, const Vec3& primary_inertial,
           const Vec3& secondary_inertial, Quat& q_body_to_inertial) {
    constexpr double kMinSine = 0.1;
    const Vec3 b1 = normalized(primary_body);
    const Vec3 i1 = normalized(primary_inertial);
    const Vec3 b_cross = cross(b1, normalized(secondary_body));
    const Vec3 i_cross = cross(i1, normalized(secondary_inertial));
    if (norm(b_cross) < kMinSine || norm(i_cross) < kMinSine) {
        return false;
    }
    const Vec3 b2 = normalized(b_cross);
    const Vec3 i2 = normalized(i_cross);
    const Vec3 b3 = cross(b1, b2);
    const Vec3 i3 = cross(i1, i2);

    Mat3 rotation{};
    for (std::size_t row = 0; row < 3; ++row) {
        for (std::size_t col = 0; col < 3; ++col) {
            rotation(row, col) = i1[row] * b1[col] + i2[row] * b2[col] + i3[row] * b3[col];
        }
    }
    q_body_to_inertial = from_matrix(rotation);
    return true;
}

}
