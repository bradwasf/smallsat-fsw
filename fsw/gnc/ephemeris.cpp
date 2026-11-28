#include "fsw/gnc/ephemeris.hpp"

#include <cmath>

namespace fsw::gnc {

Vec3 gravity_acceleration(const Vec3& r_eci_m) {
    const double r2 = norm_sq(r_eci_m);
    const double r = std::sqrt(r2);
    if (r < 1.0) {
        return {};
    }
    const double mu_over_r3 = kEarthMuM3S2 / (r2 * r);
    const double z2_over_r2 = r_eci_m.z * r_eci_m.z / r2;
    const double factor = 1.5 * kEarthJ2 * (kEarthRadiusM * kEarthRadiusM / r2);
    return {-mu_over_r3 * r_eci_m.x * (1.0 + factor * (1.0 - 5.0 * z2_over_r2)),
            -mu_over_r3 * r_eci_m.y * (1.0 + factor * (1.0 - 5.0 * z2_over_r2)),
            -mu_over_r3 * r_eci_m.z * (1.0 + factor * (3.0 - 5.0 * z2_over_r2))};
}

OrbitState propagate_orbit_rk4(const OrbitState& state, double dt_s) {
    const Vec3 k1r = state.v_eci_mps;
    const Vec3 k1v = gravity_acceleration(state.r_eci_m);
    const Vec3 k2r = state.v_eci_mps + k1v * (0.5 * dt_s);
    const Vec3 k2v = gravity_acceleration(state.r_eci_m + k1r * (0.5 * dt_s));
    const Vec3 k3r = state.v_eci_mps + k2v * (0.5 * dt_s);
    const Vec3 k3v = gravity_acceleration(state.r_eci_m + k2r * (0.5 * dt_s));
    const Vec3 k4r = state.v_eci_mps + k3v * dt_s;
    const Vec3 k4v = gravity_acceleration(state.r_eci_m + k3r * dt_s);
    return {state.r_eci_m + (k1r + 2.0 * k2r + 2.0 * k3r + k4r) * (dt_s / 6.0),
            state.v_eci_mps + (k1v + 2.0 * k2v + 2.0 * k3v + k4v) * (dt_s / 6.0)};
}

Vec3 sun_direction_eci(double ecliptic_longitude_rad) {
    const double sin_lon = std::sin(ecliptic_longitude_rad);
    return {std::cos(ecliptic_longitude_rad), std::cos(kObliquityRad) * sin_lon, std::sin(kObliquityRad) * sin_lon};
}

Vec3 eci_to_ecef(const Vec3& v_eci, double gmst_rad) {
    const double c = std::cos(gmst_rad);
    const double s = std::sin(gmst_rad);
    return {c * v_eci.x + s * v_eci.y, -s * v_eci.x + c * v_eci.y, v_eci.z};
}

Vec3 ecef_to_eci(const Vec3& v_ecef, double gmst_rad) {
    const double c = std::cos(gmst_rad);
    const double s = std::sin(gmst_rad);
    return {c * v_ecef.x - s * v_ecef.y, s * v_ecef.x + c * v_ecef.y, v_ecef.z};
}

void OrbitPropagator::set_state(const OrbitState& state, double epoch_s) {
    state_ = state;
    state_time_s_ = epoch_s;
    has_state_ = true;
}

bool OrbitPropagator::advance_to(double time_s) {
    if (!has_state_ || time_s < state_time_s_) {
        return false;
    }
    for (std::uint32_t step = 0; step < kMaxStepsPerCall && time_s - state_time_s_ >= kStepS; ++step) {
        state_ = propagate_orbit_rk4(state_, kStepS);
        state_time_s_ += kStepS;
    }
    return time_s - state_time_s_ < kStepS;
}

OrbitState OrbitPropagator::state_at(double time_s) const {
    const double dt_s = time_s - state_time_s_;
    return {state_.r_eci_m + state_.v_eci_mps * dt_s, state_.v_eci_mps};
}

NadirReference nadir_reference(const OrbitState& state) {
    NadirReference reference{};
    const double r = norm(state.r_eci_m);
    const Vec3 h = cross(state.r_eci_m, state.v_eci_mps);
    const double h_norm = norm(h);
    if (r < 1.0 || h_norm < 1.0) {
        return reference;
    }
    const Vec3 z_axis = state.r_eci_m * (-1.0 / r);
    const Vec3 y_axis = h * (-1.0 / h_norm);
    const Vec3 x_axis = cross(y_axis, z_axis);

    Mat3 r_inertial_from_ref{};
    for (std::size_t row = 0; row < 3; ++row) {
        r_inertial_from_ref(row, 0) = x_axis[row];
        r_inertial_from_ref(row, 1) = y_axis[row];
        r_inertial_from_ref(row, 2) = z_axis[row];
    }
    reference.q_ref = from_matrix(r_inertial_from_ref);
    reference.rate_ref_rps = {0.0, -h_norm / (r * r), 0.0};
    reference.valid = true;
    return reference;
}

}
