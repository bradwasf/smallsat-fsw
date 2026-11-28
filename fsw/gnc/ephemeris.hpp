#pragma once

#include <cstdint>

#include "fsw/core/math.hpp"

namespace fsw::gnc {

inline constexpr double kEarthMuM3S2 = 3.986004418e14;
inline constexpr double kEarthRadiusM = 6378137.0;
inline constexpr double kEarthJ2 = 1.08262668e-3;
inline constexpr double kEarthRotationRps = 7.2921159e-5;
inline constexpr double kSunMeanMotionRps = 1.99098659e-7;
inline constexpr double kObliquityRad = 0.40909280;

struct OrbitState {
    Vec3 r_eci_m{};
    Vec3 v_eci_mps{};
};

[[nodiscard]] Vec3 gravity_acceleration(const Vec3& r_eci_m);

[[nodiscard]] OrbitState propagate_orbit_rk4(const OrbitState& state, double dt_s);

[[nodiscard]] Vec3 sun_direction_eci(double ecliptic_longitude_rad);

[[nodiscard]] Vec3 eci_to_ecef(const Vec3& v_eci, double gmst_rad);
[[nodiscard]] Vec3 ecef_to_eci(const Vec3& v_ecef, double gmst_rad);

class OrbitPropagator {
public:
    static constexpr double kStepS = 1.0;
    static constexpr std::uint32_t kMaxStepsPerCall = 50;

    void set_state(const OrbitState& state, double epoch_s);

    [[nodiscard]] bool advance_to(double time_s);

    [[nodiscard]] OrbitState state_at(double time_s) const;

    [[nodiscard]] bool has_state() const { return has_state_; }

private:
    OrbitState state_{};
    double state_time_s_{0.0};
    bool has_state_{false};
};

struct NadirReference {
    Quat q_ref{};
    Vec3 rate_ref_rps{};
    bool valid{false};
};
[[nodiscard]] NadirReference nadir_reference(const OrbitState& state);

}
