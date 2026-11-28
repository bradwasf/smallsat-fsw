#include <gtest/gtest.h>

#include <cmath>

#include "fsw/gnc/ephemeris.hpp"
#include "fsw/gnc/geomag.hpp"

using namespace fsw;
using namespace fsw::gnc;

namespace {

double factorial(int n) {
    return n <= 1 ? 1.0 : n * factorial(n - 1);
}

double legendre_derivative(int n, int m, double x) {
    switch (n * 10 + m) {
        case 10:
            return x;
        case 11:
            return 1.0;
        case 20:
            return 0.5 * (3 * x * x - 1);
        case 21:
            return 3 * x;
        case 22:
            return 3.0;
        case 30:
            return 0.5 * (5 * x * x * x - 3 * x);
        case 31:
            return 0.5 * (15 * x * x - 3);
        case 32:
            return 15 * x;
        case 33:
            return 15.0;
        default:
            return 0.0;
    }
}

double schmidt(int n, int m, double cos_theta) {
    const double sin_theta = std::sqrt(1.0 - cos_theta * cos_theta);
    const double unnormalised = std::pow(sin_theta, m) * legendre_derivative(n, m, cos_theta);
    return m == 0 ? unnormalised : std::sqrt(2.0 * factorial(n - m) / factorial(n + m)) * unnormalised;
}

struct Coefficient {
    int n, m;
    double g, h;
};
const Coefficient kIgrf[] = {
    {1, 0, -29404.8, 0.0},   {1, 1, -1450.9, 4652.5}, {2, 0, -2499.6, 0.0},
    {2, 1, 2982.0, -2991.6}, {2, 2, 1677.0, -734.6},  {3, 0, 1363.2, 0.0},
    {3, 1, -2381.2, -82.1},  {3, 2, 1236.2, 241.9},   {3, 3, 525.7, -543.4},
};

double potential(const Vec3& r, int degree) {
    const double radius = norm(r);
    const double cos_theta = r.z / radius;
    const double phi = std::atan2(r.y, r.x);
    double v = 0.0;
    for (const Coefficient& c : kIgrf) {
        if (c.n > degree) {
            continue;
        }
        v += kGeomagReferenceRadiusM * std::pow(kGeomagReferenceRadiusM / radius, c.n + 1) *
             (c.g * std::cos(c.m * phi) + c.h * std::sin(c.m * phi)) * schmidt(c.n, c.m, cos_theta);
    }
    return v * 1e-9;
}

Vec3 field_from_potential(const Vec3& r, int degree) {
    const double h = 10.0;
    Vec3 b{};
    for (std::size_t axis = 0; axis < 3; ++axis) {
        Vec3 plus = r;
        Vec3 minus = r;
        plus[axis] += h;
        minus[axis] -= h;
        b[axis] = -(potential(plus, degree) - potential(minus, degree)) / (2 * h);
    }
    return b;
}

const Vec3 kTestPositions[] = {
    {6878e3, 0, 0},
    {0, 6878e3, 0},
    {4000e3, -3000e3, 4500e3},
    {-2500e3, 5200e3, -3700e3},
    {1200e3, 800e3, 6700e3},
    {-900e3, -1100e3, -6750e3},
    {5000e3, 4700e3, 300e3},
};

}

TEST(Geomag, MatchesGradientOfIndependentPotentialForEveryDegree) {
    for (const std::uint32_t degree : {1U, 2U, 3U}) {
        for (const Vec3& r : kTestPositions) {
            const Vec3 expected = field_from_potential(r, static_cast<int>(degree));
            const Vec3 actual = geomagnetic_field_ecef(r, degree);
            EXPECT_NEAR(actual.x, expected.x, 2e-11) << "degree " << degree;
            EXPECT_NEAR(actual.y, expected.y, 2e-11) << "degree " << degree;
            EXPECT_NEAR(actual.z, expected.z, 2e-11) << "degree " << degree;
        }
    }
}

TEST(Geomag, DegreeOneIsTheTiltedDipole) {
    const Vec3 moment = Vec3{-1450.9, 4652.5, -29404.8} * 1e-9;
    for (const Vec3& r : kTestPositions) {
        const Vec3 unit = normalized(r);
        const double scale = std::pow(kGeomagReferenceRadiusM / norm(r), 3);
        const Vec3 expected = (unit * (3.0 * dot(moment, unit)) - moment) * scale;
        const Vec3 actual = geomagnetic_field_ecef(r, 1);
        EXPECT_NEAR(norm(actual - expected), 0.0, 1e-14);
    }
}

TEST(Geomag, IsFiniteOnThePolarAxisAndHasPlausibleMagnitude) {
    const Vec3 north = geomagnetic_field_ecef({0, 0, 6878e3}, 3);
    const Vec3 near_north = geomagnetic_field_ecef({1.0, 1.0, 6878e3}, 3);
    EXPECT_TRUE(std::isfinite(north.x) && std::isfinite(north.y) && std::isfinite(north.z));
    EXPECT_NEAR(norm(north - near_north), 0.0, 1e-10) << "continuous across the pole";
    EXPECT_LT(north.z, 0.0) << "field points into the Earth near the north pole";
    for (const Vec3& r : kTestPositions) {
        const double magnitude = norm(geomagnetic_field_ecef(r, 3));
        EXPECT_GT(magnitude, 1.5e-5);
        EXPECT_LT(magnitude, 5.5e-5);
    }
    EXPECT_EQ(norm(geomagnetic_field_ecef({0, 0, 0}, 3)), 0.0);
}

TEST(Geomag, DegreeIsClampedAndHigherDegreesChangeTheField) {
    const Vec3 r{4000e3, -3000e3, 4500e3};
    const Vec3 d1 = geomagnetic_field_ecef(r, 1);
    const Vec3 d2 = geomagnetic_field_ecef(r, 2);
    const Vec3 d3 = geomagnetic_field_ecef(r, 3);
    EXPECT_EQ(norm(geomagnetic_field_ecef(r, 0) - d1), 0.0);
    EXPECT_EQ(norm(geomagnetic_field_ecef(r, 9) - d3), 0.0);
    EXPECT_GT(norm(d2 - d1), 1e-7);
    EXPECT_GT(norm(d3 - d2), 1e-7);
}

namespace {

OrbitState circular(double radius, double inclination) {
    const double speed = std::sqrt(kEarthMuM3S2 / radius);
    return {{radius, 0, 0}, {0, speed * std::cos(inclination), speed * std::sin(inclination)}};
}

}

TEST(Orbit, Rk4ConservesEnergyAndRadiusOverOneOrbit) {
    const double radius = kEarthRadiusM + 500e3;
    OrbitState state = circular(radius, 0.9);
    auto energy = [](const OrbitState& s) { return 0.5 * norm_sq(s.v_eci_mps) - kEarthMuM3S2 / norm(s.r_eci_m); };
    const double e0 = energy(state);
    for (int i = 0; i < 5677; ++i) {
        state = propagate_orbit_rk4(state, 1.0);
        ASSERT_NEAR(norm(state.r_eci_m), radius, 12e3) << "J2 perturbs the radius by a few km only";
    }
    EXPECT_NEAR(energy(state) / e0, 1.0, 2e-3);
}

TEST(Orbit, J2NodalRegressionMatchesAnalyticRate) {
    const double radius = kEarthRadiusM + 500e3;
    const double inclination = 97.4 * kDegToRad;
    OrbitState state = circular(radius, inclination);
    auto node = [](const OrbitState& s) {
        const Vec3 h = cross(s.r_eci_m, s.v_eci_mps);
        return std::atan2(h.x, -h.y);
    };
    const double node0 = node(state);
    const double duration = 10 * 5677.0;
    for (int i = 0; i < static_cast<int>(duration); ++i) {
        state = propagate_orbit_rk4(state, 1.0);
    }
    const double measured_rate = (node(state) - node0) / duration;
    const double mean_motion = std::sqrt(kEarthMuM3S2 / (radius * radius * radius));
    const double analytic_rate =
        -1.5 * mean_motion * kEarthJ2 * (kEarthRadiusM / radius) * (kEarthRadiusM / radius) * std::cos(inclination);
    EXPECT_GT(analytic_rate, 0.0) << "retrograde orbit: node precesses eastward";
    EXPECT_NEAR(measured_rate / analytic_rate, 1.0, 0.03);
    EXPECT_NEAR(analytic_rate * 86400.0 * kRadToDeg, 0.9856, 0.05);
}

TEST(Orbit, PropagatorIsBoundedPerCallAndCatchesUp) {
    OrbitPropagator propagator;
    EXPECT_FALSE(propagator.advance_to(10.0)) << "no state loaded";
    propagator.set_state(circular(7e6, 0.5), 100.0);
    EXPECT_FALSE(propagator.advance_to(50.0)) << "time before the epoch";
    EXPECT_TRUE(propagator.advance_to(100.5));

    int calls = 0;
    while (!propagator.advance_to(300.9)) {
        ++calls;
        ASSERT_LT(calls, 10);
    }
    EXPECT_EQ(calls, 3);

    OrbitState reference = circular(7e6, 0.5);
    for (int i = 0; i < 200; ++i) {
        reference = propagate_orbit_rk4(reference, 1.0);
    }
    reference = propagate_orbit_rk4(reference, 0.9);
    EXPECT_NEAR(norm(propagator.state_at(300.9).r_eci_m - reference.r_eci_m), 0.0, 5.0);
}

TEST(Environment, FrameRotationsAndSunDirection) {
    const Vec3 v{1.0, 2.0, 3.0};
    for (const double gmst : {0.0, 0.7, 3.0, -2.0}) {
        const Vec3 back = ecef_to_eci(eci_to_ecef(v, gmst), gmst);
        EXPECT_NEAR(norm(back - v), 0.0, 1e-12);
    }
    const Vec3 rotated = eci_to_ecef({1, 0, 0}, kPi / 2);
    EXPECT_NEAR(rotated.x, 0.0, 1e-12);
    EXPECT_NEAR(rotated.y, -1.0, 1e-12);

    EXPECT_NEAR(norm(sun_direction_eci(1.234)), 1.0, 1e-12);
    EXPECT_NEAR(sun_direction_eci(0.0).x, 1.0, 1e-12) << "vernal equinox";
    EXPECT_NEAR(sun_direction_eci(kPi / 2).z, std::sin(kObliquityRad), 1e-12) << "summer solstice declination";
}

TEST(Guidance, NadirReferenceAxesAndRate) {
    const OrbitState state = circular(7e6, 0.9);
    const NadirReference reference = nadir_reference(state);
    ASSERT_TRUE(reference.valid);
    const Vec3 z_axis = rotate(reference.q_ref, {0, 0, 1});
    const Vec3 x_axis = rotate(reference.q_ref, {1, 0, 0});
    const Vec3 y_axis = rotate(reference.q_ref, {0, 1, 0});
    EXPECT_NEAR(norm(z_axis + normalized(state.r_eci_m)), 0.0, 1e-9) << "+Z points at nadir";
    EXPECT_NEAR(norm(x_axis - normalized(state.v_eci_mps)), 0.0, 1e-9) << "+X along velocity (circular orbit)";
    EXPECT_NEAR(norm(y_axis + normalized(cross(state.r_eci_m, state.v_eci_mps))), 0.0, 1e-9);

    const double dt = 1.0;
    const NadirReference later = nadir_reference(propagate_orbit_rk4(state, dt));
    const Vec3 measured = to_rotation_vector(conjugate(reference.q_ref) * later.q_ref) / dt;
    EXPECT_NEAR(norm(measured - reference.rate_ref_rps), 0.0, 2e-6);
    EXPECT_FALSE(nadir_reference({}).valid);
}
