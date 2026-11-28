#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

#include "fsw/gnc/control.hpp"

using namespace fsw;
using namespace fsw::gnc;

namespace {

Vec3 body_torque(const std::array<double, kWheelCount>& motor) {
    Vec3 torque{};
    for (std::size_t i = 0; i < kWheelCount; ++i) {
        torque -= kWheelAxesBody[i] * motor[i];
    }
    return torque;
}

const std::array<double, kWheelCount> kStopped{};

}

TEST(Spacecraft, PyramidGeometry) {
    for (const Vec3& axis : kWheelAxesBody) {
        EXPECT_NEAR(norm(axis), 1.0, 1e-12);
    }
    for (std::size_t r = 0; r < 3; ++r) {
        for (std::size_t c = 0; c < 3; ++c) {
            double sum = 0.0;
            for (const Vec3& axis : kWheelAxesBody) {
                sum += axis[r] * axis[c];
            }
            EXPECT_NEAR(sum, r == c ? 4.0 / 3.0 : 0.0, 1e-12);
        }
    }
}

TEST(WheelAllocator, FourWheelsProduceTheRequestedTorqueWithMinimumNorm) {
    const WheelAllocator allocator;
    const Vec3 request{1.0e-4, -2.0e-4, 0.5e-4};
    const auto result = allocator.allocate(request, kStopped, 0.0, 0.0, kWheelMaxTorqueNm);
    EXPECT_FALSE(result.saturated);
    EXPECT_NEAR(norm(body_torque(result.motor_torque_nm) - request), 0.0, 1e-15);
    const auto& m = result.motor_torque_nm;
    EXPECT_NEAR(m[0] - m[1] + m[2] - m[3], 0.0, 1e-15);
}

TEST(WheelAllocator, ReconfiguresForAnySingleWheelFailure) {
    const Vec3 request{1.0e-4, -2.0e-4, 0.5e-4};
    for (std::size_t failed = 0; failed < kWheelCount; ++failed) {
        WheelAllocator allocator;
        allocator.set_enabled_mask(static_cast<std::uint8_t>(0x0F & ~(1U << failed)));
        EXPECT_EQ(allocator.enabled_count(), 3);
        EXPECT_FALSE(allocator.is_enabled(failed));
        const auto result = allocator.allocate(request, kStopped, 100.0, 0.02, kWheelMaxTorqueNm);
        EXPECT_EQ(result.motor_torque_nm[failed], 0.0) << "failed wheel must receive no command";
        EXPECT_NEAR(norm(body_torque(result.motor_torque_nm) - request), 0.0, 1e-15)
            << "three wheels still produce the full torque, failed wheel " << failed;
    }
}

TEST(WheelAllocator, TwoWheelsGiveBestEffortInTheirPlane) {
    WheelAllocator allocator;
    allocator.set_enabled_mask(0x0C);
    EXPECT_EQ(allocator.enabled_count(), 2);
    const Vec3 reachable = kWheelAxesBody[2] * 1e-4 - kWheelAxesBody[3] * 0.5e-4;
    auto result = allocator.allocate(reachable, kStopped, 0.0, 0.0, kWheelMaxTorqueNm);
    EXPECT_NEAR(norm(body_torque(result.motor_torque_nm) - reachable) / norm(reachable), 0.0, 5e-3);
    const Vec3 unreachable = normalized(cross(kWheelAxesBody[2], kWheelAxesBody[3])) * 1e-4;
    result = allocator.allocate(unreachable, kStopped, 0.0, 0.0, kWheelMaxTorqueNm);
    EXPECT_LT(norm(body_torque(result.motor_torque_nm)), 1e-9);
}

TEST(WheelAllocator, SaturationScalesAllWheelsAndKeepsDirection) {
    const WheelAllocator allocator;
    const Vec3 request{0.02, -0.01, 0.015};
    const auto result = allocator.allocate(request, kStopped, 100.0, 0.02, kWheelMaxTorqueNm);
    EXPECT_TRUE(result.saturated);
    double largest = 0.0;
    for (const double torque : result.motor_torque_nm) {
        largest = std::max(largest, std::fabs(torque));
    }
    EXPECT_NEAR(largest, kWheelMaxTorqueNm, 1e-15);
    const Vec3 delivered = body_torque(result.motor_torque_nm);
    EXPECT_NEAR(norm(cross(normalized(delivered), normalized(request))), 0.0, 1e-12) << "same direction";
    EXPECT_LT(norm(delivered), norm(request));
}

TEST(WheelAllocator, NullSpaceBiasMovesWheelsWithoutTorquingTheBody) {
    const WheelAllocator allocator;
    const Vec3 request{1e-5, 2e-5, -1e-5};
    const auto result = allocator.allocate(request, kStopped, 100.0, 0.02, kWheelMaxTorqueNm);
    EXPECT_NEAR(norm(body_torque(result.motor_torque_nm) - request), 0.0, 1e-15);
    const auto base = allocator.allocate(request, kStopped, 0.0, 0.0, kWheelMaxTorqueNm);
    EXPECT_GT(result.motor_torque_nm[0], base.motor_torque_nm[0]);
    EXPECT_LT(result.motor_torque_nm[1], base.motor_torque_nm[1]);
    const std::array<double, kWheelCount> at_bias{100.0, -100.0, 100.0, -100.0};
    const auto settled = allocator.allocate(request, at_bias, 100.0, 0.02, kWheelMaxTorqueNm);
    for (std::size_t i = 0; i < kWheelCount; ++i) {
        EXPECT_NEAR(settled.motor_torque_nm[i], base.motor_torque_nm[i], 1e-15);
    }
    EXPECT_NEAR(norm(wheel_momentum_body(at_bias)), 0.0, 1e-15) << "the bias pattern carries no net momentum";
}

TEST(MomentumDump, TorqueOpposesMomentumPerpendicularToField) {
    const Vec3 momentum{2e-3, -1e-3, 3e-3};
    const Vec3 field{1.5e-5, 2.5e-5, -1.0e-5};
    const double gain = 1e-4;
    const Vec3 dipole = momentum_dump_dipole(momentum, field, gain, 10.0);
    const Vec3 torque = cross(dipole, field);
    const Vec3 unit_field = normalized(field);
    const Vec3 perpendicular = momentum - unit_field * dot(momentum, unit_field);
    EXPECT_NEAR(norm(torque + perpendicular * gain), 0.0, 1e-15);
    EXPECT_LT(dot(torque, momentum), 0.0) << "the torque removes momentum";

    const Vec3 limited = momentum_dump_dipole(momentum, field, 100.0, kMtqMaxDipoleAm2);
    EXPECT_NEAR(std::max({std::fabs(limited.x), std::fabs(limited.y), std::fabs(limited.z)}), kMtqMaxDipoleAm2, 1e-12);
    EXPECT_NEAR(norm(cross(normalized(limited), normalized(dipole))), 0.0, 1e-9);
    EXPECT_EQ(norm(momentum_dump_dipole(momentum, {0, 0, 0}, gain, 1.0)), 0.0);
}

TEST(Bdot, CommandOpposesFieldRateAndRemovesRotationalEnergy) {
    BdotController controller;
    const double rate = 0.1;
    const double dt = 0.1;
    const double field_strength = 3e-5;
    double work = 0.0;
    for (int i = 0; i < 600; ++i) {
        const double angle = rate * dt * i;
        const Vec3 field{field_strength * std::cos(angle), -field_strength * std::sin(angle), 0.0};
        const Vec3 dipole = controller.update(field, dt, 2e5, kMtqMaxDipoleAm2);
        const Vec3 torque = cross(dipole, field);
        work += dot(torque, Vec3{0, 0, rate}) * dt;
        EXPECT_LE(std::fabs(dipole.x), kMtqMaxDipoleAm2 + 1e-12);
    }
    EXPECT_LT(work, 0.0) << "B-dot must do negative work on the spin";

    BdotController still;
    Vec3 dipole{};
    for (int i = 0; i < 200; ++i) {
        dipole = still.update({1e-5, 2e-5, -3e-5}, dt, 2e5, kMtqMaxDipoleAm2);
    }
    EXPECT_EQ(norm(dipole), 0.0);
}

TEST(SunPointing, TorqueTurnsArrayNormalTowardsSunAndDampsRates) {
    const PdGains gains{0.05, 1.0, 0.02};
    Vec3 torque = sun_pointing_torque({0, 1, 0}, true, {}, kSunAxisBody, kInertiaKgM2, gains);
    EXPECT_GT(torque.z, 0.0);
    EXPECT_NEAR(torque.x, 0.0, 1e-15);
    EXPECT_NEAR(torque.y, 0.0, 1e-15);

    torque = sun_pointing_torque({1, 0, 0}, true, {}, kSunAxisBody, kInertiaKgM2, gains);
    EXPECT_NEAR(norm(torque), 0.0, 1e-15);

    torque = sun_pointing_torque({-1, 0, 0}, true, {}, kSunAxisBody, kInertiaKgM2, gains);
    EXPECT_GT(norm(torque), 0.0);
    EXPECT_TRUE(std::isfinite(norm(torque)));

    const Vec3 rate{0.01, -0.02, 0.005};
    torque = sun_pointing_torque({0, 1, 0}, false, rate, kSunAxisBody, kInertiaKgM2, gains);
    EXPECT_LT(dot(torque, rate), 0.0);
    EXPECT_NEAR(torque.x, -kInertiaKgM2.x * 2.0 * gains.damping * gains.bandwidth_rps * rate.x, 1e-15);
}

TEST(PointingController, TorqueOpposesAttitudeErrorAndTracksReferenceRate) {
    PointingController controller;
    const PdGains gains{0.2, 0.9, 0.0175};
    const Quat reference = normalized(Quat{0.9, 0.1, -0.3, 0.2});

    const Quat attitude = reference * from_rotation_vector({0, 0.01, 0});
    PointingCommand command = controller.update(attitude, reference, {}, {}, {}, kInertiaKgM2, gains, 0.0, 0.1);
    EXPECT_NEAR(command.error_rad, 0.01, 1e-12);
    EXPECT_NEAR(command.torque_nm.y, -kInertiaKgM2.y * 0.04 * 0.01, 1e-12);
    EXPECT_NEAR(command.torque_nm.x, 0.0, 1e-12);

    const Vec3 reference_rate{0, -1.1e-3, 0};
    command =
        controller.update(reference, reference, reference_rate, reference_rate, {}, kInertiaKgM2, gains, 0.0, 0.1);
    EXPECT_NEAR(norm(command.torque_nm), 0.0, 1e-9);
}

TEST(PointingController, LargeErrorsAreRateLimited) {
    PointingController controller;
    const PdGains gains{0.2, 0.9, 0.0175};
    const Quat far = from_rotation_vector({0, 0, 2.5});
    const PointingCommand command = controller.update(far, Quat{}, {}, {}, {}, kInertiaKgM2, gains, 0.0, 0.1);
    EXPECT_NEAR(command.error_rad, 2.5, 1e-9);
    const double max_accel = gains.max_rate_rps * 2.0 * gains.damping * gains.bandwidth_rps;
    EXPECT_NEAR(command.torque_nm.z, -kInertiaKgM2.z * max_accel, 1e-12);
}

TEST(PointingController, IntegralActionRemovesConstantDisturbanceAndIsClamped) {
    const PdGains gains{0.2, 0.9, 0.0175};
    const double disturbance = 1.5e-5;
    auto settle = [&](double integral_gain) {
        PointingController controller;
        double angle = 0.0;
        double rate = 0.0;
        for (int i = 0; i < 20'000; ++i) {
            const PointingCommand command = controller.update(from_rotation_vector({angle, 0, 0}), Quat{}, {rate, 0, 0},
                                                              {}, {}, kInertiaKgM2, gains, integral_gain, 0.1);
            rate += (command.torque_nm.x + disturbance) / kInertiaKgM2.x * 0.1;
            angle += rate * 0.1;
        }
        return angle;
    };
    const double pd_offset = settle(0.0);
    const double pid_offset = settle(0.002);
    EXPECT_NEAR(pd_offset, disturbance / (kInertiaKgM2.x * 0.04), 1e-5) << "PD leaves a steady offset";
    EXPECT_LT(std::fabs(pid_offset), 1e-6) << "integral action removes it";

    PointingController controller;
    PointingCommand command{};
    for (int i = 0; i < 100'000; ++i) {
        command =
            controller.update(from_rotation_vector({0.05, 0, 0}), Quat{}, {}, {}, {}, kInertiaKgM2, gains, 0.002, 0.1);
    }
    const double proportional = kInertiaKgM2.x * 0.04 * 0.05;
    EXPECT_NEAR(-command.torque_nm.x, proportional + kInertiaKgM2.x * PointingController::kMaxIntegralAccel, 1e-9);
}

TEST(WheelObserver, ResidualStaysSmallForHealthyWheelAndJumpsOnSeizure) {
    WheelObserver observer;
    double speed = 100.0;
    double residual = 0.0;
    for (int i = 0; i < 600; ++i) {
        const double torque = 2e-4 * std::sin(0.05 * i);
        speed += (torque - 1.2e-5) / kWheelInertiaKgM2 * 0.1;
        residual = observer.update(torque, speed, 0.1);
        ASSERT_LT(residual, 3.0);
    }
    double peak = 0.0;
    for (int i = 0; i < 20; ++i) {
        speed *= 0.5;
        peak = std::max(peak, observer.update(1e-4, speed, 0.1));
    }
    EXPECT_GT(peak, 50.0);

    WheelObserver saturated;
    for (int i = 0; i < 3000; ++i) {
        residual = saturated.update(kWheelMaxTorqueNm, kWheelMaxSpeedRps, 0.1);
    }
    EXPECT_LT(residual, 1.0);
}

TEST(LimitPreservingDirection, ScalesOnlyWhenNeeded) {
    bool saturated = false;
    const Vec3 small = limit_preserving_direction({0.1, -0.05, 0.02}, 0.2, saturated);
    EXPECT_FALSE(saturated);
    EXPECT_EQ(small.x, 0.1);
    const Vec3 large = limit_preserving_direction({0.4, -0.2, 0.1}, 0.2, saturated);
    EXPECT_TRUE(saturated);
    EXPECT_NEAR(large.x, 0.2, 1e-15);
    EXPECT_NEAR(large.y, -0.1, 1e-15);
    EXPECT_NEAR(large.z, 0.05, 1e-15);
}
