#include <gtest/gtest.h>

#include <cmath>

#include "fsw/gnc/gyro_manager.hpp"
#include "fsw/gnc/mekf.hpp"
#include "sim/rng.hpp"

using namespace fsw;
using namespace fsw::gnc;

namespace {

constexpr double kArcsec = kDegToRad / 3600.0;

struct Truth {
    Quat q = normalized(Quat{0.3, -0.5, 0.2, 0.78});
    Vec3 rate{0.002, -0.001, 0.0015};
    Vec3 bias{3e-4, -2e-4, 1e-4};
    sim::Rng rng{42};
    double gyro_sigma = 4.4e-4;

    Vec3 step(double dt) {
        q = normalized(q * from_rotation_vector(rate * dt));
        return rate + bias + rng.normal3(gyro_sigma);
    }
};

}

TEST(Triad, RecoversAttitudeExactlyFromConsistentVectors) {
    const Quat truth = normalized(Quat{0.2, 0.6, -0.3, 0.7});
    const Vec3 v1_inertial = normalized(Vec3{0.2, -0.7, 0.5});
    const Vec3 v2_inertial = normalized(Vec3{-0.6, 0.1, 0.4});
    Quat estimate;
    ASSERT_TRUE(triad(rotate_inverse(truth, v1_inertial), rotate_inverse(truth, v2_inertial), v1_inertial, v2_inertial,
                      estimate));
    EXPECT_NEAR(angle_between(truth, estimate), 0.0, 1e-9);
}

TEST(Triad, TrustsThePrimaryVectorAndRejectsParallelGeometry) {
    const Quat truth = normalized(Quat{0.9, 0.1, 0.3, -0.2});
    const Vec3 v1 = normalized(Vec3{1, 0.2, 0});
    const Vec3 v2 = normalized(Vec3{0, 1, 0.3});
    const Vec3 noisy_secondary = normalized(rotate_inverse(truth, v2) + Vec3{0.05, -0.03, 0.04});
    Quat estimate;
    ASSERT_TRUE(triad(rotate_inverse(truth, v1), noisy_secondary, v1, v2, estimate));
    EXPECT_NEAR(norm(rotate(estimate, rotate_inverse(truth, v1)) - v1), 0.0, 1e-9);
    EXPECT_GT(angle_between(truth, estimate), 1e-3);

    EXPECT_FALSE(triad(v1, v1 * 1.0001, v1, v2, estimate));
    EXPECT_FALSE(triad(v1, v2, v2, v2, estimate));
}

TEST(Mekf, DoesNothingUntilInitialized) {
    Mekf filter;
    filter.propagate({0.1, 0, 0}, 0.01, {});
    EXPECT_FALSE(filter.update_vector({1, 0, 0}, {1, 0, 0}, 0.01));
    EXPECT_FALSE(filter.update_attitude(Quat{}, 0.01));
    EXPECT_FALSE(filter.initialized());
    EXPECT_EQ(filter.attitude().w, 1.0);
}

TEST(Mekf, PropagationFollowsGyroAndGrowsCovariance) {
    Mekf filter;
    filter.initialize(Quat{}, 1e-3, 1e-4);
    const Vec3 sigma0 = filter.attitude_sigma();
    for (int i = 0; i < 1000; ++i) {
        filter.propagate({0.0, 0.0, 0.01}, 0.01, {});
    }
    EXPECT_NEAR(norm(to_rotation_vector(filter.attitude()) - Vec3{0, 0, 0.1}), 0.0, 1e-9);
    EXPECT_GT(filter.attitude_sigma().x, sigma0.x) << "uncertainty grows without measurements";
    EXPECT_NEAR(filter.attitude_sigma().x, std::hypot(1e-3, 1e-4 * 10.0), 2e-4);
}

TEST(Mekf, StarTrackerUpdatesConvergeAttitudeAndGyroBias) {
    Truth truth;
    Mekf filter;
    sim::Rng noise{7};
    const double st_sigma = 20.0 * kArcsec;
    filter.initialize(truth.q * from_rotation_vector({0.02, -0.025, 0.01}), 3.0 * kDegToRad, 0.2 * kDegToRad);
    const MekfNoise model{6e-5, 2e-7};

    for (int i = 0; i < 60'000; ++i) {
        filter.propagate(truth.step(0.01), 0.01, model);
        if (i % 20 == 0) {
            filter.update_attitude(truth.q * from_rotation_vector(noise.normal3(st_sigma)), st_sigma);
        }
    }
    const double attitude_error = angle_between(truth.q, filter.attitude());
    const Vec3 bias_error = filter.bias() - truth.bias;
    EXPECT_LT(attitude_error, 30.0 * kArcsec);
    EXPECT_LT(norm(bias_error), 2e-5) << "bias estimated to better than 10% of its value";

    const Vec3 att_sigma = filter.attitude_sigma();
    const Vec3 bias_sigma = filter.bias_sigma();
    EXPECT_LT(attitude_error, 4.0 * norm(att_sigma));
    EXPECT_LT(norm(bias_error), 4.0 * norm(bias_sigma));
    EXPECT_LT(att_sigma.x, 20.0 * kArcsec) << "filter is tighter than a single measurement";
}

TEST(Mekf, VectorUpdatesReduceErrorAboutTheObservableAxesOnly) {
    const Quat truth{};
    const Vec3 reference{0.0, 0.0, 1.0};
    Mekf filter;
    filter.initialize(from_rotation_vector({0.001, -0.002, 0.05}), 0.1, 1e-6);
    for (int i = 0; i < 50; ++i) {
        ASSERT_TRUE(filter.update_vector(rotate_inverse(truth, reference), reference, 1e-3));
    }
    const Vec3 error = to_rotation_vector(conjugate(truth) * filter.attitude());
    EXPECT_NEAR(error.x, 0.0, 2e-4);
    EXPECT_NEAR(error.y, 0.0, 2e-4);
    EXPECT_NEAR(error.z, 0.05, 2e-3) << "rotation about the measured vector is unobservable";
    EXPECT_LT(filter.attitude_sigma().x, 1e-3);
    EXPECT_NEAR(filter.attitude_sigma().z, 0.1, 5e-3) << "prior uncertainty about the vector is (almost) kept";

    const Vec3 second{1.0, 0.0, 0.0};
    for (int i = 0; i < 50; ++i) {
        ASSERT_TRUE(filter.update_vector(rotate_inverse(truth, second), second, 1e-3));
    }
    EXPECT_LT(angle_between(truth, filter.attitude()), 5e-4);
}

TEST(Mekf, TwoVectorsAndGyroConvergeFromTriadLevelError) {
    Truth truth;
    truth.rate = {0.001, 0.0011, -0.0008};
    Mekf filter;
    sim::Rng noise{9};
    const Vec3 ref_a = normalized(Vec3{0.3, 0.5, 0.8});
    const Vec3 ref_b = normalized(Vec3{-0.7, 0.6, 0.1});
    const double sigma = 1.0 * kDegToRad;
    filter.initialize(truth.q * from_rotation_vector({0.1, 0.1, -0.1}), 10.0 * kDegToRad, 0.2 * kDegToRad);

    for (int i = 0; i < 120'000; ++i) {
        filter.propagate(truth.step(0.01), 0.01, {});
        if (i % 100 == 0) {
            filter.update_vector(normalized(rotate_inverse(truth.q, ref_a) + noise.normal3(sigma)), ref_a, sigma);
        }
        if (i % 100 == 50) {
            filter.update_vector(normalized(rotate_inverse(truth.q, ref_b) + noise.normal3(sigma)), ref_b, sigma);
        }
    }
    EXPECT_LT(angle_between(truth.q, filter.attitude()), 0.3 * kDegToRad);
    EXPECT_LT(norm(filter.bias() - truth.bias), 1e-4);
}

TEST(Mekf, CovarianceStaysSymmetricPositive) {
    Truth truth;
    Mekf filter;
    sim::Rng noise{3};
    filter.initialize(truth.q, 0.1, 1e-3);
    for (int i = 0; i < 50'000; ++i) {
        filter.propagate(truth.step(0.01), 0.01, {});
        if (i % 20 == 0) {
            filter.update_attitude(truth.q * from_rotation_vector(noise.normal3(1e-4)), 1e-4);
        }
    }
    const Mekf::Covariance& p = filter.covariance();
    for (std::size_t r = 0; r < 6; ++r) {
        EXPECT_GT(p(r, r), 0.0);
        for (std::size_t c = 0; c < 6; ++c) {
            EXPECT_DOUBLE_EQ(p(r, c), p(c, r));
            EXPECT_LE(p(r, c) * p(r, c), p(r, r) * p(c, c) * (1.0 + 1e-9));
        }
    }
}

TEST(Mekf, InnovationGateRejectsOutliersAndCountsThem) {
    Mekf filter;
    filter.initialize(Quat{}, 1e-4, 1e-6);
    const Quat before = filter.attitude();
    EXPECT_FALSE(filter.update_attitude(from_rotation_vector({0.09, 0, 0}), 1e-4));
    EXPECT_FALSE(filter.update_attitude(from_rotation_vector({0.09, 0, 0}), 1e-4));
    EXPECT_EQ(filter.consecutive_rejections(), 2U);
    EXPECT_EQ(angle_between(before, filter.attitude()), 0.0) << "rejected measurements leave the state untouched";

    EXPECT_TRUE(filter.update_attitude(from_rotation_vector({1e-4, 0, 0}), 1e-4));
    EXPECT_EQ(filter.consecutive_rejections(), 0U);
}

TEST(Mekf, SetBiasReopensBiasUncertaintyAndDecorrelates) {
    Truth truth;
    Mekf filter;
    filter.initialize(truth.q, 1e-3, 1e-3);
    for (int i = 0; i < 2000; ++i) {
        filter.propagate(truth.step(0.01), 0.01, {});
        if (i % 20 == 0) {
            filter.update_attitude(truth.q, 1e-4);
        }
    }
    EXPECT_NE(filter.covariance()(0, 3), 0.0);
    filter.set_bias({1e-3, 0, 0}, 5e-3);
    EXPECT_EQ(filter.bias().x, 1e-3);
    EXPECT_DOUBLE_EQ(filter.bias_sigma().y, 5e-3);
    EXPECT_EQ(filter.covariance()(0, 3), 0.0);
    EXPECT_EQ(filter.covariance()(4, 1), 0.0);
}

namespace {

struct FakeGyro final : hal::Gyro {
    Vec3 rate{};
    std::uint32_t counter{0};
    bool answer{true};
    bool advance{true};
    Result<hal::GyroSample> read() override {
        if (!answer) {
            return Error::kTimeout;
        }
        if (advance) {
            ++counter;
        }
        return hal::GyroSample{rate, counter};
    }
};

}

TEST(GyroManager, TracksFreshnessFrozenSamplesAndDisagreement) {
    FakeGyro a;
    FakeGyro b;
    GyroManager manager{{&a, &b}};
    a.rate = {0.01, 0, 0};
    b.rate = {0.01, 0, 0.002};

    for (int i = 0; i < 500; ++i) {
        a.rate.x += 1e-9;
        b.rate.x += 1e-9;
        manager.sample(0.01);
    }
    EXPECT_TRUE(manager.fresh());
    EXPECT_TRUE(manager.both_fresh());
    EXPECT_EQ(manager.unit(0).sample_count, 500U);
    EXPECT_EQ(manager.unit(0).frozen_samples, 0U);
    EXPECT_NEAR(manager.disagreement_rps(), 0.002, 1e-4) << "low-passed |a - b|";
    EXPECT_NEAR(manager.rate_rps().x, 0.01, 1e-5);

    for (int i = 0; i < 30; ++i) {
        b.rate.x += 1e-9;
        manager.sample(0.01);
    }
    EXPECT_EQ(manager.unit(0).frozen_samples, 30U);
    EXPECT_EQ(manager.unit(1).frozen_samples, 0U);

    a.answer = false;
    manager.sample(0.01);
    EXPECT_FALSE(manager.fresh());
    EXPECT_FALSE(manager.both_fresh());
    EXPECT_EQ(manager.unit(0).sample_count, 530U);
    EXPECT_NEAR(manager.rate_rps().x, 0.01, 1e-5);

    a.answer = true;
    a.advance = false;
    manager.sample(0.01);
    EXPECT_FALSE(manager.fresh());
}

TEST(GyroManager, SelectionAndHealthAreExternallyControlled) {
    FakeGyro a;
    FakeGyro b;
    GyroManager manager{{&a, &b}};
    b.rate = {0, 0.5, 0};
    manager.sample(0.01);
    EXPECT_EQ(manager.selected(), 0);
    EXPECT_TRUE(manager.available());

    manager.set_healthy(0, false);
    EXPECT_FALSE(manager.available()) << "the manager does not switch on its own";
    manager.select(1);
    EXPECT_TRUE(manager.available());
    EXPECT_EQ(manager.rate_rps().y, 0.5);
    manager.select(7);
    EXPECT_EQ(manager.selected(), 1) << "invalid unit ignored";
}
