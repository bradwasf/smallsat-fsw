#include <gtest/gtest.h>

#include <cmath>

#include "fsw/core/math.hpp"

using namespace fsw;

namespace {

constexpr double kTol = 1e-12;

void expect_vec_near(const Vec3& a, const Vec3& b, double tol = kTol) {
    EXPECT_NEAR(a.x, b.x, tol);
    EXPECT_NEAR(a.y, b.y, tol);
    EXPECT_NEAR(a.z, b.z, tol);
}

static_assert(dot(Vec3{1, 2, 3}, Vec3{4, 5, 6}) == 32.0);
static_assert(cross(Vec3{1, 0, 0}, Vec3{0, 1, 0}).z == 1.0);
static_assert(norm(Vec3{3, 4, 0}) == 5.0);
static_assert(sqrt_c(2.0) * sqrt_c(2.0) > 1.999999999999 && sqrt_c(2.0) * sqrt_c(2.0) < 2.000000000001);
static_assert((Mat3::identity() * Vec3{1, 2, 3}).y == 2.0);
static_assert(determinant(diag(Vec3{2, 3, 4})) == 24.0);
static_assert((Quat{} * Quat{0, 1, 0, 0}).x == 1.0);
static_assert(abs_c(rotate(normalized(Quat{1, 0, 0, 1}), Vec3{1, 0, 0}).y - 1.0) < 1e-15);

}

TEST(Vec3, CrossProductIsOrthogonalAndAnticommutative) {
    const Vec3 a{0.3, -1.2, 2.5};
    const Vec3 b{-0.7, 0.4, 1.1};
    const Vec3 c = cross(a, b);
    EXPECT_NEAR(dot(c, a), 0.0, kTol);
    EXPECT_NEAR(dot(c, b), 0.0, kTol);
    expect_vec_near(cross(b, a), -c);
}

TEST(Vec3, NormalizedHandlesZeroVector) {
    expect_vec_near(normalized(Vec3{0, 0, 0}), Vec3{0, 0, 0});
    expect_vec_near(normalized(Vec3{0, 0, 0}, Vec3{1, 0, 0}), Vec3{1, 0, 0});
    EXPECT_NEAR(norm(normalized(Vec3{1e-7, 2e-7, -3e-7})), 1.0, kTol);
}

TEST(Vec3, AngleBetween) {
    EXPECT_NEAR(angle_between(Vec3{1, 0, 0}, Vec3{0, 2, 0}), kPi / 2, kTol);
    EXPECT_NEAR(angle_between(Vec3{1, 0, 0}, Vec3{-3, 0, 0}), kPi, kTol);
    EXPECT_NEAR(angle_between(Vec3{1, 0, 0}, Vec3{1, 1e-9, 0}), 1e-9, 1e-15) << "accurate for tiny angles";
}

TEST(Mat3, SkewMatchesCrossProduct) {
    const Vec3 a{0.3, -1.2, 2.5};
    const Vec3 b{-0.7, 0.4, 1.1};
    expect_vec_near(skew(a) * b, cross(a, b));
}

TEST(Mat3, InverseTimesMatrixIsIdentity) {
    Mat3 a{};
    a.m = {4, -2, 1, 3, 6, -4, 2, 1, 8};
    Mat3 inverse{};
    ASSERT_TRUE(invert(a, inverse));
    const Mat3 product = a * inverse;
    for (std::size_t r = 0; r < 3; ++r) {
        for (std::size_t c = 0; c < 3; ++c) {
            EXPECT_NEAR(product(r, c), r == c ? 1.0 : 0.0, 1e-12);
        }
    }
}

TEST(Mat3, SingularMatrixIsRejected) {
    Mat3 singular{};
    singular.m = {1, 2, 3, 2, 4, 6, 1, 0, 1};
    Mat3 out = Mat3::identity();
    EXPECT_FALSE(invert(singular, out, 1e-12));
    EXPECT_EQ(out(0, 0), 1.0) << "output untouched on failure";
}

TEST(Matrix, GenericMultiplyAndTranspose) {
    Matrix<2, 3> a{};
    a.m = {1, 2, 3, 4, 5, 6};
    const Matrix<3, 2> at = a.transposed();
    EXPECT_EQ(at(2, 1), 6.0);
    const Matrix<2, 2> aat = a * at;
    EXPECT_EQ(aat(0, 0), 14.0);
    EXPECT_EQ(aat(0, 1), 32.0);
    EXPECT_EQ(aat(1, 1), 77.0);
}

TEST(Quat, RotationMatchesMatrix) {
    const Quat q = normalized(Quat{0.7, -0.2, 0.5, 0.1});
    const Vec3 v{1.0, -2.0, 0.5};
    expect_vec_near(rotate(q, v), to_matrix(q) * v);
    expect_vec_near(rotate_inverse(q, rotate(q, v)), v);
}

TEST(Quat, ProductComposesRotations) {
    const Quat a = from_rotation_vector({0.3, 0.1, -0.4});
    const Quat b = from_rotation_vector({-0.2, 0.6, 0.1});
    const Vec3 v{0.2, 0.9, -1.4};
    expect_vec_near(rotate(a * b, v), rotate(a, rotate(b, v)));
}

TEST(Quat, MatrixRoundTripCoversAllShepperdBranches) {
    const Quat cases[] = {
        normalized(Quat{0.9, 0.1, 0.2, 0.3}),
        normalized(Quat{0.1, 0.9, 0.2, 0.3}),
        normalized(Quat{0.1, 0.2, 0.9, 0.3}),
        normalized(Quat{0.1, 0.2, 0.3, 0.9}),
        Quat{0, 1, 0, 0},
    };
    for (const Quat& q : cases) {
        const Quat back = from_matrix(to_matrix(q));
        EXPECT_NEAR(angle_between(q, back), 0.0, 1e-7);
    }
}

TEST(Quat, ExpLogRoundTrip) {
    const Vec3 rotations[] = {{0.1, -0.2, 0.3}, {1e-10, 0, 0}, {0, 0, 0}, {2.0, 1.0, -0.5}};
    for (const Vec3& rotation : rotations) {
        expect_vec_near(to_rotation_vector(from_rotation_vector(rotation)), rotation, 1e-12);
    }
    EXPECT_NEAR(norm(from_rotation_vector({1e-9, 1e-9, 1e-9})), 1.0, 1e-15);
}

TEST(Quat, KinematicsConvention) {
    const Quat q0 = from_rotation_vector({0.0, 0.0, 0.5});
    const Quat q1 = q0 * from_rotation_vector({0.0, 0.0, 0.01});
    expect_vec_near(to_rotation_vector(q1), {0.0, 0.0, 0.51}, 1e-12);
}

TEST(Quat, AngleBetweenIgnoresSign) {
    const Quat q = normalized(Quat{0.5, 0.5, -0.5, 0.5});
    const Quat negated{-q.w, -q.x, -q.y, -q.z};
    EXPECT_NEAR(angle_between(q, negated), 0.0, 1e-12);
    EXPECT_NEAR(angle_between(Quat{}, from_rotation_vector({0.2, 0, 0})), 0.2, 1e-12);
}

TEST(Quat, DegenerateNormalizeGivesIdentity) {
    const Quat q = normalized(Quat{0, 0, 0, 0});
    EXPECT_EQ(q.w, 1.0);
    EXPECT_EQ(q.x, 0.0);
}
