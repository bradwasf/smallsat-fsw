#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <type_traits>

namespace fsw {

inline constexpr double kPi = 3.14159265358979323846;
inline constexpr double kDegToRad = kPi / 180.0;
inline constexpr double kRadToDeg = 180.0 / kPi;

[[nodiscard]] constexpr double sqrt_c(double value) {
    if (!std::is_constant_evaluated()) {
        return std::sqrt(value);
    }
    if (value <= 0.0) {
        return 0.0;
    }
    double estimate = value > 1.0 ? value : 1.0;
    for (int i = 0; i < 64; ++i) {
        const double next = 0.5 * (estimate + value / estimate);
        if (next == estimate) {
            break;
        }
        estimate = next;
    }
    return estimate;
}

[[nodiscard]] constexpr double clamp(double value, double low, double high) {
    return value < low ? low : (value > high ? high : value);
}

[[nodiscard]] constexpr double abs_c(double value) {
    return value < 0.0 ? -value : value;
}

struct Vec3 {
    double x{0.0};
    double y{0.0};
    double z{0.0};

    [[nodiscard]] constexpr double operator[](std::size_t i) const { return i == 0 ? x : (i == 1 ? y : z); }
    [[nodiscard]] constexpr double& operator[](std::size_t i) { return i == 0 ? x : (i == 1 ? y : z); }

    constexpr Vec3& operator+=(const Vec3& o) {
        x += o.x;
        y += o.y;
        z += o.z;
        return *this;
    }
    constexpr Vec3& operator-=(const Vec3& o) {
        x -= o.x;
        y -= o.y;
        z -= o.z;
        return *this;
    }
    constexpr Vec3& operator*=(double s) {
        x *= s;
        y *= s;
        z *= s;
        return *this;
    }
};

[[nodiscard]] constexpr Vec3 operator+(const Vec3& a, const Vec3& b) {
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}
[[nodiscard]] constexpr Vec3 operator-(const Vec3& a, const Vec3& b) {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}
[[nodiscard]] constexpr Vec3 operator-(const Vec3& a) {
    return {-a.x, -a.y, -a.z};
}
[[nodiscard]] constexpr Vec3 operator*(const Vec3& a, double s) {
    return {a.x * s, a.y * s, a.z * s};
}
[[nodiscard]] constexpr Vec3 operator*(double s, const Vec3& a) {
    return a * s;
}
[[nodiscard]] constexpr Vec3 operator/(const Vec3& a, double s) {
    return {a.x / s, a.y / s, a.z / s};
}

[[nodiscard]] constexpr double dot(const Vec3& a, const Vec3& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}
[[nodiscard]] constexpr Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
[[nodiscard]] constexpr double norm_sq(const Vec3& a) {
    return dot(a, a);
}
[[nodiscard]] constexpr double norm(const Vec3& a) {
    return sqrt_c(norm_sq(a));
}

[[nodiscard]] constexpr Vec3 normalized(const Vec3& a, const Vec3& fallback = {0.0, 0.0, 0.0}) {
    const double n = norm(a);
    return n > 1e-300 ? a / n : fallback;
}

[[nodiscard]] inline double angle_between(const Vec3& a, const Vec3& b) {
    return std::atan2(norm(cross(a, b)), dot(a, b));
}

template <std::size_t R, std::size_t C>
struct Matrix {
    std::array<double, R * C> m{};

    [[nodiscard]] constexpr double operator()(std::size_t r, std::size_t c) const { return m[r * C + c]; }
    [[nodiscard]] constexpr double& operator()(std::size_t r, std::size_t c) { return m[r * C + c]; }

    [[nodiscard]] static constexpr Matrix identity() {
        static_assert(R == C);
        Matrix out{};
        for (std::size_t i = 0; i < R; ++i) {
            out(i, i) = 1.0;
        }
        return out;
    }

    [[nodiscard]] constexpr Matrix<C, R> transposed() const {
        Matrix<C, R> out{};
        for (std::size_t r = 0; r < R; ++r) {
            for (std::size_t c = 0; c < C; ++c) {
                out(c, r) = (*this)(r, c);
            }
        }
        return out;
    }

    constexpr Matrix& operator+=(const Matrix& o) {
        for (std::size_t i = 0; i < R * C; ++i) {
            m[i] += o.m[i];
        }
        return *this;
    }
};

template <std::size_t R, std::size_t C>
[[nodiscard]] constexpr Matrix<R, C> operator+(Matrix<R, C> a, const Matrix<R, C>& b) {
    a += b;
    return a;
}

template <std::size_t R, std::size_t C>
[[nodiscard]] constexpr Matrix<R, C> operator-(Matrix<R, C> a, const Matrix<R, C>& b) {
    for (std::size_t i = 0; i < R * C; ++i) {
        a.m[i] -= b.m[i];
    }
    return a;
}

template <std::size_t R, std::size_t C>
[[nodiscard]] constexpr Matrix<R, C> operator*(Matrix<R, C> a, double s) {
    for (std::size_t i = 0; i < R * C; ++i) {
        a.m[i] *= s;
    }
    return a;
}

template <std::size_t R, std::size_t K, std::size_t C>
[[nodiscard]] constexpr Matrix<R, C> operator*(const Matrix<R, K>& a, const Matrix<K, C>& b) {
    Matrix<R, C> out{};
    for (std::size_t r = 0; r < R; ++r) {
        for (std::size_t c = 0; c < C; ++c) {
            double sum = 0.0;
            for (std::size_t k = 0; k < K; ++k) {
                sum += a(r, k) * b(k, c);
            }
            out(r, c) = sum;
        }
    }
    return out;
}

using Mat3 = Matrix<3, 3>;

[[nodiscard]] constexpr Vec3 operator*(const Mat3& a, const Vec3& v) {
    return {a(0, 0) * v.x + a(0, 1) * v.y + a(0, 2) * v.z, a(1, 0) * v.x + a(1, 1) * v.y + a(1, 2) * v.z,
            a(2, 0) * v.x + a(2, 1) * v.y + a(2, 2) * v.z};
}

[[nodiscard]] constexpr Mat3 diag(const Vec3& d) {
    Mat3 out{};
    out(0, 0) = d.x;
    out(1, 1) = d.y;
    out(2, 2) = d.z;
    return out;
}

[[nodiscard]] constexpr Mat3 skew(const Vec3& a) {
    Mat3 out{};
    out(0, 1) = -a.z;
    out(0, 2) = a.y;
    out(1, 0) = a.z;
    out(1, 2) = -a.x;
    out(2, 0) = -a.y;
    out(2, 1) = a.x;
    return out;
}

[[nodiscard]] constexpr double determinant(const Mat3& a) {
    return a(0, 0) * (a(1, 1) * a(2, 2) - a(1, 2) * a(2, 1)) - a(0, 1) * (a(1, 0) * a(2, 2) - a(1, 2) * a(2, 0)) +
           a(0, 2) * (a(1, 0) * a(2, 1) - a(1, 1) * a(2, 0));
}

[[nodiscard]] constexpr bool invert(const Mat3& a, Mat3& out, double min_abs_det = 1e-300) {
    const double det = determinant(a);
    if (abs_c(det) < min_abs_det) {
        return false;
    }
    const double inv = 1.0 / det;
    Mat3 r{};
    r(0, 0) = (a(1, 1) * a(2, 2) - a(1, 2) * a(2, 1)) * inv;
    r(0, 1) = (a(0, 2) * a(2, 1) - a(0, 1) * a(2, 2)) * inv;
    r(0, 2) = (a(0, 1) * a(1, 2) - a(0, 2) * a(1, 1)) * inv;
    r(1, 0) = (a(1, 2) * a(2, 0) - a(1, 0) * a(2, 2)) * inv;
    r(1, 1) = (a(0, 0) * a(2, 2) - a(0, 2) * a(2, 0)) * inv;
    r(1, 2) = (a(0, 2) * a(1, 0) - a(0, 0) * a(1, 2)) * inv;
    r(2, 0) = (a(1, 0) * a(2, 1) - a(1, 1) * a(2, 0)) * inv;
    r(2, 1) = (a(0, 1) * a(2, 0) - a(0, 0) * a(2, 1)) * inv;
    r(2, 2) = (a(0, 0) * a(1, 1) - a(0, 1) * a(1, 0)) * inv;
    out = r;
    return true;
}

struct Quat {
    double w{1.0};
    double x{0.0};
    double y{0.0};
    double z{0.0};

    [[nodiscard]] constexpr Vec3 vec() const { return {x, y, z}; }
};

[[nodiscard]] constexpr Quat operator*(const Quat& a, const Quat& b) {
    return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}

[[nodiscard]] constexpr Quat conjugate(const Quat& q) {
    return {q.w, -q.x, -q.y, -q.z};
}

[[nodiscard]] constexpr double norm(const Quat& q) {
    return sqrt_c(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
}

[[nodiscard]] constexpr Quat normalized(const Quat& q) {
    const double n = norm(q);
    if (!(n > 1e-300)) {
        return {};
    }
    return {q.w / n, q.x / n, q.y / n, q.z / n};
}

[[nodiscard]] constexpr Vec3 rotate(const Quat& q, const Vec3& v) {
    const Vec3 u = q.vec();
    const Vec3 t = 2.0 * cross(u, v);
    return v + q.w * t + cross(u, t);
}

[[nodiscard]] constexpr Vec3 rotate_inverse(const Quat& q, const Vec3& v) {
    return rotate(conjugate(q), v);
}

[[nodiscard]] constexpr Mat3 to_matrix(const Quat& q) {
    Mat3 r{};
    r(0, 0) = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    r(0, 1) = 2.0 * (q.x * q.y - q.w * q.z);
    r(0, 2) = 2.0 * (q.x * q.z + q.w * q.y);
    r(1, 0) = 2.0 * (q.x * q.y + q.w * q.z);
    r(1, 1) = 1.0 - 2.0 * (q.x * q.x + q.z * q.z);
    r(1, 2) = 2.0 * (q.y * q.z - q.w * q.x);
    r(2, 0) = 2.0 * (q.x * q.z - q.w * q.y);
    r(2, 1) = 2.0 * (q.y * q.z + q.w * q.x);
    r(2, 2) = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
    return r;
}

[[nodiscard]] constexpr Quat from_matrix(const Mat3& r) {
    const double trace = r(0, 0) + r(1, 1) + r(2, 2);
    Quat q{};
    if (trace > 0.0) {
        const double s = 2.0 * sqrt_c(1.0 + trace);
        q = {0.25 * s, (r(2, 1) - r(1, 2)) / s, (r(0, 2) - r(2, 0)) / s, (r(1, 0) - r(0, 1)) / s};
    } else if (r(0, 0) > r(1, 1) && r(0, 0) > r(2, 2)) {
        const double s = 2.0 * sqrt_c(1.0 + r(0, 0) - r(1, 1) - r(2, 2));
        q = {(r(2, 1) - r(1, 2)) / s, 0.25 * s, (r(0, 1) + r(1, 0)) / s, (r(0, 2) + r(2, 0)) / s};
    } else if (r(1, 1) > r(2, 2)) {
        const double s = 2.0 * sqrt_c(1.0 + r(1, 1) - r(0, 0) - r(2, 2));
        q = {(r(0, 2) - r(2, 0)) / s, (r(0, 1) + r(1, 0)) / s, 0.25 * s, (r(1, 2) + r(2, 1)) / s};
    } else {
        const double s = 2.0 * sqrt_c(1.0 + r(2, 2) - r(0, 0) - r(1, 1));
        q = {(r(1, 0) - r(0, 1)) / s, (r(0, 2) + r(2, 0)) / s, (r(1, 2) + r(2, 1)) / s, 0.25 * s};
    }
    return normalized(q);
}

[[nodiscard]] inline Quat from_rotation_vector(const Vec3& rotation) {
    const double angle = norm(rotation);
    if (angle < 1e-8) {
        return normalized(Quat{1.0 - angle * angle / 8.0, 0.5 * rotation.x, 0.5 * rotation.y, 0.5 * rotation.z});
    }
    const double s = std::sin(0.5 * angle) / angle;
    return {std::cos(0.5 * angle), s * rotation.x, s * rotation.y, s * rotation.z};
}

[[nodiscard]] inline Vec3 to_rotation_vector(const Quat& q) {
    const double sign = q.w < 0.0 ? -1.0 : 1.0;
    const Vec3 v = q.vec() * sign;
    const double sin_half = norm(v);
    if (sin_half < 1e-12) {
        return 2.0 * v;
    }
    const double angle = 2.0 * std::atan2(sin_half, q.w * sign);
    return v * (angle / sin_half);
}

[[nodiscard]] inline double angle_between(const Quat& a, const Quat& b) {
    return norm(to_rotation_vector(conjugate(a) * b));
}

}
