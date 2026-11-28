#include "fsw/gnc/geomag.hpp"

#include <cmath>

namespace fsw::gnc {

namespace {

constexpr double kNanoTesla = 1.0e-9;

constexpr double kG10 = -29404.8;
constexpr double kG11 = -1450.9;
constexpr double kH11 = 4652.5;
constexpr double kG20 = -2499.6;
constexpr double kG21 = 2982.0;
constexpr double kH21 = -2991.6;
constexpr double kG22 = 1677.0;
constexpr double kH22 = -734.6;
constexpr double kG30 = 1363.2;
constexpr double kG31 = -2381.2;
constexpr double kH31 = -82.1;
constexpr double kG32 = 1236.2;
constexpr double kH32 = 241.9;
constexpr double kG33 = 525.7;
constexpr double kH33 = -543.4;

constexpr double kSqrt3 = 1.7320508075688772;
constexpr double kSqrt6 = 2.449489742783178;
constexpr double kSqrt10 = 3.1622776601683795;
constexpr double kSqrt15 = 3.872983346207417;

struct FieldSum {
    double radial{0.0};
    double colatitude{0.0};
    double longitude{0.0};

    void add(int n, int m, double g, double h, double radius_ratio_pow, double cos_m, double sin_m, double p, double dp,
             double p_over_sin) {
        const double harmonic = g * cos_m + h * sin_m;
        radial += (n + 1) * radius_ratio_pow * harmonic * p;
        colatitude -= radius_ratio_pow * harmonic * dp;
        longitude -= radius_ratio_pow * m * (-g * sin_m + h * cos_m) * p_over_sin;
    }
};

}

Vec3 geomagnetic_field_ecef(const Vec3& r_ecef_m, std::uint32_t degree) {
    const double radius = norm(r_ecef_m);
    if (radius < 1.0) {
        return {};
    }
    const double rho = std::sqrt(r_ecef_m.x * r_ecef_m.x + r_ecef_m.y * r_ecef_m.y);
    const double c = r_ecef_m.z / radius;
    const double s = rho / radius;
    const double cos1 = rho > 1e-9 * radius ? r_ecef_m.x / rho : 1.0;
    const double sin1 = rho > 1e-9 * radius ? r_ecef_m.y / rho : 0.0;
    const double cos2 = cos1 * cos1 - sin1 * sin1;
    const double sin2 = 2.0 * sin1 * cos1;
    const double cos3 = cos2 * cos1 - sin2 * sin1;
    const double sin3 = sin2 * cos1 + cos2 * sin1;

    const double ratio = kGeomagReferenceRadiusM / radius;
    const double ratio3 = ratio * ratio * ratio;
    const double ratio4 = ratio3 * ratio;
    const double ratio5 = ratio4 * ratio;

    FieldSum sum{};
    sum.add(1, 0, kG10, 0.0, ratio3, 1.0, 0.0, c, -s, 0.0);
    sum.add(1, 1, kG11, kH11, ratio3, cos1, sin1, s, c, 1.0);
    if (degree >= 2) {
        sum.add(2, 0, kG20, 0.0, ratio4, 1.0, 0.0, 0.5 * (3.0 * c * c - 1.0), -3.0 * s * c, 0.0);
        sum.add(2, 1, kG21, kH21, ratio4, cos1, sin1, kSqrt3 * s * c, kSqrt3 * (c * c - s * s), kSqrt3 * c);
        sum.add(2, 2, kG22, kH22, ratio4, cos2, sin2, 0.5 * kSqrt3 * s * s, kSqrt3 * s * c, 0.5 * kSqrt3 * s);
    }
    if (degree >= 3) {
        sum.add(3, 0, kG30, 0.0, ratio5, 1.0, 0.0, 0.5 * c * (5.0 * c * c - 3.0), -1.5 * s * (5.0 * c * c - 1.0), 0.0);
        sum.add(3, 1, kG31, kH31, ratio5, cos1, sin1, 0.25 * kSqrt6 * s * (5.0 * c * c - 1.0),
                0.25 * kSqrt6 * c * (15.0 * c * c - 11.0), 0.25 * kSqrt6 * (5.0 * c * c - 1.0));
        sum.add(3, 2, kG32, kH32, ratio5, cos2, sin2, 0.5 * kSqrt15 * s * s * c,
                0.5 * kSqrt15 * s * (3.0 * c * c - 1.0), 0.5 * kSqrt15 * s * c);
        sum.add(3, 3, kG33, kH33, ratio5, cos3, sin3, 0.25 * kSqrt10 * s * s * s, 0.75 * kSqrt10 * s * s * c,
                0.25 * kSqrt10 * s * s);
    }

    const double horizontal = sum.radial * s + sum.colatitude * c;
    return Vec3{horizontal * cos1 - sum.longitude * sin1, horizontal * sin1 + sum.longitude * cos1,
                sum.radial * c - sum.colatitude * s} *
           kNanoTesla;
}

}
