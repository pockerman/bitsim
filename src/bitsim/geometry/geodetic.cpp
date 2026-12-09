#include "bitsim/geometry/geodetic.h"

#include <cmath>

namespace bitsim
{
namespace geometry
{

namespace
{
constexpr real_t PI = 3.14159265358979323846;
constexpr real_t E2 = WGS84_F * (2.0 - WGS84_F); // the first eccentricity squared

real_t radians(real_t degrees) { return degrees * PI / 180.0; }
real_t degrees(real_t radians) { return radians * 180.0 / PI; }
} // namespace

std::array<real_t, 3> geodetic_to_ecef(const Geodetic &place)
{
    const real_t lat = radians(place.latitude);
    const real_t lon = radians(place.longitude);
    const real_t s = std::sin(lat);
    // the radius of curvature in the prime vertical
    const real_t n = WGS84_A / std::sqrt(1.0 - E2 * s * s);
    const real_t r = (n + place.altitude) * std::cos(lat);
    return {r * std::cos(lon), r * std::sin(lon), (n * (1.0 - E2) + place.altitude) * s};
}

Geodetic ecef_to_geodetic(const std::array<real_t, 3> &ecef)
{
    const real_t x = ecef[0];
    const real_t y = ecef[1];
    const real_t z = ecef[2];
    const real_t p = std::hypot(x, y);
    const real_t lon = std::atan2(y, x);
    // the latitude by fixed-point iteration from the spherical guess: it converges to well under a
    // millimetre in a few steps near the surface
    real_t lat = std::atan2(z, p * (1.0 - E2));
    real_t h = 0.0;
    for (int i = 0; i < 10; ++i)
    {
        const real_t s = std::sin(lat);
        const real_t n = WGS84_A / std::sqrt(1.0 - E2 * s * s);
        h = p > 1.0e-9 ? p / std::cos(lat) - n : std::abs(z) - n * (1.0 - E2);
        lat = std::atan2(z, p * (1.0 - E2 * n / (n + h)));
    }
    return {degrees(lat), degrees(lon), h};
}

LocalTangentPlane::LocalTangentPlane(const Geodetic &origin)
    : origin_(origin), origin_ecef_(geodetic_to_ecef(origin))
{
    const real_t lat = radians(origin.latitude);
    const real_t lon = radians(origin.longitude);
    const real_t sl = std::sin(lat);
    const real_t cl = std::cos(lat);
    const real_t so = std::sin(lon);
    const real_t co = std::cos(lon);
    rotation_ << -so, co, 0.0, -sl * co, -sl * so, cl, cl * co, cl * so, sl;
}

std::array<real_t, 3> LocalTangentPlane::to_enu(const Geodetic &place) const
{
    const auto e = geodetic_to_ecef(place);
    const Eigen::Vector3d d(e[0] - origin_ecef_[0], e[1] - origin_ecef_[1], e[2] - origin_ecef_[2]);
    const Eigen::Vector3d enu = rotation_ * d;
    return {enu[0], enu[1], enu[2]};
}

Geodetic LocalTangentPlane::to_geodetic(const std::array<real_t, 3> &enu) const
{
    const Eigen::Vector3d d = rotation_.transpose() * Eigen::Vector3d(enu[0], enu[1], enu[2]);
    return ecef_to_geodetic(
        {origin_ecef_[0] + d[0], origin_ecef_[1] + d[1], origin_ecef_[2] + d[2]});
}

} // namespace geometry
} // namespace bitsim
