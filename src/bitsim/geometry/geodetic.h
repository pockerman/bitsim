#ifndef BITSIM_GEOMETRY_GEODETIC_H
#define BITSIM_GEOMETRY_GEODETIC_H

#include "bitsim/bitsim_types.h"

#include <array>

namespace bitsim
{
namespace geometry
{

///
/// @brief A place on the Earth: its latitude and longitude [degrees], positive north and east,
/// and its height above the WGS84 ellipsoid [m]
///
struct Geodetic
{
    real_t latitude{0.0};
    real_t longitude{0.0};
    real_t altitude{0.0};
};

/// The semi-major axis of the WGS84 ellipsoid [m]
inline constexpr real_t WGS84_A = 6378137.0;

/// The flattening of the WGS84 ellipsoid
inline constexpr real_t WGS84_F = 1.0 / 298.257223563;

///
/// @brief The Earth-centred, Earth-fixed coordinates of the place [m]: x towards latitude and
/// longitude 0, z towards the north pole
///
std::array<real_t, 3> geodetic_to_ecef(const Geodetic &place);

///
/// @brief The place at the Earth-centred, Earth-fixed coordinates [m], to well under a millimetre
/// near the surface
///
Geodetic ecef_to_geodetic(const std::array<real_t, 3> &ecef);

/**
 * @class LocalTangentPlane
 * @brief East, north and up, in metres, from a place on the Earth: the frame a robot is
 * simulated in, and the place a GPS receiver reports in latitude, longitude and altitude.
 *
 * The plane touches the WGS84 ellipsoid at the origin. Over the few kilometres a robot drives,
 * its east and north are those of a map, and to_geodetic() and to_enu() undo each other to well
 * under a millimetre.
 */
class LocalTangentPlane
{
  public:
    explicit LocalTangentPlane(const Geodetic &origin);

    const Geodetic &origin() const noexcept { return origin_; }

    /// East, north and up from the origin [m]
    std::array<real_t, 3> to_enu(const Geodetic &place) const;

    /// The place at east, north and up from the origin [m]
    Geodetic to_geodetic(const std::array<real_t, 3> &enu) const;

  private:
    Geodetic origin_;
    std::array<real_t, 3> origin_ecef_;
    // the rows are east, north and up in Earth-centred, Earth-fixed coordinates
    RealMat3d rotation_;
};

} // namespace geometry
} // namespace bitsim

#endif // BITSIM_GEOMETRY_GEODETIC_H
