#ifndef BITSIM_GEOMETRY_SHAPES_SPHERE_H
#define BITSIM_GEOMETRY_SHAPES_SPHERE_H

/**
 * \file
 * \brief A sphere in space.
 */

#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"

#include <cmath>
#include <stdexcept>

namespace bitsim
{
namespace geometry
{

///
/// \brief A sphere, with its centre at the origin of its frame. One of radius 0 is a point, as some
/// robots have where they touch the ground
///
class Sphere
{
  public:
    ///
    /// \param radius [m]
    /// \throws std::invalid_argument if it is negative
    ///
    explicit Sphere(real_t radius);

    ///
    /// \brief The radius [m]
    ///
    real_t radius() const noexcept { return radius_; }

    ///
    /// \brief The volume [m^3]
    ///
    real_t volume() const { return 4.0 / 3.0 * consts::maths::PI * radius_ * radius_ * radius_; }

  private:
    real_t radius_;
};

inline Sphere::Sphere(real_t radius) : radius_(radius)
{
    if (!std::isfinite(radius_) || radius_ < 0.0)
    {
        throw std::invalid_argument("Sphere: the radius must not be negative");
    }
}

} // namespace geometry
} // namespace bitsim

#endif // BITSIM_GEOMETRY_SHAPES_SPHERE_H
