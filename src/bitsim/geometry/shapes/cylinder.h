#ifndef BITSIM_GEOMETRY_SHAPES_CYLINDER_H
#define BITSIM_GEOMETRY_SHAPES_CYLINDER_H

/**
 * \file
 * \brief A cylinder in space.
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
/// \brief A cylinder along the z axis, with its centre at the origin of its frame
///
class Cylinder
{
  public:
    ///
    /// \param radius [m]
    /// \param length [m]
    /// \throws std::invalid_argument if one is not larger than consts::TOLERANCE
    ///
    Cylinder(real_t radius, real_t length);

    ///
    /// \brief The radius [m]
    ///
    real_t radius() const noexcept { return radius_; }

    ///
    /// \brief The length along z [m]
    ///
    real_t length() const noexcept { return length_; }

    ///
    /// \brief The volume [m^3]
    ///
    real_t volume() const { return consts::maths::PI * radius_ * radius_ * length_; }

  private:
    real_t radius_;
    real_t length_;
};

inline Cylinder::Cylinder(real_t radius, real_t length) : radius_(radius), length_(length)
{
    if (!std::isfinite(radius_) || radius_ <= consts::TOLERANCE || !std::isfinite(length_) ||
        length_ <= consts::TOLERANCE)
    {
        throw std::invalid_argument("Cylinder: the radius and the length must be positive");
    }
}

} // namespace geometry
} // namespace bitsim

#endif // BITSIM_GEOMETRY_SHAPES_CYLINDER_H
