#ifndef BITSIM_GEOMETRY_SHAPES_BOX_H
#define BITSIM_GEOMETRY_SHAPES_BOX_H

/**
 * \file
 * \brief A box in space.
 */

#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"

#include <stdexcept>

namespace bitsim
{
namespace geometry
{

///
/// \brief A box, with its centre at the origin of its frame and its sides along the axes
///
class Box
{
  public:
    ///
    /// \param size The sides along x, y and z [m]
    /// \throws std::invalid_argument if one is not larger than consts::TOLERANCE
    ///
    explicit Box(const RealColVec3d &size);

    ///
    /// \brief The sides along x, y and z [m]
    ///
    const RealColVec3d &size() const noexcept { return size_; }

    ///
    /// \brief The volume [m^3]
    ///
    real_t volume() const { return size_.prod(); }

  private:
    RealColVec3d size_;
};

inline Box::Box(const RealColVec3d &size) : size_(size)
{
    if (!size_.allFinite() || size_.minCoeff() <= consts::TOLERANCE)
    {
        throw std::invalid_argument("Box: the sides must be positive");
    }
}

} // namespace geometry
} // namespace bitsim

#endif // BITSIM_GEOMETRY_SHAPES_BOX_H
