#ifndef BITSIM_GEOMETRY_SHAPES_SHAPE_H
#define BITSIM_GEOMETRY_SHAPES_SHAPE_H

/**
 * \file
 * \brief Any of the shapes that a part of a robot can have.
 */

#include "bitsim/geometry/shapes/box.h"
#include "bitsim/geometry/shapes/cylinder.h"
#include "bitsim/geometry/shapes/mesh_file.h"
#include "bitsim/geometry/shapes/sphere.h"

#include <variant>

namespace bitsim
{
namespace geometry
{

///
/// \brief A shape in space, whichever it is. std::visit calls a function with the one it holds
///
using Shape = std::variant<Box, Cylinder, Sphere, MeshFile>;

} // namespace geometry
} // namespace bitsim

#endif // BITSIM_GEOMETRY_SHAPES_SHAPE_H
