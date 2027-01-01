#ifndef BITSIM_RIGID_BODIES_LINK_H
#define BITSIM_RIGID_BODIES_LINK_H

/**
 * \file
 * \brief A rigid part of a robot, and what it is made of.
 */

#include "bitsim/bitsim_types.h"
#include "bitsim/geometry/origin.h"
#include "bitsim/geometry/shapes/shape.h"

#include <optional>
#include <string>
#include <vector>

namespace bitsim
{
namespace rb
{

///
/// @brief How a shape looks. A material with only a name refers to the one of that name of
/// the robot
///
struct Material
{
    std::string name;

    /// @brief Red, green, blue and opacity, from 0 to 1
    std::optional<RealColVec4d> color{};

    /// @brief The file of an image
    std::optional<std::string> texture{};
};

///
/// @brief The mass of a link, and how it is spread
///
struct Inertial
{
    /// @brief The centre of mass, and the axes the inertia is given about, in the link's frame
    geometry::Origin origin{};

    /// @brief The mass [kg]
    real_t mass{0.0};

    /// @brief The inertia about the centre of mass [kg m^2], a symmetric matrix
    RealMat3d inertia{RealMat3d::Zero()};
};

///
/// @brief A shape of a link that is seen
///
struct VisualShape
{
    geometry::Shape geometry;
    geometry::Origin origin{};
    std::optional<Material> material{};

    /// @brief Its name, which a file may leave out
    std::string name{};
};

///
/// @brief A shape of a link that touches things
///
struct CollisionShape
{
    geometry::Shape geometry;
    geometry::Origin origin{};

    /// @brief Its name, which a file may leave out
    std::string name{};
};

///
/// @brief A rigid part of a robot: one body, with its mass and its shapes, in a frame of its own
///
/// @details A robot is links held together by joints. A Link only describes the part, whatever file
/// or program it comes from, and however it is simulated.
///
struct Link
{
    explicit Link(const std::string &name_) : name(name_) {}

    std::string name;

    /// @brief None for a link that is only a frame
    std::optional<Inertial> inertial{};

    std::vector<VisualShape> visuals{};
    std::vector<CollisionShape> collisions{};
};

///
/// @throws std::invalid_argument for a color out of [0, 1]
///
void check_material(const Material &material);

///
/// @throws std::invalid_argument for a value that is not finite, a negative mass, or an inertia
/// that is not symmetric or has a negative diagonal
///
void check_link(const Link &link);

} // namespace rb
} // namespace bitsim

#endif // BITSIM_RIGID_BODIES_LINK_H
