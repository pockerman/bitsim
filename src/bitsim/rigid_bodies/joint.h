#ifndef BITSIM_RIGID_BODIES_JOINT_H
#define BITSIM_RIGID_BODIES_JOINT_H

/**
 * \file
 * \brief What holds two links of a robot together.
 */

#include "bitsim/bitsim_types.h"
#include "bitsim/geometry/origin.h"

#include <optional>
#include <string>

namespace bitsim
{
namespace rb
{

///
/// @brief How a joint lets its child link move
///
enum class JointType
{
    /// @brief Turns about its axis, between limits
    REVOLUTE,
    /// @brief Turns about its axis without limits, as a wheel
    CONTINUOUS,
    /// @brief Slides along its axis, between limits
    PRISMATIC,
    /// @brief Does not move
    FIXED,
    /// @brief Moves freely in all six directions
    FLOATING,
    /// @brief Moves in the plane normal to its axis
    PLANAR
};

///
/// @brief The type by its name, such as "revolute"
/// @throws std::invalid_argument for another name
///
JointType joint_type(const std::string &name);

///
/// @brief The name of the type, as joint_type() takes it
///
std::string to_string(JointType type);

///
/// @brief How far, how hard and how fast a joint moves: in rad, N m and rad/s, or for a prismatic
/// joint in m, N and m/s
///
struct JointLimit
{
    real_t lower{0.0};
    real_t upper{0.0};
    real_t effort{0.0};
    real_t velocity{0.0};
};

///
/// @brief What resists the motion of a joint
///
struct JointDynamics
{
    /// @brief [N m s/rad], or [N s/m] for a prismatic joint
    real_t damping{0.0};

    /// @brief [N m], or [N] for a prismatic joint
    real_t friction{0.0};
};

///
/// @brief A joint that follows another: its position is multiplier times the other's, plus offset
///
struct JointMimic
{
    std::string joint;
    real_t multiplier{1.0};
    real_t offset{0.0};
};

///
/// @brief What joins two links, and how the child link may move in the parent's frame. The frame of
/// the child link is the frame of the joint
///
/// @details As a Link, it only describes the joint. The links are given by their names.
///
struct Joint
{
    Joint(const std::string &name_, JointType type_, const std::string &parent_,
          const std::string &child_);

    std::string name;
    JointType type;

    /// @brief The names of the two links
    std::string parent;
    std::string child;

    /// @brief The joint in the frame of the parent link, when the joint is at zero
    geometry::Origin origin{};

    /// @brief In the joint's frame; its length does not matter
    RealColVec3d axis{RealColVec3d::UnitX()};

    /// @brief Required for a revolute and a prismatic joint
    std::optional<JointLimit> limit{};

    std::optional<JointDynamics> dynamics{};
    std::optional<JointMimic> mimic{};
};

inline Joint::Joint(const std::string &name_, JointType type_, const std::string &parent_,
                    const std::string &child_)
    : name(name_), type(type_), parent(parent_), child(child_)
{
}

///
/// @throws std::invalid_argument for a value that is not finite, an axis of length zero on a joint
/// that is not fixed or floating, a revolute or prismatic joint without limits, a lower limit above
/// the upper one, or a negative effort, velocity, damping or friction
///
void check_joint(const Joint &joint);

} // namespace rb
} // namespace bitsim

#endif // BITSIM_RIGID_BODIES_JOINT_H
