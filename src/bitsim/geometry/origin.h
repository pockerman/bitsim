#ifndef BITSIM_GEOMETRY_ORIGIN_H
#define BITSIM_GEOMETRY_ORIGIN_H

/**
 * \file
 * \brief Where a frame is in another one, as a position and three angles.
 */

#include "bitsim/bitsim_types.h"
#include "bitsim/geometry/pose.h"

#include <string>

namespace bitsim
{
namespace geometry
{

///
/// @brief Where a frame is in another one: a position and three angles, as robot files give it
///
/// @details A Pose says the same with a rotation matrix, which is what computing with frames needs.
/// An Origin keeps the numbers of the file: angles taken back from a matrix are not exactly those
/// that made it, and at a pitch of 90 degrees, which is common, they are not even unique.
/// to_pose() goes from the one to the other.
///
struct Origin
{
    /// @brief The same frame: no shift and no turn
    Origin() = default;

    /// @param xyz_ the position [m]
    /// @param rpy_ the angles [rad], none if left out
    Origin(const RealColVec3d &xyz_, const RealColVec3d &rpy_ = RealColVec3d::Zero());

    /// @brief The position [m]
    RealColVec3d xyz{RealColVec3d::Zero()};

    /// @brief Roll, pitch and yaw [rad]: turns about the fixed x, y and z axes, in this order
    RealColVec3d rpy{RealColVec3d::Zero()};
};

inline Origin::Origin(const RealColVec3d &xyz_, const RealColVec3d &rpy_) : xyz(xyz_), rpy(rpy_) {}

///
/// @brief The same as a Pose, to compose it with others: the pose of a link is that of its parent
/// times to_pose() of the origin of the joint between them
///
Pose to_pose(const Origin &origin);

///
/// @brief Check the numbers of an origin
/// @param origin the origin
/// @param where what it belongs to, for the message
/// @throws std::invalid_argument if one is not finite
///
void check_origin(const Origin &origin, const std::string &where);

} // namespace geometry
} // namespace bitsim

#endif // BITSIM_GEOMETRY_ORIGIN_H
