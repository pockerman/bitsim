#include "bitsim/geometry/origin.h"
#include "bitsim/utils/require.h"

namespace bitsim
{
namespace geometry
{

Pose to_pose(const Origin &origin)
{
    return Pose::from_yaw_pitch_roll(origin.xyz, origin.rpy.z(), origin.rpy.y(), origin.rpy.x());
}

void check_origin(const Origin &origin, const std::string &where)
{
    utils::require(origin.xyz.allFinite() && origin.rpy.allFinite(),
                   where + " has an origin that is not finite");
}

} // namespace geometry
} // namespace bitsim
