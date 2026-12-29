#include "bitsim/geometry/pose.h"

#include "bitsim/extern/nlohmann/json/json.hpp"
#include "bitsim/geometry/rotations.h"

namespace bitsim
{
namespace geometry
{

Pose Pose::planar(real_t x, real_t y, real_t yaw)
{
    return Pose{RealColVec3d(x, y, 0.0), rot_z(yaw)};
}

Pose Pose::from_yaw_pitch_roll(const RealColVec3d &position, real_t yaw, real_t pitch, real_t roll)
{
    return Pose{position, geometry::from_yaw_pitch_roll({yaw, pitch, roll})};
}

Pose Pose::inverse() const
{
    const auto rt = RealMat3d(rotation.transpose());
    return Pose{-(rt * position), rt};
}

nlohmann::json Pose::to_json() const
{
    auto rows = nlohmann::json::array();
    for (int_t row = 0; row < rotation.rows(); ++row)
    {
        rows.push_back({rotation(row, 0), rotation(row, 1), rotation(row, 2)});
    }
    return {{"position", {position.x(), position.y(), position.z()}}, {"rotation", rows}};
}

Pose Pose::from_json(const nlohmann::json &value)
{
    Pose pose;
    const auto &position = value.at("position");
    const auto &rows = value.at("rotation");
    for (uint_t row = 0; row < 3; ++row)
    {
        pose.position(row) = position.at(row).get<real_t>();
        for (uint_t column = 0; column < 3; ++column)
        {
            pose.rotation(row, column) = rows.at(row).at(column).get<real_t>();
        }
    }
    return pose;
}

Pose operator*(const Pose &a_b, const Pose &b_c)
{
    return Pose{a_b.to_parent(b_c.position), a_b.rotation * b_c.rotation};
}

} // namespace geometry
} // namespace bitsim
