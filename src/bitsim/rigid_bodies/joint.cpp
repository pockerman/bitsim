#include "bitsim/rigid_bodies/joint.h"
#include "bitsim/bitsim_consts.h"
#include "bitsim/utils/require.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <string_view>
#include <utility>

namespace bitsim
{
namespace rb
{

namespace
{

constexpr std::array<std::pair<JointType, std::string_view>, 6> JOINT_TYPE_NAMES{
    {{JointType::REVOLUTE, "revolute"},
     {JointType::CONTINUOUS, "continuous"},
     {JointType::PRISMATIC, "prismatic"},
     {JointType::FIXED, "fixed"},
     {JointType::FLOATING, "floating"},
     {JointType::PLANAR, "planar"}}};

using utils::require;

void check_limit(const Joint &joint, const std::string &where)
{
    const bool needs_limit =
        joint.type == JointType::REVOLUTE || joint.type == JointType::PRISMATIC;
    require(joint.limit.has_value() || !needs_limit,
            where + " is " + to_string(joint.type) + " and must have a limit");
    if (!joint.limit)
    {
        return;
    }
    const JointLimit &limit = *joint.limit;
    require(std::isfinite(limit.lower) && std::isfinite(limit.upper) && limit.lower <= limit.upper,
            where + " must have a lower limit that is not above the upper one");
    require(std::isfinite(limit.effort) && limit.effort >= 0.0 && std::isfinite(limit.velocity) &&
                limit.velocity >= 0.0,
            where + " must have limits of effort and velocity that are not negative");
}

} // namespace

JointType joint_type(const std::string &name)
{
    const auto entry = std::find_if(JOINT_TYPE_NAMES.begin(), JOINT_TYPE_NAMES.end(),
                                    [&name](const auto &item) { return item.second == name; });
    require(entry != JOINT_TYPE_NAMES.end(), "there is no joint type '" + name + "'");
    return entry->first;
}

std::string to_string(JointType type)
{
    const auto entry = std::find_if(JOINT_TYPE_NAMES.begin(), JOINT_TYPE_NAMES.end(),
                                    [type](const auto &item) { return item.first == type; });
    require(entry != JOINT_TYPE_NAMES.end(), "a joint type without a name");
    return std::string(entry->second);
}

void check_joint(const Joint &joint)
{
    const std::string where = "the joint '" + joint.name + "'";
    geometry::check_origin(joint.origin, where);
    // Files of real robots have a zero axis on joints that have no use for one
    const bool needs_axis = joint.type != JointType::FIXED && joint.type != JointType::FLOATING;
    require(joint.axis.allFinite() && (joint.axis.norm() > consts::TOLERANCE || !needs_axis),
            where + " must have an axis that is not zero");
    check_limit(joint, where);
    if (joint.dynamics)
    {
        require(std::isfinite(joint.dynamics->damping) && joint.dynamics->damping >= 0.0 &&
                    std::isfinite(joint.dynamics->friction) && joint.dynamics->friction >= 0.0,
                where + " must have a damping and a friction that are not negative");
    }
    if (joint.mimic)
    {
        require(std::isfinite(joint.mimic->multiplier) && std::isfinite(joint.mimic->offset),
                where + " must mimic with values that are finite");
    }
}

} // namespace rb
} // namespace bitsim
