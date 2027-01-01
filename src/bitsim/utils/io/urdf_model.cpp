#include "bitsim/utils/io/urdf_model.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <set>
#include <stdexcept>
#include <string_view>
#include <utility>

namespace bitsim
{
namespace utils::io
{

namespace
{

constexpr std::array<std::pair<URDFJointType, std::string_view>, 6> JOINT_TYPE_NAMES{
    {{URDFJointType::REVOLUTE, "revolute"},
     {URDFJointType::CONTINUOUS, "continuous"},
     {URDFJointType::PRISMATIC, "prismatic"},
     {URDFJointType::FIXED, "fixed"},
     {URDFJointType::FLOATING, "floating"},
     {URDFJointType::PLANAR, "planar"}}};

// How far apart two entries of an inertia matrix that should be equal may be, relative to its
// largest entry
constexpr real_t SYMMETRY_TOLERANCE = 1.0e-9;

void require(bool condition, const std::string &message)
{
    if (!condition)
    {
        throw std::invalid_argument("URDF: " + message);
    }
}

template <typename Items> auto find_by_name(Items &items, const std::string &name)
{
    return std::find_if(items.begin(), items.end(),
                        [&name](const auto &item) { return item.name == name; });
}

template <typename Item>
void check_new_name(const std::vector<Item> &items, const std::string &name,
                    const std::string &kind)
{
    require(!name.empty(), "a " + kind + " without a name");
    require(find_by_name(items, name) == items.end(), "two of the name '" + name + "', a " + kind);
}

template <typename Item>
const Item &get_by_name(const std::vector<Item> &items, const std::string &name,
                        const std::string &kind)
{
    const auto item = find_by_name(items, name);
    if (item == items.end())
    {
        throw std::out_of_range("URDF: there is no " + kind + " '" + name + "'");
    }
    return *item;
}

template <typename Item>
void replace_by_name(std::vector<Item> &items, const Item &item, const std::string &kind)
{
    get_by_name(items, item.name, kind);
    *find_by_name(items, item.name) = item;
}

void check_origin(const URDFOrigin &origin, const std::string &where)
{
    require(origin.xyz.allFinite() && origin.rpy.allFinite(),
            where + " has an origin that is not finite");
}

void check_material(const URDFMaterial &material)
{
    if (material.color)
    {
        require(material.color->allFinite() && material.color->minCoeff() >= 0.0 &&
                    material.color->maxCoeff() <= 1.0,
                "the color of the material '" + material.name + "' must be from 0 to 1");
    }
}

void check_inertial(const URDFInertial &inertial, const std::string &where)
{
    check_origin(inertial.origin, where);
    require(std::isfinite(inertial.mass) && inertial.mass >= 0.0,
            where + " must have a mass that is not negative");
    require(inertial.inertia.allFinite(), where + " has an inertia that is not finite");
    const real_t tolerance = SYMMETRY_TOLERANCE * inertial.inertia.cwiseAbs().maxCoeff();
    require((inertial.inertia - inertial.inertia.transpose()).cwiseAbs().maxCoeff() <= tolerance,
            where + " must have a symmetric inertia");
    require(inertial.inertia.diagonal().minCoeff() >= 0.0,
            where + " must have moments of inertia that are not negative");
}

void check_link(const URDFLink &link)
{
    const std::string where = "the link '" + link.name + "'";
    if (link.inertial)
    {
        check_inertial(*link.inertial, where);
    }
    for (const auto &visual : link.visuals)
    {
        check_origin(visual.origin, where);
        if (visual.material)
        {
            check_material(*visual.material);
        }
    }
    for (const auto &collision : link.collisions)
    {
        check_origin(collision.origin, where);
    }
}

void check_limit(const URDFJoint &joint, const std::string &where)
{
    const bool needs_limit =
        joint.type == URDFJointType::REVOLUTE || joint.type == URDFJointType::PRISMATIC;
    require(joint.limit.has_value() || !needs_limit,
            where + " is " + to_string(joint.type) + " and must have a limit");
    if (!joint.limit)
    {
        return;
    }
    const URDFLimit &limit = *joint.limit;
    require(std::isfinite(limit.lower) && std::isfinite(limit.upper) && limit.lower <= limit.upper,
            where + " must have a lower limit that is not above the upper one");
    require(std::isfinite(limit.effort) && limit.effort >= 0.0 && std::isfinite(limit.velocity) &&
                limit.velocity >= 0.0,
            where + " must have limits of effort and velocity that are not negative");
}

void check_joint(const URDFJoint &joint)
{
    const std::string where = "the joint '" + joint.name + "'";
    check_origin(joint.origin, where);
    // Files of real robots have a zero axis on joints that have no use for one
    const bool needs_axis =
        joint.type != URDFJointType::FIXED && joint.type != URDFJointType::FLOATING;
    require(joint.axis.allFinite() && (joint.axis.norm() > 0.0 || !needs_axis),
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

} // namespace

geometry::Pose URDFOrigin::pose() const
{
    return geometry::Pose::from_yaw_pitch_roll(xyz, rpy.z(), rpy.y(), rpy.x());
}

URDFBox::URDFBox(const RealColVec3d &size_) : size(size_)
{
    require(size.allFinite() && size.minCoeff() > 0.0, "the sides of a box must be positive");
}

URDFCylinder::URDFCylinder(real_t radius_, real_t length_) : radius(radius_), length(length_)
{
    require(std::isfinite(radius) && radius > 0.0 && std::isfinite(length) && length > 0.0,
            "the radius and the length of a cylinder must be positive");
}

URDFSphere::URDFSphere(real_t radius_) : radius(radius_)
{
    require(std::isfinite(radius) && radius >= 0.0, "the radius of a sphere must not be negative");
}

URDFMesh::URDFMesh(const std::string &filename_, const RealColVec3d &scale_)
    : filename(filename_), scale(scale_)
{
    require(!filename.empty(), "a mesh without a file name");
    require(scale.allFinite() && scale.cwiseAbs().minCoeff() > 0.0,
            "the scale of a mesh must not be zero");
}

URDFJointType urdf_joint_type(const std::string &name)
{
    const auto entry = std::find_if(JOINT_TYPE_NAMES.begin(), JOINT_TYPE_NAMES.end(),
                                    [&name](const auto &item) { return item.second == name; });
    require(entry != JOINT_TYPE_NAMES.end(), "there is no joint type '" + name + "'");
    return entry->first;
}

std::string to_string(URDFJointType type)
{
    const auto entry = std::find_if(JOINT_TYPE_NAMES.begin(), JOINT_TYPE_NAMES.end(),
                                    [type](const auto &item) { return item.first == type; });
    require(entry != JOINT_TYPE_NAMES.end(), "a joint type without a name");
    return std::string(entry->second);
}

URDFModel::URDFModel(const std::string &name) : name_(name)
{
    require(!name_.empty(), "a robot without a name");
}

URDFModel &URDFModel::add_material(const URDFMaterial &material)
{
    check_new_name(materials_, material.name, "material");
    check_material(material);
    materials_.push_back(material);
    return *this;
}

URDFModel &URDFModel::add_link(const URDFLink &link)
{
    check_new_name(links_, link.name, "link");
    check_link(link);
    links_.push_back(link);
    return *this;
}

URDFModel &URDFModel::add_joint(const URDFJoint &joint)
{
    check_new_name(joints_, joint.name, "joint");
    check_joint(joint);
    joints_.push_back(joint);
    return *this;
}

URDFModel &URDFModel::replace_link(const URDFLink &link)
{
    check_link(link);
    replace_by_name(links_, link, "link");
    return *this;
}

URDFModel &URDFModel::replace_joint(const URDFJoint &joint)
{
    check_joint(joint);
    replace_by_name(joints_, joint, "joint");
    return *this;
}

void URDFModel::check_tree() const
{
    require(!links_.empty(), "the robot '" + name_ + "' has no links");

    std::set<std::string> children;
    for (const auto &joint : joints_)
    {
        const std::string where = "the joint '" + joint.name + "'";
        for (const auto &link_name : {joint.parent, joint.child})
        {
            require(find_by_name(links_, link_name) != links_.end(),
                    where + " names the link '" + link_name + "', which is not there");
        }
        require(children.insert(joint.child).second,
                "the link '" + joint.child + "' is the child of two joints");
        require(!joint.mimic || find_by_name(joints_, joint.mimic->joint) != joints_.end(),
                where + " mimics a joint that is not there");
    }

    std::vector<std::string> reached;
    for (const auto &link : links_)
    {
        if (!children.contains(link.name))
        {
            require(reached.empty(), "the links '" + (reached.empty() ? "" : reached.front()) +
                                         "' and '" + link.name + "' are both roots");
            reached.push_back(link.name);
        }
    }

    // Each link has at most one parent, so none is reached twice. Those of a loop are not reached
    for (uint_t i = 0; i < reached.size(); ++i)
    {
        for (const auto &joint : joints_)
        {
            if (joint.parent == reached[i])
            {
                reached.push_back(joint.child);
            }
        }
    }
    require(reached.size() == links_.size(), "the joints of '" + name_ + "' make a loop");
}

const URDFLink &URDFModel::link(const std::string &name) const
{
    return get_by_name(links_, name, "link");
}

const URDFJoint &URDFModel::joint(const std::string &name) const
{
    return get_by_name(joints_, name, "joint");
}

const URDFLink &URDFModel::root() const
{
    check_tree();
    return *std::find_if(links_.begin(), links_.end(),
                         [this](const URDFLink &link)
                         {
                             return std::none_of(joints_.begin(), joints_.end(),
                                                 [&link](const URDFJoint &joint)
                                                 { return joint.child == link.name; });
                         });
}

std::vector<URDFJoint> URDFModel::child_joints(const std::string &link_name) const
{
    std::vector<URDFJoint> result;
    std::copy_if(joints_.begin(), joints_.end(), std::back_inserter(result),
                 [&link_name](const URDFJoint &joint) { return joint.parent == link_name; });
    return result;
}

real_t URDFModel::mass() const
{
    real_t total = 0.0;
    for (const auto &link : links_)
    {
        total += link.inertial ? link.inertial->mass : 0.0;
    }
    return total;
}

} // namespace utils::io
} // namespace bitsim
