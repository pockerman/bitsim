#ifndef BITSIM_UTILS_IO_URDF_MODEL_H
#define BITSIM_UTILS_IO_URDF_MODEL_H

/**
 * \file
 * \brief What a URDF file says about a robot: its links, its joints and its materials.
 */

#include "bitsim/bitsim_types.h"
#include "bitsim/geometry/pose.h"

#include <optional>
#include <string>
#include <variant>
#include <vector>

namespace bitsim
{
namespace utils::io
{

///
/// @brief Where a frame is in another one, as a URDF file gives it: a position and three angles
///
/// @details The angles are kept, rather than a rotation matrix, so that a file that is read and
/// written again has the same numbers.
///
struct URDFOrigin
{
    /// @brief The same frame: no shift and no turn
    URDFOrigin() = default;

    /// @param xyz_ the position [m]
    /// @param rpy_ the angles [rad], none if left out
    URDFOrigin(const RealColVec3d &xyz_, const RealColVec3d &rpy_ = RealColVec3d::Zero())
        : xyz(xyz_), rpy(rpy_)
    {
    }

    /// @brief The position [m]
    RealColVec3d xyz{RealColVec3d::Zero()};

    /// @brief Roll, pitch and yaw [rad]: turns about the fixed x, y and z axes, in this order
    RealColVec3d rpy{RealColVec3d::Zero()};

    /// @brief The same as a Pose
    geometry::Pose pose() const;
};

///
/// @brief A box, with its centre at its origin
///
struct URDFBox
{
    /// @param size_ its sides along x, y and z [m]
    /// @throws std::invalid_argument if one is not positive
    explicit URDFBox(const RealColVec3d &size_);

    RealColVec3d size;
};

///
/// @brief A cylinder along the z axis, with its centre at its origin
///
struct URDFCylinder
{
    /// @param radius_ [m]
    /// @param length_ [m]
    /// @throws std::invalid_argument if one is not positive
    URDFCylinder(real_t radius_, real_t length_);

    real_t radius;
    real_t length;
};

///
/// @brief A sphere, with its centre at its origin. One of radius 0 is a point, as some robots have
/// where they touch the ground
///
struct URDFSphere
{
    /// @param radius_ [m]
    /// @throws std::invalid_argument if it is negative
    explicit URDFSphere(real_t radius_);

    real_t radius;
};

///
/// @brief A shape in a file of its own, which is neither looked for nor read
///
struct URDFMesh
{
    /// @param filename_ as the URDF file has it, often package://a_package/a_file
    /// @param scale_ along x, y and z; negative for a mirror image
    /// @throws std::invalid_argument if the name is empty or a scale is zero
    explicit URDFMesh(const std::string &filename_,
                      const RealColVec3d &scale_ = RealColVec3d::Ones());

    std::string filename;
    RealColVec3d scale;
};

///
/// @brief The shapes that the URDF format has
///
using URDFGeometry = std::variant<URDFBox, URDFCylinder, URDFSphere, URDFMesh>;

///
/// @brief How a shape looks. A material with only a name refers to the one of that name elsewhere
/// in the file
///
struct URDFMaterial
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
struct URDFInertial
{
    /// @brief The centre of mass, and the axes the inertia is given about, in the link's frame
    URDFOrigin origin{};

    /// @brief The mass [kg]
    real_t mass{0.0};

    /// @brief The inertia about the centre of mass [kg m^2], a symmetric matrix
    RealMat3d inertia{RealMat3d::Zero()};
};

///
/// @brief A shape of a link that is seen
///
struct URDFVisual
{
    URDFGeometry geometry;
    URDFOrigin origin{};
    std::optional<URDFMaterial> material{};

    /// @brief Its name, which a file may leave out
    std::string name{};
};

///
/// @brief A shape of a link that touches things
///
struct URDFCollision
{
    URDFGeometry geometry;
    URDFOrigin origin{};

    /// @brief Its name, which a file may leave out
    std::string name{};
};

///
/// @brief A rigid part of the robot
///
struct URDFLink
{
    explicit URDFLink(const std::string &name_) : name(name_) {}

    std::string name;

    /// @brief None for a link that is only a frame
    std::optional<URDFInertial> inertial{};

    std::vector<URDFVisual> visuals{};
    std::vector<URDFCollision> collisions{};
};

///
/// @brief How a joint lets its child link move
///
enum class URDFJointType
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
/// @brief The type by its name in a URDF file, such as "revolute"
/// @throws std::invalid_argument for another name
///
URDFJointType urdf_joint_type(const std::string &name);

///
/// @brief The name of the type in a URDF file
///
std::string to_string(URDFJointType type);

///
/// @brief How far, how hard and how fast a joint moves: in rad, N m and rad/s, or for a prismatic
/// joint in m, N and m/s
///
struct URDFLimit
{
    real_t lower{0.0};
    real_t upper{0.0};
    real_t effort{0.0};
    real_t velocity{0.0};
};

///
/// @brief What resists the motion of a joint
///
struct URDFDynamics
{
    /// @brief [N m s/rad], or [N s/m] for a prismatic joint
    real_t damping{0.0};

    /// @brief [N m], or [N] for a prismatic joint
    real_t friction{0.0};
};

///
/// @brief A joint that follows another: its position is multiplier times the other's, plus offset
///
struct URDFMimic
{
    std::string joint;
    real_t multiplier{1.0};
    real_t offset{0.0};
};

///
/// @brief What joins two links. The frame of the child link is the frame of the joint
///
struct URDFJoint
{
    URDFJoint(const std::string &name_, URDFJointType type_, const std::string &parent_,
              const std::string &child_)
        : name(name_), type(type_), parent(parent_), child(child_)
    {
    }

    std::string name;
    URDFJointType type;

    /// @brief The names of the two links
    std::string parent;
    std::string child;

    /// @brief The joint in the frame of the parent link, when the joint is at zero
    URDFOrigin origin{};

    /// @brief In the joint's frame; its length does not matter
    RealColVec3d axis{RealColVec3d::UnitX()};

    /// @brief Required for a revolute and a prismatic joint
    std::optional<URDFLimit> limit{};

    std::optional<URDFDynamics> dynamics{};
    std::optional<URDFMimic> mimic{};
};

///
/// @brief A robot as a URDF file describes it: a tree, whose links are held together by joints
///
/// @details A URDFReader makes one from a file and a URDFWriter writes one to a file. It can also
/// be built link by link. What can be checked about a link or a joint alone is checked when it is
/// added, and check_tree() checks how they fit together, since they can be added in any order.
///
class URDFModel
{
  public:
    ///
    /// @throws std::invalid_argument if the name is empty
    ///
    explicit URDFModel(const std::string &name);

    ///
    /// @brief Add a material that the links refer to by its name
    /// @throws std::invalid_argument for a name that is empty or used, or a color out of [0, 1]
    ///
    URDFModel &add_material(const URDFMaterial &material);

    ///
    /// @throws std::invalid_argument for a name that is empty or used, a value that is not finite,
    /// a negative mass, or an inertia that is not symmetric or has a negative diagonal
    ///
    URDFModel &add_link(const URDFLink &link);

    ///
    /// @throws std::invalid_argument for a name that is empty or used, a value that is not finite,
    /// an axis of length zero on a joint that is not fixed or floating, a revolute or prismatic
    /// joint without limits, a lower limit above the upper one, or a negative effort, velocity,
    /// damping or friction
    ///
    URDFModel &add_joint(const URDFJoint &joint);

    ///
    /// @brief Put a link in the place of the one with the same name
    /// @throws std::invalid_argument as add_link(), and std::out_of_range if there is none
    ///
    URDFModel &replace_link(const URDFLink &link);

    ///
    /// @brief Put a joint in the place of the one with the same name
    /// @throws std::invalid_argument as add_joint(), and std::out_of_range if there is none
    ///
    URDFModel &replace_joint(const URDFJoint &joint);

    ///
    /// @brief Check that the links and joints make one tree
    /// @throws std::invalid_argument if there is no link, a joint names a link or a joint to mimic
    /// that is not there, a link has two parents, there is more than one root, or there is a loop
    ///
    void check_tree() const;

    const std::string &name() const noexcept { return name_; }

    /// @brief In the order in which they were added
    const std::vector<URDFMaterial> &materials() const noexcept { return materials_; }
    const std::vector<URDFLink> &links() const noexcept { return links_; }
    const std::vector<URDFJoint> &joints() const noexcept { return joints_; }

    ///
    /// @throws std::out_of_range if there is no link of that name
    ///
    const URDFLink &link(const std::string &name) const;

    ///
    /// @throws std::out_of_range if there is no joint of that name
    ///
    const URDFJoint &joint(const std::string &name) const;

    ///
    /// @brief The link that is no joint's child
    /// @throws std::invalid_argument as check_tree()
    ///
    const URDFLink &root() const;

    ///
    /// @brief The joints whose parent is the link of that name
    ///
    std::vector<URDFJoint> child_joints(const std::string &link_name) const;

    ///
    /// @brief The mass of all the links [kg]
    ///
    real_t mass() const;

  private:
    std::string name_;
    std::vector<URDFMaterial> materials_;
    std::vector<URDFLink> links_;
    std::vector<URDFJoint> joints_;
};

} // namespace utils::io
} // namespace bitsim

#endif // BITSIM_UTILS_IO_URDF_MODEL_H
