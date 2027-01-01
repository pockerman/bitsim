#ifndef BITSIM_UTILS_IO_URDF_MODEL_H
#define BITSIM_UTILS_IO_URDF_MODEL_H

/**
 * \file
 * \brief A robot that reads and writes itself as a URDF file.
 */

#include "bitsim/bitsim_types.h"
#include "bitsim/rigid_bodies/joint.h"
#include "bitsim/rigid_bodies/link.h"
#include "bitsim/utils/io/urdf_elements.h"
#include "bitsim/utils/io/urdf_file_reader.h"
#include "bitsim/utils/io/urdf_file_writer.h"

#include <string>
#include <vector>

namespace bitsim
{
namespace utils::io
{

///
/// @brief A robot as a URDF file describes it: a tree, whose links are held together by joints
///
/// @details It reads itself through a URDFReader and writes itself through a URDFWriter:
///
/// @code
/// URDFReader reader("leg.urdf");
/// reader.open();
/// URDFModel leg = URDFModel::read(reader);
///
/// URDFWriter writer("copy.urdf");
/// writer.open();
/// leg.write(writer);
/// @endcode
///
/// It can also be built link by link. What can be checked about a link or a joint alone is checked
/// when it is added, and check_tree() checks how they fit together, since they can be added in any
/// order.
///
class URDFModel
{
  public:
    ///
    /// @throws std::invalid_argument if the name is empty
    ///
    explicit URDFModel(const std::string &name);

    ///
    /// @brief The robot in a file
    /// @param reader of the file, which must be open
    /// @throws std::logic_error if it is not
    /// @throws std::invalid_argument as URDFReader::read(), add_link(), add_joint(), add_material()
    /// and check_tree(). The message names the file
    ///
    static URDFModel read(URDFReader &reader);

    ///
    /// @brief Write the robot to a file
    /// @param writer of the file, which must be open
    /// @param with_header whether to write a comment with the date first. Without it, the same
    /// robot always gives the same file
    /// @throws std::invalid_argument as check_tree(), and then writes nothing
    /// @throws as URDFWriter::write()
    ///
    void write(URDFWriter &writer, bool with_header = true) const;

    ///
    /// @brief Add a material that the links refer to by its name
    /// @throws std::invalid_argument for a name that is empty or used, or a color out of [0, 1]
    ///
    URDFModel &add_material(const rb::Material &material);

    ///
    /// @throws std::invalid_argument for a name that is empty or used, or as rb::check_link()
    ///
    URDFModel &add_link(const rb::Link &link);

    ///
    /// @throws std::invalid_argument for a name that is empty or used, or as rb::check_joint()
    ///
    URDFModel &add_joint(const rb::Joint &joint);

    ///
    /// @brief Put a link in the place of the one with the same name
    /// @throws std::invalid_argument as add_link(), and std::out_of_range if there is none
    ///
    URDFModel &replace_link(const rb::Link &link);

    ///
    /// @brief Put a joint in the place of the one with the same name
    /// @throws std::invalid_argument as add_joint(), and std::out_of_range if there is none
    ///
    URDFModel &replace_joint(const rb::Joint &joint);

    ///
    /// @brief Check that the links and joints make one tree
    /// @throws std::invalid_argument if there is no link, a joint names a link or a joint to mimic
    /// that is not there, a link has two parents, there is more than one root, or there is a loop
    ///
    void check_tree() const;

    const std::string &name() const noexcept { return elements_.name; }

    /// @brief In the order in which they were added
    const std::vector<rb::Material> &materials() const noexcept { return elements_.materials; }
    const std::vector<rb::Link> &links() const noexcept { return elements_.links; }
    const std::vector<rb::Joint> &joints() const noexcept { return elements_.joints; }

    /// @brief The elements of the file it was read from that it does not hold, and will not write
    const std::vector<std::string> &ignored() const noexcept { return elements_.ignored; }

    ///
    /// @throws std::out_of_range if there is no link of that name
    ///
    const rb::Link &link(const std::string &name) const;

    ///
    /// @throws std::out_of_range if there is no joint of that name
    ///
    const rb::Joint &joint(const std::string &name) const;

    ///
    /// @brief The link that is no joint's child
    /// @throws std::invalid_argument as check_tree()
    ///
    const rb::Link &root() const;

    ///
    /// @brief The joints whose parent is the link of that name
    ///
    std::vector<rb::Joint> child_joints(const std::string &link_name) const;

    ///
    /// @brief The mass of all the links [kg]
    ///
    real_t mass() const;

  private:
    URDFElements elements_;
};

} // namespace utils::io
} // namespace bitsim

#endif // BITSIM_UTILS_IO_URDF_MODEL_H
