#ifndef BITSIM_UTILS_IO_URDF_ELEMENTS_H
#define BITSIM_UTILS_IO_URDF_ELEMENTS_H

/**
 * \file
 * \brief What a URDF file holds.
 */

#include "bitsim/rigid_bodies/joint.h"
#include "bitsim/rigid_bodies/link.h"

#include <string>
#include <vector>

namespace bitsim
{
namespace utils::io
{

///
/// @brief What a URDFReader reads and a URDFWriter writes: the elements of a file, in their order,
/// and not checked to make a robot together. A URDFModel does that
///
struct URDFElements
{
    /// @brief The name of the robot
    std::string name;

    std::vector<rb::Material> materials{};
    std::vector<rb::Link> links{};
    std::vector<rb::Joint> joints{};

    /// @brief The elements of a file that have no place here, such as "transmission" or
    /// "joint 'knee': safety_controller". They are not written
    std::vector<std::string> ignored{};
};

} // namespace utils::io
} // namespace bitsim

#endif // BITSIM_UTILS_IO_URDF_ELEMENTS_H
