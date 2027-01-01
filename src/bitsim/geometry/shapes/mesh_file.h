#ifndef BITSIM_GEOMETRY_SHAPES_MESH_FILE_H
#define BITSIM_GEOMETRY_SHAPES_MESH_FILE_H

/**
 * \file
 * \brief A shape that is kept in a file of its own.
 */

#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"

#include <stdexcept>
#include <string>

namespace bitsim
{
namespace geometry
{

///
/// \brief A shape in a file of its own, such as an STL file. The file is neither looked for nor
/// read
///
class MeshFile
{
  public:
    ///
    /// \param filename The name, as a robot file has it, often package://a_package/a_file
    /// \param scale Along x, y and z; negative for a mirror image
    /// \throws std::invalid_argument if the name is empty, or a scale is zero to within
    /// consts::TOLERANCE
    ///
    explicit MeshFile(const std::string &filename,
                      const RealColVec3d &scale = RealColVec3d::Ones());

    ///
    /// \brief The name, as it was given
    ///
    const std::string &filename() const noexcept { return filename_; }

    ///
    /// \brief The scale along x, y and z
    ///
    const RealColVec3d &scale() const noexcept { return scale_; }

  private:
    std::string filename_;
    RealColVec3d scale_;
};

inline MeshFile::MeshFile(const std::string &filename, const RealColVec3d &scale)
    : filename_(filename), scale_(scale)
{
    if (filename_.empty())
    {
        throw std::invalid_argument("MeshFile: the file must have a name");
    }
    if (!scale_.allFinite() || scale_.cwiseAbs().minCoeff() <= consts::TOLERANCE)
    {
        throw std::invalid_argument("MeshFile: the scale must not be zero");
    }
}

} // namespace geometry
} // namespace bitsim

#endif // BITSIM_GEOMETRY_SHAPES_MESH_FILE_H
