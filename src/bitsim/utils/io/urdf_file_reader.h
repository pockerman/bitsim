#ifndef BITSIM_UTILS_IO_URDF_FILE_READER_H
#define BITSIM_UTILS_IO_URDF_FILE_READER_H

#include "bitsim/utils/io/file_reader_base.h"
#include "bitsim/utils/io/urdf_elements.h"

#include <filesystem>

namespace bitsim
{
namespace utils::io
{

///
/// @brief Reads the elements of a robot from a URDF file. URDFModel::read() makes a robot of them
///
/// @details Files with xacro macros must go through xacro first. The files of the meshes are not
/// looked for, and their names are kept as they are.
///
class URDFReader final : public FileReaderBase
{
  public:
    ///
    /// @param filename the file, which open() opens
    ///
    explicit URDFReader(const std::filesystem::path &filename);

    ///
    /// @brief What the file holds. It can be called again, and reads the file again
    /// @throws std::logic_error if the file is not open
    /// @throws std::invalid_argument if it is not XML, or an element of it is wrong. The message
    /// names the file, and the line or the link or joint
    ///
    URDFElements read();
};

} // namespace utils::io
} // namespace bitsim

#endif // BITSIM_UTILS_IO_URDF_FILE_READER_H
