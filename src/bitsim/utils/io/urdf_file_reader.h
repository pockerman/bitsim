#ifndef BITSIM_UTILS_IO_URDF_FILE_READER_H
#define BITSIM_UTILS_IO_URDF_FILE_READER_H

#include "bitsim/utils/io/file_reader_base.h"
#include "bitsim/utils/io/urdf_model.h"

#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace bitsim
{
namespace utils::io
{

///
/// @brief Reads a robot from a URDF file
///
/// @code
/// URDFReader reader("leg.urdf");
/// reader.open();
/// const real_t mass = reader.model().mass();
/// @endcode
///
/// @details Files with xacro macros must go through xacro first. The files of the meshes are not
/// looked for, and their names are kept as they are.
///
class URDFReader final : public FileReaderBase
{
  public:
    ///
    /// @param filename the file, which is read by open()
    ///
    explicit URDFReader(const std::filesystem::path &filename);

    ///
    /// @brief Open the file, read the robot and check it
    /// @throws std::runtime_error if the file cannot be opened
    /// @throws std::invalid_argument if it is not XML, or not a robot that URDFModel accepts. The
    /// message names the file, and the line or the link or joint
    ///
    virtual void open() override;

    ///
    /// @brief The robot in the file
    /// @throws std::logic_error before open()
    ///
    const URDFModel &model() const;

    ///
    /// @brief The elements of the file that the model does not hold, such as "transmission" or
    /// "joint 'knee': safety_controller". A URDFWriter does not write them
    ///
    const std::vector<std::string> &ignored() const noexcept { return ignored_; }

  private:
    std::optional<URDFModel> model_;
    std::vector<std::string> ignored_;
};

} // namespace utils::io
} // namespace bitsim

#endif // BITSIM_UTILS_IO_URDF_FILE_READER_H
