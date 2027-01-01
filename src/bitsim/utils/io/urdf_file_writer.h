#ifndef BITSIM_UTILS_IO_URDF_FILE_WRITER_H
#define BITSIM_UTILS_IO_URDF_FILE_WRITER_H

#include "bitsim/utils/io/file_writer_base.h"
#include "bitsim/utils/io/urdf_model.h"

#include <filesystem>

namespace bitsim
{
namespace utils::io
{

///
/// @brief Writes a robot to a URDF file
///
/// @code
/// URDFWriter writer("leg.urdf");
/// writer.open();
/// writer.write(model);
/// writer.close();
/// @endcode
///
/// @details The numbers are written with as many digits as they need to be read back unchanged.
///
class URDFWriter final : public FileWriterBase
{
  public:
    ///
    /// @param filename the file, made or emptied by open(); .urdf is added if it has no suffix
    ///
    explicit URDFWriter(const std::filesystem::path &filename);

    ///
    /// @brief Open the file for writing
    /// @throws as FileWriterBase::open()
    ///
    virtual void open() override;

    ///
    /// @brief Write a comment with the date and time. write() does it, unless told not to
    /// @throws std::logic_error if the file is not open
    ///
    virtual void write_header() override;

    ///
    /// @brief Write the robot. A file holds one, so this can be called once after each open()
    /// @param model the robot
    /// @param with_header whether to write the header first. Without it, the same robot always
    /// gives the same file
    /// @throws std::logic_error if the file is not open, or has a robot already
    /// @throws std::invalid_argument if the links and joints do not make a tree; the file is then
    /// left without a robot
    /// @throws std::runtime_error if it cannot be written, for example because the disk is full
    ///
    void write(const URDFModel &model, bool with_header = true);

  private:
    bool has_robot_{false};
};

} // namespace utils::io
} // namespace bitsim

#endif // BITSIM_UTILS_IO_URDF_FILE_WRITER_H
