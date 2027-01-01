#include "bitsim/utils/io/file_reader_base.h"
#include "bitsim/bitsim_config.h"

#ifdef BITSIM_LOG
#include "bitsim/utils/logger.h"
#endif

#include <stdexcept>

namespace bitsim
{
namespace utils::io
{

FileReaderBase::FileReaderBase(const std::filesystem::path &file_name, FileFormats::Type t)
    : FileHandlerBase<std::ifstream>(file_name, t)
{
}

void FileReaderBase::open()
{
    if (is_open())
    {
        return;
    }
#ifdef BITSIM_LOG
    BITSIM_LOG_INFO << "Reading file: " << file_name_;
#endif

    auto &f = this->get_file_stream();
    f.open(file_name_, std::ios_base::in);
    if (!f.is_open())
    {
        throw std::runtime_error("Cannot open the file " + file_name_ + " for reading");
    }
}

} // namespace utils::io
} // namespace bitsim
