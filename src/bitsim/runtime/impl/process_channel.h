#ifndef BITSIM_RUNTIME_IMPL_PROCESS_CHANNEL_H
#define BITSIM_RUNTIME_IMPL_PROCESS_CHANNEL_H

#include "bitsim/bitsim_types.h"
#include "bitsim/extern/nlohmann/json/json_fwd.hpp"

#include <boost/noncopyable.hpp>

#include <memory>
#include <optional>
#include <utility>

namespace bitsim
{
namespace runtime
{
namespace impl
{

///
/// @brief One end of the line between a StackLauncher and a process it started: JSON values, each
/// whole and in order, both ways. It closes with its owner, and with the process that has it
///
class ProcessChannel : private boost::noncopyable
{
  public:
    using Ends = std::pair<std::unique_ptr<ProcessChannel>, std::unique_ptr<ProcessChannel>>;

    ///
    /// @brief The two ends of a new line
    /// @throws std::runtime_error if the operating system gives none
    ///
    static Ends make();

    ~ProcessChannel();

    ///
    /// @brief Send a value
    /// @return Whether the other end is still there
    ///
    bool send(const nlohmann::json &value);

    ///
    /// @brief Wait for a value; none once the other end is closed, or after stop_receiving()
    ///
    std::optional<nlohmann::json> receive();

    ///
    /// @brief Make a receive() that waits, in another thread, return
    ///
    void stop_receiving();

    // To wait for several with poll()
    int descriptor() const noexcept { return descriptor_; }

  private:
    explicit ProcessChannel(int descriptor) : descriptor_(descriptor) {}

    bool send_bytes_(const char *bytes, uint_t size);
    bool receive_bytes_(char *bytes, uint_t size);

    int descriptor_;
};

} // namespace impl
} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_IMPL_PROCESS_CHANNEL_H
