#include "bitsim/runtime/impl/process_channel.h"
#include "bitsim/extern/nlohmann/json/json.hpp"

#include <array>
#include <cerrno>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <system_error>

#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>

namespace bitsim
{
namespace runtime
{
namespace impl
{

ProcessChannel::Ends ProcessChannel::make()
{
    std::array<int, 2> ends{};
    if (socketpair(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0, ends.data()) != 0)
    {
        throw std::runtime_error("StackLauncher: cannot make a channel to a process: " +
                                 std::generic_category().message(errno));
    }
    // The constructor is private, which make_unique cannot call
    return {std::unique_ptr<ProcessChannel>(new ProcessChannel(ends[0])),
            std::unique_ptr<ProcessChannel>(new ProcessChannel(ends[1]))};
}

ProcessChannel::~ProcessChannel() { close(descriptor_); }

// The size of the value's MessagePack, then the MessagePack
bool ProcessChannel::send(const nlohmann::json &value)
{
    std::string bytes;
    nlohmann::json::to_msgpack(value, bytes);
    const std::uint64_t size = bytes.size();
    return send_bytes_(reinterpret_cast<const char *>(&size), sizeof(size)) &&
           send_bytes_(bytes.data(), bytes.size());
}

std::optional<nlohmann::json> ProcessChannel::receive()
{
    std::uint64_t size = 0;
    if (!receive_bytes_(reinterpret_cast<char *>(&size), sizeof(size)))
    {
        return std::nullopt;
    }
    std::string bytes(size, '\0');
    if (!receive_bytes_(bytes.data(), bytes.size()))
    {
        return std::nullopt;
    }
    return nlohmann::json::from_msgpack(bytes);
}

void ProcessChannel::stop_receiving() { shutdown(descriptor_, SHUT_RD); }

bool ProcessChannel::send_bytes_(const char *bytes, uint_t size)
{
    while (size > 0)
    {
        const auto n_sent = ::send(descriptor_, bytes, size, MSG_NOSIGNAL);
        if (n_sent < 0 && errno == EINTR)
        {
            continue;
        }
        if (n_sent <= 0)
        {
            return false;
        }
        bytes += n_sent;
        size -= static_cast<uint_t>(n_sent);
    }
    return true;
}

bool ProcessChannel::receive_bytes_(char *bytes, uint_t size)
{
    while (size > 0)
    {
        const auto n_read = recv(descriptor_, bytes, size, 0);
        if (n_read < 0 && errno == EINTR)
        {
            continue;
        }
        if (n_read <= 0)
        {
            return false;
        }
        bytes += n_read;
        size -= static_cast<uint_t>(n_read);
    }
    return true;
}

} // namespace impl
} // namespace runtime
} // namespace bitsim
