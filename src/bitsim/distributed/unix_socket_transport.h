#ifndef BITSIM_DISTRIBUTED_UNIX_SOCKET_TRANSPORT_H
#define BITSIM_DISTRIBUTED_UNIX_SOCKET_TRANSPORT_H

#include "bitsim/distributed/transport.h"

#include <filesystem>
#include <memory>
#include <string>

namespace bitsim
{
namespace distributed
{

///
/// \brief Participants in several processes of one user on one computer, joined by Unix sockets,
/// without a broker.
///
/// Every participant of a world has a datagram socket in the world's directory, in
/// $XDG_RUNTIME_DIR/bitsim, or bitsim- and the user id in the directory for temporary files if that
/// is not set. What one publishes is sent to every other socket there, so a late participant misses
/// what was sent before it joined. The messages of one participant arrive in the order it sent
/// them.
///
/// publish() never waits: a message for a participant whose queue is full, by default after some
/// hundreds of small messages, is lost to that participant.
///
class UnixSocketTransport final : public Transport
{
  public:
    ///
    /// \param world the name of the world; participants of different worlds do not meet
    /// \throws std::invalid_argument for a name that is empty, has a '/', or is too long for the
    /// path of a socket
    /// \throws std::runtime_error if the socket cannot be made
    ///
    explicit UnixSocketTransport(const std::string &world);
    ~UnixSocketTransport() override;

    ///
    /// \brief The directory of a world's sockets
    ///
    static std::filesystem::path directory(const std::string &world);

    ///
    /// \throws std::runtime_error for a message larger than the system lets a socket send, about
    /// 200 kB by default
    ///
    void publish(const std::string &bytes) override;

    std::optional<std::string> receive(std::chrono::milliseconds timeout) override;

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace distributed
} // namespace bitsim

#endif // BITSIM_DISTRIBUTED_UNIX_SOCKET_TRANSPORT_H
