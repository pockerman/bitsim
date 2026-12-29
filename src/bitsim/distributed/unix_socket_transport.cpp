#include "bitsim/distributed/unix_socket_transport.h"

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <map>
#include <mutex>
#include <stdexcept>
#include <system_error>
#include <vector>

#include <poll.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/un.h>
#include <unistd.h>

namespace bitsim
{
namespace distributed
{

namespace
{

namespace fs = std::filesystem;

// The permissions of a directory that only its user may read, write and enter. mode_t is POSIX's
// type for them, from <sys/types.h>
constexpr mode_t ONLY_THE_USER = 0700;

// How often to make a socket whose name is taken, or whose directory another participant removed as
// it left
constexpr uint_t MAX_ATTEMPTS = 100;

[[noreturn]] void fail(const std::string &what, int error)
{
    throw std::runtime_error("UnixSocketTransport: " + what + ": " +
                             std::generic_category().message(error));
}

void check_world(const std::string &world)
{
    if (world.empty() || world == "." || world == ".." || world.find('/') != std::string::npos)
    {
        throw std::invalid_argument("UnixSocketTransport: \"" + world + "\" cannot name a world");
    }
}

sockaddr_un address_of(const fs::path &path)
{
    sockaddr_un address{};
    address.sun_family = AF_UNIX;
    const auto &name = path.native();
    if (name.size() >= sizeof(address.sun_path))
    {
        throw std::invalid_argument("UnixSocketTransport: the path is too long for a socket: " +
                                    name);
    }
    std::copy(name.begin(), name.end(), address.sun_path);
    return address;
}

// A datagram socket, closed with its owner
class UnixSocket : private boost::noncopyable
{
  public:
    UnixSocket();
    ~UnixSocket() { close(descriptor_); }

    int descriptor() const noexcept { return descriptor_; }

  private:
    int descriptor_;
};

UnixSocket::UnixSocket() : descriptor_(socket(AF_UNIX, SOCK_DGRAM | SOCK_CLOEXEC, 0))
{
    if (descriptor_ < 0)
    {
        fail("cannot make a socket", errno);
    }
}

// The directory, of this user alone: no one else may put a socket in it
void make_directory(const fs::path &directory)
{
    if (mkdir(directory.c_str(), ONLY_THE_USER) != 0 && errno != EEXIST)
    {
        fail("cannot make the directory " + directory.string(), errno);
    }
    struct stat status = {};
    if (lstat(directory.c_str(), &status) != 0)
    {
        // Another participant removed it as it left: binding the socket fails, and is done again
        return;
    }
    if (!S_ISDIR(status.st_mode) || status.st_uid != geteuid() ||
        (status.st_mode & (S_IRWXG | S_IRWXO)) != 0)
    {
        throw std::runtime_error("UnixSocketTransport: " + directory.string() +
                                 " is not a directory of this user alone");
    }
}

// The directory that holds a directory for each world, where its participants' sockets are: bitsim/
// in the user's runtime directory, which Linux makes at login and only the user can enter, or,
// without one, as in a container or a service, bitsim-<user id>/ in the temporary directory
fs::path base_directory()
{
    const char *runtime = std::getenv("XDG_RUNTIME_DIR");
    if (runtime != nullptr && *runtime != '\0')
    {
        return fs::path(runtime) / "bitsim";
    }
    return fs::temp_directory_path() / ("bitsim-" + std::to_string(geteuid()));
}

// A name no other participant has, unless one that had this process id left its socket behind
std::string new_socket_name()
{
    static std::atomic<uint_t> n_made{0};
    return std::to_string(getpid()) + "-" + std::to_string(n_made++);
}

} // namespace

struct UnixSocketTransport::Impl
{
    explicit Impl(const std::string &world) : directory(UnixSocketTransport::directory(world)) {}

    void bind_socket();
    std::vector<fs::path> others() const;
    void update_peers();
    bool send_to(const fs::path &peer, const UnixSocket &socket, const std::string &bytes) const;

    fs::path directory;
    fs::path path;
    UnixSocket inbox;
    // publish() may be called from several threads
    std::mutex mutex;
    // a socket for each of the others, so that one that does not read fills no other's queue
    std::map<fs::path, std::unique_ptr<UnixSocket>> peers;
};

void UnixSocketTransport::Impl::bind_socket()
{
    for (uint_t attempt = 0; attempt < MAX_ATTEMPTS; ++attempt)
    {
        make_directory(directory.parent_path());
        make_directory(directory);
        path = directory / new_socket_name();
        const auto address = address_of(path);
        if (bind(inbox.descriptor(), reinterpret_cast<const sockaddr *>(&address),
                 sizeof(address)) == 0)
        {
            return;
        }
        if (errno != EADDRINUSE && errno != ENOENT)
        {
            break;
        }
    }
    fail("cannot make the socket " + path.string(), errno);
}

std::vector<fs::path> UnixSocketTransport::Impl::others() const
{
    std::vector<fs::path> found;
    std::error_code error;
    for (fs::directory_iterator entry(directory, error), end; !error && entry != end;
         entry.increment(error))
    {
        if (entry->path() != path)
        {
            found.push_back(entry->path());
        }
    }
    return found;
}

// Connect to the participants that joined, and forget those that left
void UnixSocketTransport::Impl::update_peers()
{
    const auto present = others();
    std::erase_if(peers,
                  [&](const auto &peer) {
                      return std::find(present.begin(), present.end(), peer.first) == present.end();
                  });
    for (const auto &peer : present)
    {
        if (peers.count(peer) > 0)
        {
            continue;
        }
        auto socket = std::make_unique<UnixSocket>();
        const auto address = address_of(peer);
        if (connect(socket->descriptor(), reinterpret_cast<const sockaddr *>(&address),
                    sizeof(address)) == 0)
        {
            peers.emplace(peer, std::move(socket));
        }
        else if (errno == ECONNREFUSED)
        {
            // Left behind by a process that crashed: no one reads it
            unlink(peer.c_str());
        }
        else if (errno != ENOENT)
        {
            fail("cannot connect to " + peer.string(), errno);
        }
    }
}

// Send, without waiting; whether the peer is still there
bool UnixSocketTransport::Impl::send_to(const fs::path &peer, const UnixSocket &socket,
                                        const std::string &bytes) const
{
    if (send(socket.descriptor(), bytes.data(), bytes.size(), MSG_DONTWAIT | MSG_NOSIGNAL) >= 0)
    {
        return true;
    }
    const int error = errno;
    if (error == EAGAIN || error == ENOBUFS)
    {
        // Its queue is full: the message is lost to it
        return true;
    }
    if (error == ECONNREFUSED || error == ENOTCONN || error == ECONNRESET)
    {
        return false;
    }
    fail("cannot send " + std::to_string(bytes.size()) + " bytes to " + peer.string(), error);
}

UnixSocketTransport::UnixSocketTransport(const std::string &world)
    : impl_(std::make_unique<Impl>(world))
{
    impl_->bind_socket();
}

UnixSocketTransport::~UnixSocketTransport()
{
    unlink(impl_->path.c_str());
    // The last participant to leave removes the directory: for the others it is not empty
    rmdir(impl_->directory.c_str());
}

fs::path UnixSocketTransport::directory(const std::string &world)
{
    check_world(world);
    return base_directory() / world;
}

void UnixSocketTransport::publish(const std::string &bytes)
{
    const std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->update_peers();
    std::erase_if(impl_->peers, [&](const auto &peer)
                  { return !impl_->send_to(peer.first, *peer.second, bytes); });
}

std::optional<std::string> UnixSocketTransport::receive(std::chrono::milliseconds timeout)
{
    const int inbox = impl_->inbox.descriptor();
    pollfd waiting{inbox, POLLIN, 0};
    const int n_ready = poll(&waiting, 1, static_cast<int>(timeout.count()));
    if (n_ready < 0 && errno != EINTR)
    {
        fail("cannot wait for a message", errno);
    }
    if (n_ready <= 0)
    {
        return std::nullopt;
    }
    // Its size first, left in the queue
    const auto size = recv(inbox, nullptr, 0, MSG_PEEK | MSG_TRUNC | MSG_DONTWAIT);
    if (size < 0)
    {
        fail("cannot receive a message", errno);
    }
    std::string bytes(static_cast<uint_t>(size), '\0');
    if (recv(inbox, bytes.data(), bytes.size(), MSG_DONTWAIT) != size)
    {
        fail("cannot receive a message", errno);
    }
    return bytes;
}

} // namespace distributed
} // namespace bitsim
