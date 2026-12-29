#ifndef BITSIM_DISTRIBUTED_MESSAGE_TRANSPORT_REGISTRY_H
#define BITSIM_DISTRIBUTED_MESSAGE_TRANSPORT_REGISTRY_H

#include "bitsim/distributed/transport.h"
#include "bitsim/extern/nlohmann/json/json.hpp"

#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace bitsim
{
namespace distributed
{

// The rows of the table must stay one line each
// clang-format off
///
/// \brief The transports a file can name, by their "type", and how each is made
///
/// A transport is described by a JSON object, {"type": "mqtt", "broker": "tcp://localhost:1883"}.
/// A type lists the keys it takes next to "type", so that one misspelt is an error rather than
/// ignored. The library's types:
///
/// | "type" | Its keys | The transport |
/// | ------ | -------- | ------------- |
/// | "mqtt" | "broker", the broker's address, "tcp://localhost:1883" if left out | MQTT_Transport, in a build with MQTT |
/// | "unix_socket" | none | UnixSocketTransport |
///
/// register_type() adds an application's own, or replaces one. Register the types before threads
/// use the registry: it does not lock.
///
// clang-format on
class MessageTransportRegistry
{
  public:
    using json = nlohmann::json;

    /// \brief Makes a participant's transport from the JSON object and the name of its world
    using Builder =
        std::function<std::unique_ptr<Transport>(const json &transport, const std::string &world)>;

    /// \brief A type: its builder, and the keys of its own its object may have
    struct TransportType
    {
        Builder build;
        std::vector<std::string> keys;
    };

    ///
    /// \brief Check a description without making the transport
    /// \throws std::invalid_argument if it is not an object with a registered "type" and only keys
    /// the type takes
    ///
    static void check(const json &transport);

    ///
    /// \brief A transport for a new participant of the world
    /// \throws std::invalid_argument as check(), or for a value of the wrong kind
    /// \throws std::runtime_error if it cannot be made: no broker answers, for example, or bitsim
    /// was built without MQTT
    ///
    static std::unique_ptr<Transport> create(const json &transport, const std::string &world);

    ///
    /// \brief Add a type, or replace the one of that name
    /// \throws std::invalid_argument for an empty name or no builder
    ///
    static void register_type(const std::string &type, TransportType transport_type);

    static bool is_registered(const std::string &type);
};

} // namespace distributed
} // namespace bitsim

#endif // BITSIM_DISTRIBUTED_MESSAGE_TRANSPORT_REGISTRY_H
