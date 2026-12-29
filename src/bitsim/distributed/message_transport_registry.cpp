#include "bitsim/distributed/message_transport_registry.h"
#include "bitsim/bitsim_consts.h"
#include "bitsim/distributed/mqtt_transport.h"
#include "bitsim/distributed/unix_socket_transport.h"
#include "bitsim/utils/io/json_file_reader.h"

#include <algorithm>
#include <map>
#include <stdexcept>
#include <utility>

namespace bitsim
{
namespace distributed
{

namespace
{

using json = MessageTransportRegistry::json;

std::unique_ptr<Transport> connect_to_broker(const std::string &broker,
                                             [[maybe_unused]] const std::string &world)
{
#ifdef BITSIM_MQTT
    try
    {
        return std::make_unique<MQTT_Transport>(broker, world);
    }
    catch (const mqtt::exception &error)
    {
        throw std::runtime_error("MessageTransportRegistry: no MQTT broker answers at " + broker +
                                 ": " + error.what());
    }
#else
    throw std::runtime_error("MessageTransportRegistry: cannot reach the MQTT broker " + broker +
                             ": bitsim was built without MQTT");
#endif
}

std::unique_ptr<Transport> build_mqtt(const json &transport, const std::string &world)
{
    return connect_to_broker(utils::io::get_optional<std::string>(transport, "broker")
                                 .value_or(consts::DEFAULT_MQTT_BROKER),
                             world);
}

std::unique_ptr<Transport> build_unix_socket(const json & /*transport*/, const std::string &world)
{
    return std::make_unique<UnixSocketTransport>(world);
}

// The registry's table: how to make each transport, by the "type" a file gives it. It starts with
// the library's, and register_type() adds to it. It is made at its first use, so that a client may
// register a type while its own statics are initialised
std::map<std::string, MessageTransportRegistry::TransportType> &registered_types()
{
    static std::map<std::string, MessageTransportRegistry::TransportType> registered{
        {"mqtt", {build_mqtt, {"broker"}}}, {"unix_socket", {build_unix_socket, {}}}};
    return registered;
}

// It always throws. [[noreturn]] tells the compiler, which would otherwise warn that create() can
// end without returning a transport
[[noreturn]] void refuse(const json &transport, const std::string &what)
{
    throw std::invalid_argument("MessageTransportRegistry: the transport " + transport.dump() +
                                " " + what);
}

const MessageTransportRegistry::TransportType &type_of(const json &transport)
{
    if (!transport.is_object() || !transport.contains("type") || !transport.at("type").is_string())
    {
        refuse(transport, "is not an object with a \"type\"");
    }
    const auto found = registered_types().find(transport.at("type").get<std::string>());
    if (found == registered_types().end())
    {
        refuse(transport, "is of no registered type");
    }
    return found->second;
}

} // namespace

void MessageTransportRegistry::check(const json &transport)
{
    const auto &keys = type_of(transport).keys;
    for (const auto &item : transport.items())
    {
        if (item.key() != "type" && std::find(keys.begin(), keys.end(), item.key()) == keys.end())
        {
            refuse(transport, "has a key its type does not take: \"" + item.key() + "\"");
        }
    }
}

std::unique_ptr<Transport> MessageTransportRegistry::create(const json &transport,
                                                            const std::string &world)
{
    check(transport);
    try
    {
        return type_of(transport).build(transport, world);
    }
    catch (const json::exception &error)
    {
        refuse(transport, std::string("is not what its type takes: ") + error.what());
    }
}

void MessageTransportRegistry::register_type(const std::string &type, TransportType transport_type)
{
    if (type.empty() || !transport_type.build)
    {
        throw std::invalid_argument("MessageTransportRegistry: a type needs a name and a builder");
    }
    registered_types()[type] = std::move(transport_type);
}

bool MessageTransportRegistry::is_registered(const std::string &type)
{
    return registered_types().count(type) > 0;
}

} // namespace distributed
} // namespace bitsim
