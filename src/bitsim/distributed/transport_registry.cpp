#include "bitsim/distributed/transport_registry.h"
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

using json = TransportRegistry::json;

const std::string DEFAULT_BROKER = "tcp://localhost:1883";

#ifdef BITSIM_MQTT
std::unique_ptr<Transport> connect_to_broker(const std::string &broker, const std::string &world)
{
    try
    {
        return std::make_unique<MQTT_Transport>(broker, world);
    }
    catch (const mqtt::exception &error)
    {
        throw std::runtime_error("TransportRegistry: no MQTT broker answers at " + broker + ": " +
                                 error.what());
    }
}
#else
std::unique_ptr<Transport> connect_to_broker(const std::string &broker, const std::string &)
{
    throw std::runtime_error("TransportRegistry: cannot reach the MQTT broker " + broker +
                             ": bitsim was built without MQTT");
}
#endif

std::unique_ptr<Transport> build_mqtt(const json &transport, const std::string &world)
{
    return connect_to_broker(
        utils::io::get_optional<std::string>(transport, "broker").value_or(DEFAULT_BROKER), world);
}

std::unique_ptr<Transport> build_unix_socket(const json & /*transport*/, const std::string &world)
{
    return std::make_unique<UnixSocketTransport>(world);
}

// The types by name, the library's first
std::map<std::string, TransportRegistry::TransportType> &types()
{
    static std::map<std::string, TransportRegistry::TransportType> registered{
        {"mqtt", {build_mqtt, {"broker"}}}, {"unix_socket", {build_unix_socket, {}}}};
    return registered;
}

[[noreturn]] void refuse(const json &transport, const std::string &what)
{
    throw std::invalid_argument("TransportRegistry: the transport " + transport.dump() + " " +
                                what);
}

const TransportRegistry::TransportType &type_of(const json &transport)
{
    if (!transport.is_object() || !transport.contains("type") || !transport.at("type").is_string())
    {
        refuse(transport, "is not an object with a \"type\"");
    }
    const auto found = types().find(transport.at("type").get<std::string>());
    if (found == types().end())
    {
        refuse(transport, "is of no registered type");
    }
    return found->second;
}

} // namespace

void TransportRegistry::check(const json &transport)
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

std::unique_ptr<Transport> TransportRegistry::create(const json &transport,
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

void TransportRegistry::register_type(const std::string &type, TransportType transport_type)
{
    if (type.empty() || !transport_type.build)
    {
        throw std::invalid_argument("TransportRegistry: a type needs a name and a builder");
    }
    types()[type] = std::move(transport_type);
}

bool TransportRegistry::is_registered(const std::string &type) { return types().count(type) > 0; }

} // namespace distributed
} // namespace bitsim
