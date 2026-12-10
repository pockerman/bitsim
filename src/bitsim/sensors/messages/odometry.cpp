#include "bitsim/sensors/messages/odometry.h"

#include "bitsim/network/messages.h"

namespace bitsim
{
namespace sensors
{

std::optional<OdometryMessage> OdometryMessage::parse(const nlohmann::json &message)
{
    OdometryMessage m;
    if (!m.read_header(message))
    {
        return std::nullopt;
    }
    for (const auto &[key, value] : {std::pair<const char *, real_t *>{"x", &m.x},
                                     std::pair<const char *, real_t *>{"y", &m.y},
                                     std::pair<const char *, real_t *>{"yaw", &m.yaw}})
    {
        if (!message.contains(key) || !message.at(key).is_number())
        {
            return std::nullopt;
        }
        *value = message.at(key).get<real_t>();
    }
    return m;
}

std::optional<OdometryMessage> OdometryMessage::parse(const std::string &text)
{
    const auto json = network::parse_message(text);
    return json ? parse(*json) : std::nullopt;
}

} // namespace sensors
} // namespace bitsim
