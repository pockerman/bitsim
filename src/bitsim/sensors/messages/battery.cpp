#include "bitsim/sensors/messages/battery.h"

#include "bitsim/network/messages.h"

#include <cmath>

namespace bitsim
{
namespace sensors
{

namespace
{
bool read_number(const nlohmann::json &message, const char *key, real_t &value)
{
    if (!message.contains(key) || !message.at(key).is_number() ||
        !std::isfinite(message.at(key).get<real_t>()))
    {
        return false;
    }
    value = message.at(key).get<real_t>();
    return true;
}
} // namespace

std::optional<BatteryMessage> BatteryMessage::parse(const nlohmann::json &message)
{
    BatteryMessage m;
    if (!m.read_header(message) || !read_number(message, "voltage", m.voltage) ||
        !read_number(message, "current", m.current) || m.voltage < 0.0)
    {
        return std::nullopt;
    }
    if (message.contains("soc"))
    {
        real_t soc = 0.0;
        if (!read_number(message, "soc", soc) || soc < 0.0 || soc > 1.0)
        {
            return std::nullopt;
        }
        m.state_of_charge = soc;
    }
    if (message.contains("cut_off"))
    {
        if (!message.at("cut_off").is_boolean())
        {
            return std::nullopt;
        }
        m.cut_off = message.at("cut_off").get<bool>();
    }
    return m;
}

std::optional<BatteryMessage> BatteryMessage::parse(const std::string &text)
{
    const auto json = network::parse_message(text);
    return json ? parse(*json) : std::nullopt;
}

} // namespace sensors
} // namespace bitsim
