#include "bitsim/sensors/messages/magnetometer.h"

#include "bitsim/network/messages.h"

#include <cmath>

namespace bitsim
{
namespace sensors
{

std::optional<MagnetometerMessage> MagnetometerMessage::parse(const nlohmann::json &message)
{
    MagnetometerMessage m;
    if (!m.read_header(message) || !message.contains("field"))
    {
        return std::nullopt;
    }
    const auto &field = message.at("field");
    if (!field.is_array() || field.size() != 3)
    {
        return std::nullopt;
    }
    for (std::size_t i = 0; i < 3; ++i)
    {
        if (!field[i].is_number() || !std::isfinite(field[i].get<real_t>()))
        {
            return std::nullopt;
        }
        m.field[i] = field[i].get<real_t>();
    }
    return m;
}

std::optional<MagnetometerMessage> MagnetometerMessage::parse(const std::string &text)
{
    const auto json = network::parse_message(text);
    return json ? parse(*json) : std::nullopt;
}

} // namespace sensors
} // namespace bitsim
