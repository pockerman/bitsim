#include "bitsim/sensors/messages/infrared.h"

#include "bitsim/network/messages.h"

#include <algorithm>

namespace bitsim
{
namespace sensors
{

std::optional<InfraredMessage> InfraredMessage::parse(const nlohmann::json &message)
{
    InfraredMessage m;
    if (!m.read_header(message) || !message.contains("values") ||
        !message.at("values").is_array() || message.at("values").empty())
    {
        return std::nullopt;
    }
    for (const auto &v : message.at("values"))
    {
        if (!v.is_number())
        {
            return std::nullopt;
        }
        m.values.push_back(std::clamp(v.get<real_t>(), 0.0, 1.0));
    }
    return m;
}

std::optional<InfraredMessage> InfraredMessage::parse(const std::string &text)
{
    const auto json = network::parse_message(text);
    return json ? parse(*json) : std::nullopt;
}

} // namespace sensors
} // namespace bitsim
