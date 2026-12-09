#include "bitsim/sensors/messages/ultrasound.h"

#include "bitsim/network/messages.h"

#include <cmath>

namespace bitsim
{
namespace sensors
{

std::optional<UltrasoundMessage> UltrasoundMessage::parse(const nlohmann::json &message)
{
    UltrasoundMessage m;
    if (!m.read_header(message) || !message.contains("distance"))
    {
        return std::nullopt;
    }
    const auto &d = message.at("distance");
    if (d.is_null())
    {
        return m; // no echo
    }
    if (!d.is_number() || !std::isfinite(d.get<real_t>()) || d.get<real_t>() < 0.0)
    {
        return std::nullopt;
    }
    m.distance = d.get<real_t>();
    return m;
}

std::optional<UltrasoundMessage> UltrasoundMessage::parse(const std::string &text)
{
    const auto json = network::parse_message(text);
    return json ? parse(*json) : std::nullopt;
}

} // namespace sensors
} // namespace bitsim
