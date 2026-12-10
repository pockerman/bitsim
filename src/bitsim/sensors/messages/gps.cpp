#include "bitsim/sensors/messages/gps.h"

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

GPSFix GPSMessage::to_fix() const
{
    GPSFix fix;
    fix.valid = has_fix();
    fix.time = t;
    fix.position = {latitude, longitude, altitude};
    if (velocity)
    {
        fix.velocity = *velocity;
    }
    return fix;
}

std::optional<GPSMessage> GPSMessage::parse(const nlohmann::json &message)
{
    GPSMessage m;
    if (!m.read_header(message) || !message.contains("fix") ||
        !message.at("fix").is_number_integer())
    {
        return std::nullopt;
    }
    const auto quality = message.at("fix").get<int>();
    if (quality != 0 && quality != 1 && quality != 2 && quality != 4 && quality != 5)
    {
        return std::nullopt;
    }
    m.quality = static_cast<Quality>(quality);

    if (m.has_fix())
    {
        if (!read_number(message, "lat", m.latitude) || !read_number(message, "lon", m.longitude) ||
            !read_number(message, "alt", m.altitude) || std::abs(m.latitude) > 90.0 ||
            std::abs(m.longitude) > 180.0)
        {
            return std::nullopt;
        }
    }

    if (message.contains("vel"))
    {
        const auto &vel = message.at("vel");
        if (!vel.is_array() || vel.size() != 3)
        {
            return std::nullopt;
        }
        std::array<real_t, 3> v{};
        for (std::size_t i = 0; i < 3; ++i)
        {
            if (!vel[i].is_number() || !std::isfinite(vel[i].get<real_t>()))
            {
                return std::nullopt;
            }
            v[i] = vel[i].get<real_t>();
        }
        m.velocity = v;
    }
    if (message.contains("hdop"))
    {
        real_t hdop = 0.0;
        if (!read_number(message, "hdop", hdop) || hdop < 0.0)
        {
            return std::nullopt;
        }
        m.hdop = hdop;
    }
    if (message.contains("sats"))
    {
        const auto &sats = message.at("sats");
        if (!sats.is_number_unsigned() && !(sats.is_number_integer() && sats.get<long long>() >= 0))
        {
            return std::nullopt;
        }
        m.satellites = sats.get<uint_t>();
    }
    return m;
}

std::optional<GPSMessage> GPSMessage::parse(const std::string &text)
{
    const auto json = network::parse_message(text);
    return json ? parse(*json) : std::nullopt;
}

} // namespace sensors
} // namespace bitsim
