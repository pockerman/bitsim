#include "bitsim/sensors/messages/imu.h"

#include "bitsim/network/messages.h"

namespace bitsim
{
namespace sensors
{

namespace
{
bool read_vector(const nlohmann::json &message, const char *key, std::array<real_t, 3> &v)
{
    if (!message.contains(key))
    {
        return false;
    }
    const auto &a = message.at(key);
    if (!a.is_array() || a.size() != 3)
    {
        return false;
    }
    for (std::size_t i = 0; i < 3; ++i)
    {
        if (!a[i].is_number())
        {
            return false;
        }
        v[i] = a[i].get<real_t>();
    }
    return true;
}
} // namespace

std::optional<IMUMessage> IMUMessage::parse(const nlohmann::json &message)
{
    IMUMessage m;
    if (!m.read_header(message) || !read_vector(message, "accel", m.accel) ||
        !read_vector(message, "gyro", m.gyro))
    {
        return std::nullopt;
    }
    if (message.contains("temp"))
    {
        if (!message.at("temp").is_number())
        {
            return std::nullopt;
        }
        m.temp = message.at("temp").get<real_t>();
    }
    return m;
}

std::optional<IMUMessage> IMUMessage::parse(const std::string &text)
{
    const auto json = network::parse_message(text);
    return json ? parse(*json) : std::nullopt;
}

} // namespace sensors
} // namespace bitsim
