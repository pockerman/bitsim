#include "bitsim/boards/servo_messages.h"

#include <cmath>

namespace bitsim
{
namespace boards
{

namespace
{
// Absent is fine; present must be a finite number
bool read_optional(const nlohmann::json &message, const char *key, std::optional<real_t> &value)
{
    if (!message.contains(key))
    {
        return true;
    }
    const auto &v = message.at(key);
    if (!v.is_number() || !std::isfinite(v.get<real_t>()))
    {
        return false;
    }
    value = v.get<real_t>();
    return true;
}
} // namespace

nlohmann::json ServoCommand::to_json() const
{
    nlohmann::json message;
    header.write(message);
    if (angle)
    {
        message["angle"] = *angle;
    }
    if (pulse_us)
    {
        message["pulse_us"] = *pulse_us;
    }
    return message;
}

std::optional<ServoCommand> ServoCommand::parse(const nlohmann::json &message)
{
    const auto header = network::MessageHeader::read(message);
    ServoCommand command;
    if (!header || !read_optional(message, "angle", command.angle) ||
        !read_optional(message, "pulse_us", command.pulse_us) ||
        command.angle.has_value() == command.pulse_us.has_value())
    {
        return std::nullopt;
    }
    command.header = *header;
    return command;
}

std::optional<ServoCommand> ServoCommand::parse(const std::string &text)
{
    const auto json = network::parse_message(text);
    return json ? parse(*json) : std::nullopt;
}

nlohmann::json ServoState::to_json() const
{
    nlohmann::json message;
    header.write(message);
    message["ack"] = ack;
    if (angle)
    {
        message["angle"] = *angle;
    }
    if (current)
    {
        message["current"] = *current;
    }
    return message;
}

std::optional<ServoState> ServoState::parse(const nlohmann::json &message)
{
    const auto header = network::MessageHeader::read(message);
    if (!header || !message.contains("ack"))
    {
        return std::nullopt;
    }
    const auto &ack = message.at("ack");
    if (!ack.is_number_unsigned() && !(ack.is_number_integer() && ack.get<long long>() >= 0))
    {
        return std::nullopt;
    }
    ServoState state;
    state.header = *header;
    state.ack = ack.get<std::uint64_t>();
    if (!read_optional(message, "angle", state.angle) ||
        !read_optional(message, "current", state.current))
    {
        return std::nullopt;
    }
    return state;
}

std::optional<ServoState> ServoState::parse(const std::string &text)
{
    const auto json = network::parse_message(text);
    return json ? parse(*json) : std::nullopt;
}

} // namespace boards
} // namespace bitsim
