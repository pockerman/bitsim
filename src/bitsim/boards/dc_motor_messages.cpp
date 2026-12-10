#include "bitsim/boards/dc_motor_messages.h"

#include <cmath>

namespace bitsim
{
namespace boards
{

namespace
{
// An array of finite numbers, not empty
bool read_numbers(const nlohmann::json &message, const char *key, std::vector<real_t> &values)
{
    if (!message.contains(key) || !message.at(key).is_array() || message.at(key).empty())
    {
        return false;
    }
    values.clear();
    for (const auto &v : message.at(key))
    {
        if (!v.is_number() || !std::isfinite(v.get<real_t>()))
        {
            return false;
        }
        values.push_back(v.get<real_t>());
    }
    return true;
}
} // namespace

nlohmann::json DCMotorsCommand::to_json() const
{
    nlohmann::json message;
    header.write(message);
    message["speed"] = speed;
    return message;
}

std::optional<DCMotorsCommand> DCMotorsCommand::parse(const nlohmann::json &message)
{
    const auto header = network::MessageHeader::read(message);
    DCMotorsCommand command;
    if (!header || !read_numbers(message, "speed", command.speed))
    {
        return std::nullopt;
    }
    command.header = *header;
    return command;
}

std::optional<DCMotorsCommand> DCMotorsCommand::parse(const std::string &text)
{
    const auto json = network::parse_message(text);
    return json ? parse(*json) : std::nullopt;
}

nlohmann::json DCMotorsState::to_json() const
{
    nlohmann::json message;
    header.write(message);
    message["ack"] = ack;
    message["angle"] = angle;
    message["speed"] = speed;
    if (current)
    {
        message["current"] = *current;
    }
    return message;
}

std::optional<DCMotorsState> DCMotorsState::parse(const nlohmann::json &message)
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

    DCMotorsState state;
    state.header = *header;
    state.ack = ack.get<std::uint64_t>();
    if (!read_numbers(message, "angle", state.angle) ||
        !read_numbers(message, "speed", state.speed) || state.speed.size() != state.angle.size())
    {
        return std::nullopt;
    }
    if (message.contains("current"))
    {
        std::vector<real_t> current;
        if (!read_numbers(message, "current", current) || current.size() != state.angle.size())
        {
            return std::nullopt;
        }
        state.current = current;
    }
    return state;
}

std::optional<DCMotorsState> DCMotorsState::parse(const std::string &text)
{
    const auto json = network::parse_message(text);
    return json ? parse(*json) : std::nullopt;
}

} // namespace boards
} // namespace bitsim
