#include "bitsim/network/messages.h"

#include <cctype>
#include <cmath>
#include <ctime>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace bitsim
{
namespace network
{

namespace
{
void check_name(const std::string &name, const char *what)
{
    if (name.empty() || name.find_first_of("/+#") != std::string::npos)
    {
        throw std::invalid_argument(std::string("The ") + what + " name \"" + name +
                                    "\" cannot be in an MQTT topic: it is empty, or has a /, + "
                                    "or #");
    }
}
} // namespace

std::string to_string(Stream stream)
{
    switch (stream)
    {
    case Stream::DATA:
        return "data";
    case Stream::COMMAND:
        return "command";
    case Stream::STATE:
        return "state";
    }
    return "data";
}

std::string topic(const std::string &robot, const std::string &device, Stream stream)
{
    check_name(robot, "robot");
    check_name(device, "device");
    return robot + "/" + device + "/" + to_string(stream);
}

std::string status_topic(const std::string &robot)
{
    check_name(robot, "robot");
    return robot + "/status";
}

std::string utc_stamp(std::chrono::system_clock::time_point time)
{
    using namespace std::chrono;
    const auto ms = duration_cast<milliseconds>(time.time_since_epoch()).count();
    // floor, so that a moment before the epoch still splits into seconds and milliseconds
    auto seconds = ms / 1000;
    auto millis = ms % 1000;
    if (millis < 0)
    {
        millis += 1000;
        seconds -= 1;
    }
    const std::time_t whole = static_cast<std::time_t>(seconds);
    std::tm tm{};
    gmtime_r(&whole, &tm);
    std::ostringstream out;
    out << std::put_time(&tm, "%Y-%m-%dT%H:%M:%S") << '.' << std::setw(3) << std::setfill('0')
        << millis << 'Z';
    return out.str();
}

std::optional<std::chrono::system_clock::time_point> parse_utc_stamp(const std::string &text)
{
    std::tm tm{};
    std::istringstream in(text);
    in >> std::get_time(&tm, "%Y-%m-%dT%H:%M:%S");
    if (in.fail())
    {
        return std::nullopt;
    }
    long millis = 0;
    if (in.peek() == '.')
    {
        in.get();
        std::string digits;
        while (std::isdigit(in.peek()))
        {
            digits += static_cast<char>(in.get());
        }
        if (digits.empty())
        {
            return std::nullopt;
        }
        // a fraction of a second, to the millisecond
        digits = (digits + "00").substr(0, 3);
        millis = std::stol(digits);
    }
    if (in.get() != 'Z' || in.peek() != std::char_traits<char>::eof())
    {
        return std::nullopt;
    }
    const std::time_t seconds = timegm(&tm);
    return std::chrono::system_clock::from_time_t(seconds) + std::chrono::milliseconds(millis);
}

std::optional<MessageHeader> MessageHeader::read(const nlohmann::json &message)
{
    if (!message.is_object() || !message.contains("seq") || !message.contains("t"))
    {
        return std::nullopt;
    }
    const auto &seq = message.at("seq");
    const auto &t = message.at("t");
    if (!seq.is_number_unsigned() && !(seq.is_number_integer() && seq.get<long long>() >= 0))
    {
        return std::nullopt;
    }
    if (!t.is_number() || !std::isfinite(t.get<real_t>()))
    {
        return std::nullopt;
    }
    MessageHeader header;
    header.seq = seq.get<std::uint64_t>();
    header.t = t.get<real_t>();
    if (message.contains("stamp"))
    {
        const auto &stamp = message.at("stamp");
        if (!stamp.is_string())
        {
            return std::nullopt;
        }
        header.stamp = parse_utc_stamp(stamp.get<std::string>());
        if (!header.stamp)
        {
            return std::nullopt;
        }
    }
    return header;
}

void MessageHeader::write(nlohmann::json &message) const
{
    message["seq"] = seq;
    message["t"] = t;
    if (stamp)
    {
        message["stamp"] = utc_stamp(*stamp);
    }
}

std::optional<nlohmann::json> parse_message(const std::string &text)
{
    auto json = nlohmann::json::parse(text, nullptr, false);
    if (json.is_discarded() || !json.is_object())
    {
        return std::nullopt;
    }
    return json;
}

std::uint64_t SequenceTracker::accept(std::uint64_t seq)
{
    std::uint64_t lost = 0;
    if (last_)
    {
        if (seq > *last_)
        {
            lost = seq - *last_ - 1;
        }
        else
        {
            ++n_restarts_; // a number the board has had: it started counting again
        }
    }
    last_ = seq;
    n_lost_ += lost;
    ++n_received_;
    return lost;
}

std::optional<StatusMessage> StatusMessage::read(const nlohmann::json &message)
{
    if (!message.is_object() || !message.contains("online") || !message.at("online").is_boolean())
    {
        return std::nullopt;
    }
    StatusMessage status;
    status.online = message.at("online").get<bool>();
    if (message.contains("t") && message.at("t").is_number())
    {
        status.t = message.at("t").get<real_t>();
    }
    if (message.contains("board") && message.at("board").is_string())
    {
        status.board = message.at("board").get<std::string>();
    }
    if (message.contains("version") && message.at("version").is_string())
    {
        status.version = message.at("version").get<std::string>();
    }
    return status;
}

nlohmann::json StatusMessage::to_json() const
{
    nlohmann::json j{{"online", online}};
    if (t)
    {
        j["t"] = *t;
    }
    if (board)
    {
        j["board"] = *board;
    }
    if (version)
    {
        j["version"] = *version;
    }
    return j;
}

nlohmann::json device_section(const nlohmann::json &section, const std::string &device,
                              const nlohmann::json &mqtt)
{
    nlohmann::json result = section;
    if (!result.contains("device"))
    {
        result["device"] = device;
    }
    if (mqtt.is_object())
    {
        for (const char *key : {"robot", "broker"})
        {
            if (mqtt.contains(key) && !result.contains(key))
            {
                result[key] = mqtt.at(key);
            }
        }
    }
    return result;
}

} // namespace network
} // namespace bitsim
