//
// Created by alex on 11/23/25.
//

#include "bitsim/bitsim_config.h"

#ifdef BITSIM_OPENCV

#include "bitsim/network/messages.h"
#include "bitsim/sensors/messages/camera.h"
#include <boost/beast/core/detail/base64.hpp>
#include <vector>
namespace bitsim
{
namespace sensors
{
std::optional<CameraMessage> CameraMessage::parse(const nlohmann::json &message)
{
    CameraMessage reading;
    if (!reading.read_header(message) || !message.contains("format") ||
        !message.at("format").is_string() || !message.contains("image") ||
        !message.at("image").is_string())
    {
        return std::nullopt;
    }
    const auto format = message.at("format").get<std::string>();
    if (format != "jpeg" && format != "png")
    {
        return std::nullopt;
    }

    const auto &encoded = message.at("image").get_ref<const std::string &>();
    std::string decoded;
    decoded.resize(encoded.size() * 3 / 4 + 4); // enough for what base64 decodes to
    const auto result =
        boost::beast::detail::base64::decode(decoded.data(), encoded.data(), encoded.size());
    decoded.resize(result.first);

    std::vector<uchar> buffer(decoded.begin(), decoded.end());
    reading.image = cv::imdecode(buffer, cv::IMREAD_COLOR);
    if (reading.image.empty())
    {
        return std::nullopt;
    }
    return reading;
}

std::optional<CameraMessage> CameraMessage::parse(const std::string &text)
{
    const auto json = network::parse_message(text);
    return json ? parse(*json) : std::nullopt;
}

} // namespace sensors
} // namespace bitsim

#endif
