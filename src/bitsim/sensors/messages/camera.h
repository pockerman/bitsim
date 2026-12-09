#ifndef BITSIM_SENSORS_MESSAGES_CAMERA_H
#define BITSIM_SENSORS_MESSAGES_CAMERA_H

#include "bitsim/bitsim_config.h"

#ifdef BITSIM_OPENCV

#include "bitsim/extern/nlohmann/json/json.hpp"
#include "bitsim/sensors/messages/message_base.h"

#include <opencv2/opencv.hpp>

#include <optional>
#include <string>

namespace bitsim
{
namespace sensors
{

/**
 * @struct CameraMessage
 * @brief A frame of a camera, on `<robot>/<camera>/data` (\ref bitsim_mqtt):
 *
 * @code
 * {"seq": 812, "t": 81.234, "format": "jpeg", "image": "/9j/4AAQSkZJRgABAQ..."}
 * @endcode
 *
 * `image` is the frame, compressed as `format` says, in base64; `jpeg` and `png` can be read.
 */
struct CameraMessage : MessageBase
{
    cv::Mat image;

    /// The message, or none if it is not one, or its image cannot be read
    static std::optional<CameraMessage> parse(const nlohmann::json &message);
    static std::optional<CameraMessage> parse(const std::string &text);
    static std::optional<CameraMessage> parse(const char *text) { return parse(std::string(text)); }
};

} // namespace sensors
} // namespace bitsim

#endif

#endif // BITSIM_SENSORS_MESSAGES_CAMERA_H
