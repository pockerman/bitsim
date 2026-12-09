#ifndef BITSIM_SENSORS_MESSAGES_ULTRASOUND_H
#define BITSIM_SENSORS_MESSAGES_ULTRASOUND_H

#include "bitsim/bitsim_types.h"
#include "bitsim/extern/nlohmann/json/json.hpp"
#include "bitsim/sensors/messages/message_base.h"

#include <optional>
#include <string>

namespace bitsim
{
namespace sensors
{

/**
 * @struct UltrasoundMessage
 * @brief A reading of an ultrasonic range finder, on `<robot>/<sonar>/data` (\ref bitsim_mqtt):
 *
 * @code
 * {"seq": 812, "t": 81.234, "distance": 0.62}
 * {"seq": 813, "t": 81.334, "distance": null}
 * @endcode
 *
 * `distance` to the nearest echo [m], or `null` with no echo within range.
 */
struct UltrasoundMessage : MessageBase
{
    /// The distance to the nearest echo [m]; none with no echo
    std::optional<real_t> distance;

    /// The message, or none if it is not one
    static std::optional<UltrasoundMessage> parse(const nlohmann::json &message);
    static std::optional<UltrasoundMessage> parse(const std::string &text);
    static std::optional<UltrasoundMessage> parse(const char *text)
    {
        return parse(std::string(text));
    }
};

} // namespace sensors
} // namespace bitsim

#endif // BITSIM_SENSORS_MESSAGES_ULTRASOUND_H
