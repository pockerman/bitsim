#ifndef BITSIM_SENSORS_MESSAGES_INFRARED_H
#define BITSIM_SENSORS_MESSAGES_INFRARED_H

#include "bitsim/bitsim_types.h"
#include "bitsim/extern/nlohmann/json/json.hpp"
#include "bitsim/sensors/messages/message_base.h"

#include <optional>
#include <string>
#include <vector>

namespace bitsim
{
namespace sensors
{

/**
 * @struct InfraredMessage
 * @brief A reading of an array of infrared reflectance sensors, on `<robot>/<array>/data`
 * (\ref bitsim_mqtt), one value per element:
 *
 * @code
 * {"seq": 812, "t": 81.234, "values": [0.91, 0.12, 0.88]}
 * @endcode
 *
 * Each value is the share of the infrared light the floor under the element reflects back, from 0
 * for black to 1 for white.
 */
struct InfraredMessage : MessageBase
{
    /// The reflectance under each element, in [0, 1]
    std::vector<real_t> values;

    /// The message, or none if it is not one
    static std::optional<InfraredMessage> parse(const nlohmann::json &message);
    static std::optional<InfraredMessage> parse(const std::string &text);
    static std::optional<InfraredMessage> parse(const char *text)
    {
        return parse(std::string(text));
    }
};

} // namespace sensors
} // namespace bitsim

#endif // BITSIM_SENSORS_MESSAGES_INFRARED_H
