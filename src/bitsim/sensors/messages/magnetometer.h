#ifndef BITSIM_SENSORS_MESSAGES_MAGNETOMETER_H
#define BITSIM_SENSORS_MESSAGES_MAGNETOMETER_H

#include "bitsim/bitsim_types.h"
#include "bitsim/extern/nlohmann/json/json.hpp"
#include "bitsim/sensors/messages/message_base.h"

#include <array>
#include <optional>
#include <string>

namespace bitsim
{
namespace sensors
{

/**
 * @struct MagnetometerMessage
 * @brief A reading of a three axis magnetometer, on `<robot>/<magnetometer>/data`
 * (\ref bitsim_mqtt):
 *
 * @code
 * {"seq": 812, "t": 81.234, "field": [19.6, -3.2, -44.8]}
 * @endcode
 *
 * `field` is the magnetic field along the axes of the magnetometer [uT], as it reads it: the board
 * does not take off hard or soft iron; estimation::MagnetometerCalibration does.
 */
struct MagnetometerMessage : MessageBase
{
    std::array<real_t, 3> field{0.0, 0.0, 0.0};

    /// The message, or none if it is not one
    static std::optional<MagnetometerMessage> parse(const nlohmann::json &message);
    static std::optional<MagnetometerMessage> parse(const std::string &text);
    static std::optional<MagnetometerMessage> parse(const char *text)
    {
        return parse(std::string(text));
    }
};

} // namespace sensors
} // namespace bitsim

#endif // BITSIM_SENSORS_MESSAGES_MAGNETOMETER_H
