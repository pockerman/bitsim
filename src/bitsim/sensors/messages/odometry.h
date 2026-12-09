#ifndef BITSIM_SENSORS_MESSAGES_ODOMETRY_H
#define BITSIM_SENSORS_MESSAGES_ODOMETRY_H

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
 * @struct OdometryMessage
 * @brief A pose a board works out itself, on `<robot>/<odometry>/data` (\ref bitsim_mqtt):
 *
 * @code
 * {"seq": 812, "t": 81.234, "x": 1.25, "y": -0.40, "yaw": 0.52}
 * @endcode
 *
 * `x` and `y` [m] and `yaw` [rad], in the frame the board started in.
 */
struct OdometryMessage : MessageBase
{
    real_t x{0.0};   ///< [m]
    real_t y{0.0};   ///< [m]
    real_t yaw{0.0}; ///< [rad]

    /// The message, or none if it is not one
    static std::optional<OdometryMessage> parse(const nlohmann::json &message);
    static std::optional<OdometryMessage> parse(const std::string &text);
    static std::optional<OdometryMessage> parse(const char *text)
    {
        return parse(std::string(text));
    }
};

} // namespace sensors
} // namespace bitsim

#endif // BITSIM_SENSORS_MESSAGES_ODOMETRY_H
