#ifndef BITSIM_SENSORS_MESSAGES_IMU_H
#define BITSIM_SENSORS_MESSAGES_IMU_H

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
 * @struct IMUMessage
 * @brief A reading of an inertial measurement unit with a three axis accelerometer and a three
 * axis gyroscope, on `<robot>/<imu>/data` (\ref bitsim_mqtt):
 *
 * @code
 * {"seq": 812, "t": 81.234, "accel": [0.12, -0.03, 9.79], "gyro": [0.001, -0.002, 0.35]}
 * @endcode
 *
 * `accel` is the specific force [m/s^2]: the acceleration less gravity, so 9.81 up at rest.
 * `gyro` is the angular velocity [rad/s]. Both are along the axes of the IMU. `temp`, its
 * temperature [C], is optional.
 */
struct IMUMessage : MessageBase
{
    std::array<real_t, 3> accel{0.0, 0.0, 0.0};
    std::array<real_t, 3> gyro{0.0, 0.0, 0.0};
    std::optional<real_t> temp;

    /// The message, or none if it is not one
    static std::optional<IMUMessage> parse(const nlohmann::json &message);
    static std::optional<IMUMessage> parse(const std::string &text);
    static std::optional<IMUMessage> parse(const char *text) { return parse(std::string(text)); }
};

} // namespace sensors
} // namespace bitsim

#endif // BITSIM_SENSORS_MESSAGES_IMU_H
