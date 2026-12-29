#ifndef BITSIM_SENSORS_MESSAGES_SENSOR_READING_H
#define BITSIM_SENSORS_MESSAGES_SENSOR_READING_H

#include "bitsim/bitsim_types.h"
#include "bitsim/extern/nlohmann/json/json_fwd.hpp"

#include <string>
#include <vector>

namespace bitsim
{
namespace sensors
{

///
/// @ingroup bitsim_sensors
/// @brief What a sensor read, and which sensor read it
///
struct SensorReading
{
    /// @brief The sensor's name, SensorBase::sensor_name(), as the robot's SensorManager knows it
    std::string sensor;

    /// @brief The values of SensorBase::read_values(), in the order and units its sensor
    /// documents, such as an IMU's specific force and angular velocity
    std::vector<real_t> values;

    /// @brief As JSON, as it goes from one process to another
    nlohmann::json to_json() const;

    ///
    /// @brief The one that to_json() wrote
    /// @throws nlohmann::json::exception if the JSON is not one
    ///
    static SensorReading from_json(const nlohmann::json &value);
};

} // namespace sensors
} // namespace bitsim

#endif // BITSIM_SENSORS_MESSAGES_SENSOR_READING_H
