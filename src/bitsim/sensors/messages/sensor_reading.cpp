#include "bitsim/sensors/messages/sensor_reading.h"
#include "bitsim/extern/nlohmann/json/json.hpp"

namespace bitsim
{
namespace sensors
{

nlohmann::json SensorReading::to_json() const { return {{"sensor", sensor}, {"values", values}}; }

SensorReading SensorReading::from_json(const nlohmann::json &value)
{
    return {value.at("sensor").get<std::string>(), value.at("values").get<std::vector<real_t>>()};
}

} // namespace sensors
} // namespace bitsim
