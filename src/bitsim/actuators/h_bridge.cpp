#include "bitsim/actuators/h_bridge.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace bitsim
{
namespace actuators
{

namespace
{
void read_if_present(const nlohmann::json &j, const std::string &key, real_t &value)
{
    if (j.contains(key))
    {
        value = j.at(key).get<real_t>();
    }
}
} // namespace

HBridgeParameters HBridgeParameters::tb6612()
{
    HBridgeParameters p;
    p.on_resistance = 0.5;
    p.voltage_drop = 0.0;
    p.current_limit = 3.2;
    return p;
}

HBridgeParameters HBridgeParameters::l298n()
{
    HBridgeParameters p;
    p.on_resistance = 0.3;
    p.voltage_drop = 2.0;
    p.current_limit = 2.0;
    return p;
}

void HBridgeParameters::read(const nlohmann::json &j)
{
    read_if_present(j, "on_resistance", on_resistance);
    read_if_present(j, "voltage_drop", voltage_drop);
    read_if_present(j, "current_limit", current_limit);
}

HBridge::HBridge(const HBridgeParameters &parameters) : parameters_(parameters)
{
    if (parameters_.on_resistance < 0.0 || parameters_.voltage_drop < 0.0 ||
        !(parameters_.current_limit > 0.0))
    {
        throw std::invalid_argument("HBridge: the resistance and the drop must not be negative, "
                                    "and the current limit must be positive");
    }
}

bool HBridge::is_limiting(real_t current) const noexcept
{
    return std::abs(current) > parameters_.current_limit;
}

real_t HBridge::output_voltage(real_t duty, real_t supply_voltage, real_t current) const
{
    if (is_limiting(current))
    {
        return 0.0;
    }
    const real_t drive = std::clamp(duty, -1.0, 1.0) * supply_voltage;
    // the drop opposes the drive, and cannot reverse it
    const real_t drop = std::copysign(std::min(parameters_.voltage_drop, std::abs(drive)), drive);
    return drive - drop - parameters_.on_resistance * current;
}

real_t HBridge::supply_current(real_t duty, real_t current) const
{
    if (is_limiting(current))
    {
        return 0.0;
    }
    return std::clamp(duty, -1.0, 1.0) * current;
}

} // namespace actuators
} // namespace bitsim
