#include "bitsim/sensors/battery_monitor_sensor.h"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace bitsim
{
namespace sensors
{

const std::string BatteryMonitorSensor::SENSOR_TYPE = "BatteryMonitorSensor";

std::shared_ptr<BatteryMonitorSensor> BatteryMonitorSensor::create(const std::string &backend_type,
                                                                   const std::string &name)
{
    return std::make_shared<BatteryMonitorSensor>(
        backends::BatteryMonitorBackendBase::create(backend_type), name);
}

BatteryMonitorSensor::BatteryMonitorSensor(
    std::shared_ptr<backends::BatteryMonitorBackendBase> backend, const std::string &name)
    : SensorBase(SENSOR_TYPE, name), backend_(std::move(backend))
{
    if (!backend_)
    {
        throw std::logic_error("BatteryMonitorSensor needs a backend");
    }
}

void BatteryMonitorSensor::init()
{
    values_ = {0.0, 0.0, std::numeric_limits<real_t>::quiet_NaN(), 0.0};
    enable();
}

const std::vector<real_t> &BatteryMonitorSensor::read_values()
{
    if (!is_enabled())
    {
        return values_;
    }
    auto values = backend_->read_values();
    if (values.size() != 4)
    {
        throw std::logic_error("The battery monitor backend read " + std::to_string(values.size()) +
                               " values, not 4");
    }
    values_ = std::move(values);
    return values_;
}

real_t BatteryMonitorSensor::voltage() const { return value_(0); }

real_t BatteryMonitorSensor::current() const { return value_(1); }

std::optional<real_t> BatteryMonitorSensor::state_of_charge() const
{
    const real_t soc = values_.size() == 4 ? values_[2] : std::numeric_limits<real_t>::quiet_NaN();
    return std::isnan(soc) ? std::nullopt : std::optional<real_t>(soc);
}

bool BatteryMonitorSensor::is_cut_off() const { return value_(3) > 0.5; }

} // namespace sensors
} // namespace bitsim
