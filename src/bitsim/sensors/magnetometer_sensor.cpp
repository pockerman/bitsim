#include "bitsim/sensors/magnetometer_sensor.h"

#include <stdexcept>
#include <utility>

namespace bitsim
{
namespace sensors
{

const std::string MagnetometerSensor::SENSOR_TYPE = "MagnetometerSensor";

std::shared_ptr<MagnetometerSensor> MagnetometerSensor::create(const std::string &backend_type,
                                                               const std::string &name)
{
    return std::make_shared<MagnetometerSensor>(
        backends::MagnetometerBackendBase::create(backend_type), name);
}

MagnetometerSensor::MagnetometerSensor(std::shared_ptr<backends::MagnetometerBackendBase> backend,
                                       const std::string &name)
    : SensorBase(SENSOR_TYPE, name), backend_(std::move(backend))
{
    if (!backend_)
    {
        throw std::logic_error("MagnetometerSensor needs a backend");
    }
}

void MagnetometerSensor::init()
{
    values_.assign(3, 0.0);
    enable();
}

const std::vector<real_t> &MagnetometerSensor::read_values()
{
    if (!is_enabled())
    {
        return values_;
    }
    auto values = backend_->read_values();
    if (values.size() != 3)
    {
        throw std::logic_error("The magnetometer backend read " + std::to_string(values.size()) +
                               " values, not 3");
    }
    values_ = std::move(values);
    return values_;
}

std::array<real_t, 3> MagnetometerSensor::field() const
{
    if (values_.size() != 3)
    {
        return {0.0, 0.0, 0.0};
    }
    return {values_[0], values_[1], values_[2]};
}

} // namespace sensors
} // namespace bitsim
