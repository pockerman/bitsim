#include "bitsim/sensors/gps_sensor.h"

#include <stdexcept>
#include <utility>

namespace bitsim
{
namespace sensors
{

const std::string GPSSensor::SENSOR_TYPE = "GPSSensor";

std::shared_ptr<GPSSensor> GPSSensor::create(const std::string &backend_type,
                                             const std::string &name)
{
    return std::make_shared<GPSSensor>(backends::GPSBackendBase::create(backend_type), name);
}

GPSSensor::GPSSensor(std::shared_ptr<backends::GPSBackendBase> backend, const std::string &name)
    : SensorBase(SENSOR_TYPE, name), backend_(std::move(backend))
{
    if (!backend_)
    {
        throw std::logic_error("GPSSensor needs a backend");
    }
}

void GPSSensor::init()
{
    values_ = GPSFix().values();
    enable();
}

const std::vector<real_t> &GPSSensor::read_values()
{
    if (!is_enabled())
    {
        return values_;
    }
    auto values = backend_->read_values();
    if (values.size() != 7)
    {
        throw std::logic_error("The GPS backend read " + std::to_string(values.size()) +
                               " values, not 7");
    }
    values_ = std::move(values);
    return values_;
}

GPSFix GPSSensor::fix() const
{
    if (values_.size() != 7)
    {
        return GPSFix();
    }
    return GPSFix::from_values(values_, backend_->fix().time);
}

} // namespace sensors
} // namespace bitsim
