#include "bitsim/sensors/sensor_manager.h"
#include "bitsim/bitsim_consts.h"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace bitsim
{
namespace sensors
{

namespace
{
// Times closer than this are the same time, so that a sensor whose period is a whole number of
// steps is read on the step it is due, whatever the rounding of the step times [s]
constexpr real_t TIME_TOLERANCE = 1.0e-9;

constexpr real_t NEVER_READ = std::numeric_limits<real_t>::quiet_NaN();
} // namespace

void SensorManager::add(sensor_ptr sensor)
{
    if (!sensor)
    {
        throw std::invalid_argument("SensorManager: cannot add a null sensor");
    }
    // Sensors without a name are allowed; they cannot be found with get()
    if (sensor->sensor_name() != consts::INVALID_STR && get(sensor->sensor_name()))
    {
        throw std::invalid_argument("SensorManager: there is already a sensor named " +
                                    sensor->sensor_name());
    }
    sensors_.push_back(sensor);
    next_read_.push_back(NEVER_READ);
}

void SensorManager::clear()
{
    sensors_.clear();
    next_read_.clear();
    read_.clear();
}

const std::vector<SensorManager::sensor_ptr> &SensorManager::update(real_t t)
{
    read_.clear();
    for (std::size_t i = 0; i < sensors_.size(); ++i)
    {
        auto &sensor = sensors_[i];
        if (!sensor->is_enabled())
        {
            continue;
        }

        const real_t period = sensor->sampling_period();
        real_t &next = next_read_[i];
        if (period > 0.0 && !std::isnan(next) && t + TIME_TOLERANCE < next)
        {
            continue; // not due yet
        }

        sensor->read_values();
        read_.push_back(sensor);

        // Keep to the schedule, next += period, so that the reads do not drift; but after a gap
        // longer than a period, start again from now rather than catch up
        next = std::isnan(next) ? t + period : next + period;
        if (next <= t + TIME_TOLERANCE)
        {
            next = t + period;
        }
    }
    return read_;
}

void SensorManager::read_all()
{
    for (auto &sensor : sensors_)
    {
        if (sensor->is_enabled())
        {
            sensor->read_values();
        }
    }
}

void SensorManager::reset()
{
    for (auto &next : next_read_)
    {
        next = NEVER_READ;
    }
    read_.clear();
}

SensorManager::sensor_ptr SensorManager::get(const std::string &name) const
{
    for (const auto &sensor : sensors_)
    {
        if (sensor->sensor_name() == name)
        {
            return sensor;
        }
    }
    return nullptr;
}

} // namespace sensors
} // namespace bitsim
