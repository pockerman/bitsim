#include "bitsim/sensors/sensor_base.h"

#include <stdexcept>
#include <string>
#include <utility>

namespace bitsim
{
namespace sensors
{

std::string SensorBase::backend_type_str() const { return bitsim::consts::INVALID_STR; }
std::string SensorBase::sensor_units() const { return bitsim::consts::INVALID_STR; }

std::optional<uint_t> SensorBase::reading_count() const
{
    const auto backend = backend_ptr();
    return backend ? backend->reading_count() : std::nullopt;
}

void SensorBase::poll()
{
    if (is_enabled() && reading_count().has_value())
    {
        read_values();
    }
}

bool SensorBase::has_reading() const
{
    const auto count = reading_count();
    return !count || *count != 0;
}

void SensorBase::set_values(std::vector<real_t> values)
{
    if (!values_.empty() && values.size() != values_.size())
    {
        throw std::invalid_argument("SensorBase " + sensor_name_ + ": " +
                                    std::to_string(values.size()) + " values, not " +
                                    std::to_string(values_.size()));
    }
    values_ = std::move(values);
}

} // namespace sensors
} // namespace bitsim