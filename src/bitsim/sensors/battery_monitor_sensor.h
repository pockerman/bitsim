#ifndef BITSIM_SENSORS_BATTERY_MONITOR_SENSOR_H
#define BITSIM_SENSORS_BATTERY_MONITOR_SENSOR_H

#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/sensors/backends/battery_monitor_backend_base.h"
#include "bitsim/sensors/sensor_base.h"

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace bitsim
{
namespace sensors
{

/**
 * @class BatteryMonitorSensor
 * @ingroup bitsim_sensors
 * @brief A battery monitor, such as an INA219: the voltage at the terminals of a battery and the
 * current drawn from it.
 *
 * read_values() gives four values: the voltage [V], the current [A], negative while the battery
 * charges, the state of charge, NaN if the monitor does not know it, and 1 if the protection has
 * cut the battery off, else 0. voltage(), current(), state_of_charge() and is_cut_off() pick them
 * out of the last read. backends::SIM_BatteryMonitorBackend reads a simulated actuators::Battery,
 * and backends::MQTT_BatteryMonitorBackend a monitor on a board.
 */
class BatteryMonitorSensor final : public SensorBase
{
  public:
    static const std::string SENSOR_TYPE;

    ///
    /// @brief A sensor with a new backend of the given type, see
    /// backends::BatteryMonitorBackendBase::create
    ///
    static std::shared_ptr<BatteryMonitorSensor> create(const std::string &backend_type,
                                                        const std::string &name);

    ///
    /// @brief Throws std::logic_error for no backend
    ///
    explicit BatteryMonitorSensor(std::shared_ptr<backends::BatteryMonitorBackendBase> backend,
                                  const std::string &name = consts::INVALID_STR);

    /// Enable the sensor, reading zeros, and no state of charge, until the first read
    void init() override;

    /// Read the backend, if the sensor is enabled
    const std::vector<real_t> &read_values() override;

    std::string backend_type_str() const override { return backend_->backend_type_str(); }
    std::string sensor_units() const override { return backend_->sensor_units(); }
    std::shared_ptr<backends::SensorBackendBase> backend_ptr() const override { return backend_; }

    std::shared_ptr<backends::BatteryMonitorBackendBase> battery_monitor_backend() const noexcept
    {
        return backend_;
    }

    /// The voltage at the last read [V]
    real_t voltage() const;

    /// The current at the last read [A]
    real_t current() const;

    /// The state of charge at the last read, from 0 to 1, if the monitor knows it
    std::optional<real_t> state_of_charge() const;

    /// Whether the battery was cut off at the last read
    bool is_cut_off() const;

  private:
    real_t value_(std::size_t i) const { return values_.size() == 4 ? values_[i] : 0.0; }

    std::shared_ptr<backends::BatteryMonitorBackendBase> backend_;
};

} // namespace sensors
} // namespace bitsim

#endif // BITSIM_SENSORS_BATTERY_MONITOR_SENSOR_H
