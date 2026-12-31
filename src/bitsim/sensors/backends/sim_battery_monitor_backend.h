#ifndef BITSIM_SENSORS_BACKENDS_SIM_BATTERY_MONITOR_BACKEND_H
#define BITSIM_SENSORS_BACKENDS_SIM_BATTERY_MONITOR_BACKEND_H

#include "bitsim/actuators/battery.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/sensors/backends/battery_monitor_backend_base.h"

#include <memory>
#include <random>
#include <string>
#include <vector>

namespace bitsim
{
namespace sensors::backends
{

/**
 * @class SIM_BatteryMonitorBackend
 * @ingroup bitsim_sensors_backends
 * @brief A battery monitor on a simulated actuators::Battery: it reads the battery's voltage and
 * current, with noise, and, if `report_soc` is set, its state of charge, which a real monitor such
 * as an INA219 does not know.
 */
class SIM_BatteryMonitorBackend final : public BatteryMonitorBackendBase
{
  public:
    static const std::string BACKEND_TYPE;

    struct Errors
    {
        real_t voltage_noise{0.0}; ///< standard deviation [V]
        real_t current_noise{0.0}; ///< standard deviation [A]
        bool report_soc{false};    ///< whether the monitor knows the state of charge
        uint_t seed{42};

        ///
        /// @brief Read the keys voltage_noise, current_noise, report_soc and seed, all optional
        ///
        void read(const nlohmann::json &j);
    };

    SIM_BatteryMonitorBackend();

    ///
    /// @brief The battery to read. It is shared, so it can be stepped elsewhere
    ///
    void set_battery(std::shared_ptr<actuators::Battery> battery) { battery_ = std::move(battery); }
    std::shared_ptr<actuators::Battery> battery() const noexcept { return battery_; }

    ///
    /// @brief Set the errors, and start the noise again from their seed. Throws
    /// std::invalid_argument for a negative noise
    ///
    void set_errors(const Errors &errors);
    const Errors &errors() const noexcept { return errors_; }

    ///
    /// @brief Read the settings, see BatteryMonitorBackendBase::load(), and the errors
    ///
    void load(const nlohmann::json &j) override;

    ///
    /// @return The voltage, the current, the state of charge or NaN, and whether it is cut off
    /// @throws std::logic_error With no battery
    ///
    std::vector<real_t> read_values() override;

    std::optional<uint_t> reading_count() const override { return std::nullopt; }

  private:
    std::shared_ptr<actuators::Battery> battery_;
    Errors errors_;
    std::mt19937 generator_;
};

} // namespace sensors::backends
} // namespace bitsim

#endif // BITSIM_SENSORS_BACKENDS_SIM_BATTERY_MONITOR_BACKEND_H
