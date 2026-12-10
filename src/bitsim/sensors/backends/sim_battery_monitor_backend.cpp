#include "bitsim/sensors/backends/sim_battery_monitor_backend.h"

#include <limits>
#include <stdexcept>

namespace bitsim
{
namespace sensors::backends
{

const std::string SIM_BatteryMonitorBackend::BACKEND_TYPE = "SIMULATION";

void SIM_BatteryMonitorBackend::Errors::read(const nlohmann::json &j)
{
    voltage_noise = j.value("voltage_noise", voltage_noise);
    current_noise = j.value("current_noise", current_noise);
    report_soc = j.value("report_soc", report_soc);
    seed = j.value("seed", seed);
}

SIM_BatteryMonitorBackend::SIM_BatteryMonitorBackend()
    : BatteryMonitorBackendBase(BACKEND_TYPE), generator_(errors_.seed)
{
}

void SIM_BatteryMonitorBackend::set_errors(const Errors &errors)
{
    if (errors.voltage_noise < 0.0 || errors.current_noise < 0.0)
    {
        throw std::invalid_argument("A battery monitor's noise cannot be negative");
    }
    errors_ = errors;
    generator_.seed(errors_.seed);
}

void SIM_BatteryMonitorBackend::load(const nlohmann::json &j)
{
    BatteryMonitorBackendBase::load(j);
    auto errors = errors_;
    errors.read(j);
    set_errors(errors);
}

std::vector<real_t> SIM_BatteryMonitorBackend::read_values()
{
    if (!battery_)
    {
        throw std::logic_error("SIM_BatteryMonitorBackend has no battery: call set_battery()");
    }
    auto noise = [this](real_t sigma)
    { return sigma > 0.0 ? std::normal_distribution<real_t>(0.0, sigma)(generator_) : 0.0; };
    const real_t voltage = battery_->voltage() + noise(errors_.voltage_noise);
    const real_t current = battery_->current() + noise(errors_.current_noise);
    const real_t soc =
        errors_.report_soc ? battery_->state_of_charge() : std::numeric_limits<real_t>::quiet_NaN();
    return {voltage, current, soc, battery_->is_cut_off() ? 1.0 : 0.0};
}

} // namespace sensors::backends
} // namespace bitsim
