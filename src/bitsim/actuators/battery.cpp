#include "bitsim/actuators/battery.h"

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

void check(const BatteryParameters &p)
{
    if (p.cells == 0 || !(p.capacity > 0.0) || p.resistance < 0.0 ||
        p.polarisation_resistance < 0.0 || p.polarisation_capacitance < 0.0 ||
        p.cutoff_cell_voltage < 0.0)
    {
        throw std::invalid_argument("Battery: the cells, the capacity and the resistances must be "
                                    "positive, or not negative");
    }
    if (p.cell_voltage.size() < 2)
    {
        throw std::invalid_argument("Battery: the cell voltage needs two points at least");
    }
    for (std::size_t i = 1; i < p.cell_voltage.size(); ++i)
    {
        if (!(p.cell_voltage[i].first > p.cell_voltage[i - 1].first))
        {
            throw std::invalid_argument("Battery: the states of charge of the cell voltage must "
                                        "increase");
        }
    }
}
} // namespace

BatteryParameters BatteryParameters::lipo(uint_t cells, real_t capacity)
{
    BatteryParameters p;
    p.cells = cells;
    p.capacity = capacity;
    // about 15 mOhm a cell for a pack of 2200 mAh, less for a larger one
    p.resistance = 0.015 * cells * 2.2 / capacity;
    p.polarisation_resistance = 0.01 * cells * 2.2 / capacity;
    return p;
}

BatteryParameters BatteryParameters::nimh(uint_t cells, real_t capacity)
{
    BatteryParameters p;
    p.cells = cells;
    p.capacity = capacity;
    p.resistance = 0.03 * cells * 2.0 / capacity;
    p.polarisation_resistance = 0.02 * cells * 2.0 / capacity;
    p.cell_voltage = {{0.00, 1.00}, {0.05, 1.15}, {0.10, 1.20}, {0.30, 1.24},
                      {0.50, 1.26}, {0.70, 1.28}, {0.90, 1.32}, {1.00, 1.40}};
    p.cutoff_cell_voltage = 0.9;
    return p;
}

void BatteryParameters::read(const nlohmann::json &j)
{
    if (j.contains("cells"))
    {
        cells = j.at("cells").get<uint_t>();
    }
    read_if_present(j, "capacity", capacity);
    read_if_present(j, "resistance", resistance);
    read_if_present(j, "polarisation_resistance", polarisation_resistance);
    read_if_present(j, "polarisation_capacitance", polarisation_capacitance);
    read_if_present(j, "cutoff_cell_voltage", cutoff_cell_voltage);
    if (j.contains("cell_voltage"))
    {
        cell_voltage = j.at("cell_voltage").get<std::vector<std::pair<real_t, real_t>>>();
    }
}

real_t BatteryParameters::open_circuit_voltage(real_t state_of_charge) const
{
    const real_t s =
        std::clamp(state_of_charge, cell_voltage.front().first, cell_voltage.back().first);
    const auto upper = std::upper_bound(cell_voltage.begin(), cell_voltage.end(), s,
                                        [](real_t value, const std::pair<real_t, real_t> &point)
                                        { return value < point.first; });
    if (upper == cell_voltage.end())
    {
        return cell_voltage.back().second * cells;
    }
    const auto lower = upper - 1;
    const real_t t = (s - lower->first) / (upper->first - lower->first);
    return (lower->second + t * (upper->second - lower->second)) * cells;
}

Battery::Battery(const BatteryParameters &parameters, real_t state_of_charge)
    : parameters_(parameters)
{
    check(parameters_);
    reset(state_of_charge);
}

void Battery::reset(real_t state_of_charge)
{
    if (!(state_of_charge >= 0.0 && state_of_charge <= 1.0))
    {
        throw std::invalid_argument("Battery: the state of charge must be from 0 to 1");
    }
    soc_ = state_of_charge;
    v1_ = 0.0;
    drawn_ = 0.0;
    current_ = 0.0;
    charge_drawn_ = 0.0;
    energy_drawn_ = 0.0;
    cut_off_ = false;
    update_voltage_();
}

void Battery::step(real_t dt)
{
    if (!(dt >= 0.0))
    {
        throw std::invalid_argument("Battery::step: dt must not be negative");
    }
    const auto &p = parameters_;
    // an open pack gives no current
    current_ = cut_off_ ? 0.0 : drawn_;
    drawn_ = 0.0;

    const real_t terminal = open_circuit_voltage() - p.resistance * current_ - v1_;
    energy_drawn_ += terminal * current_ * dt / 3600.0;
    charge_drawn_ += current_ * dt / 3600.0;
    soc_ = std::clamp(soc_ - current_ * dt / (3600.0 * p.capacity), 0.0, 1.0);

    // the polarisation relaxes towards R1 I with the time constant R1 C1, exactly over the step
    const real_t tau = p.polarisation_resistance * p.polarisation_capacitance;
    const real_t target = p.polarisation_resistance * current_;
    v1_ = tau > 0.0 ? target + (v1_ - target) * std::exp(-dt / tau) : target;

    update_voltage_();
}

void Battery::update_voltage_()
{
    if (cut_off_)
    {
        voltage_ = 0.0;
        return;
    }
    voltage_ = open_circuit_voltage() - parameters_.resistance * current_ - v1_;
    if (voltage_ < parameters_.cutoff_voltage() || (soc_ <= 0.0 && current_ > 0.0))
    {
        cut_off_ = true;
        voltage_ = 0.0;
    }
}

} // namespace actuators
} // namespace bitsim
