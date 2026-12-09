#ifndef BITSIM_ACTUATORS_BATTERY_H
#define BITSIM_ACTUATORS_BATTERY_H

#include "bitsim/bitsim_types.h"
#include "bitsim/extern/nlohmann/json/json.hpp"

#include <utility>
#include <vector>

namespace bitsim
{
namespace actuators
{

///
/// @ingroup bitsim_actuators
/// @brief The constants of a battery pack. The defaults are those of a 3S lithium polymer pack of
/// 2200 mAh, a common pack for small robots: 12.6 V full, 11.1 V nominal, 9 V empty
///
struct BatteryParameters
{
    uint_t cells{3};          ///< cells in series
    real_t capacity{2.2};     ///< the charge of a full pack [A h]
    real_t resistance{0.045}; ///< the series resistance of the pack, R0 [Ohm]

    ///
    /// The slow part of the voltage sag: a resistance in parallel with a capacitance, in series
    /// with R0. Under a load the voltage sags by R0 at once, then by R1 more over about R1 C1, and
    /// recovers as slowly when the load goes
    ///
    real_t polarisation_resistance{0.03};    ///< R1 [Ohm]
    real_t polarisation_capacitance{1500.0}; ///< C1 [F]

    ///
    /// The open-circuit voltage of a cell against its state of charge, from 0, empty, to 1, full:
    /// pairs of state of charge and voltage [V], in increasing order of the state of charge.
    /// Between them it is interpolated linearly
    ///
    std::vector<std::pair<real_t, real_t>> cell_voltage{
        {0.00, 3.27}, {0.05, 3.50}, {0.10, 3.61}, {0.20, 3.69}, {0.30, 3.73}, {0.40, 3.77},
        {0.50, 3.81}, {0.60, 3.86}, {0.70, 3.93}, {0.80, 4.00}, {0.90, 4.08}, {1.00, 4.20}};

    ///
    /// The protection cuts the pack off when the voltage at its terminals falls below this times
    /// the cells, as the protection circuit of a pack, or the low voltage cut-off of a speed
    /// controller, would. Zero for no protection [V]
    ///
    real_t cutoff_cell_voltage{3.0};

    ///
    /// @brief A lithium polymer pack: 4.2 V a cell full, 3.7 V nominal, cut off at 3.0 V
    ///
    static BatteryParameters lipo(uint_t cells, real_t capacity);

    ///
    /// @brief A nickel metal hydride pack, as of AA cells: 1.4 V a cell full, 1.2 V nominal, cut
    /// off at 1.0 V, with a flatter curve and more resistance than lithium polymer
    ///
    static BatteryParameters nimh(uint_t cells, real_t capacity);

    ///
    /// @brief Read the parameters that are in the JSON object. The others keep their values
    ///
    void read(const nlohmann::json &j);

    /// The open-circuit voltage of the pack at the state of charge, clamped to [0, 1] [V]
    real_t open_circuit_voltage(real_t state_of_charge) const;

    /// The voltage the pack is cut off at [V]
    real_t cutoff_voltage() const noexcept { return cutoff_cell_voltage * cells; }
};

/**
 * @class Battery
 * @ingroup bitsim_actuators
 * @brief A battery pack, as the equivalent circuit of a first-order Thevenin model: the
 * open-circuit voltage of its state of charge, behind a series resistance R0 and a polarisation
 * resistance R1 in parallel with a capacitance C1.
 *
 * The voltage at the terminals, with the current I drawn from the pack, is
 * \f$ V = V_{oc}(s) - R_0 I - v_1 \f$, with \f$ C_1 \, dv_1/dt = I - v_1 / R_1 \f$, and the state
 * of charge s falls as the charge is drawn: \f$ ds/dt = -I / Q \f$, with Q the capacity.
 *
 * The loads on a pack, such as the motor drivers of a robot, each draw() their current during a
 * step of the simulation, at the voltage() the pack had at the end of the step before; step(dt)
 * then advances the pack with the sum of the currents. A negative current charges it, as a motor
 * that brakes regeneratively does.
 *
 * When the voltage at the terminals falls below the cut-off, the protection opens the pack: from
 * then on it gives 0 V and is_cut_off(), until reset().
 */
class Battery
{
  public:
    ///
    /// @param parameters The constants of the pack
    /// @param state_of_charge Its charge as a fraction of the capacity, from 0 to 1
    ///
    explicit Battery(const BatteryParameters &parameters = BatteryParameters(),
                     real_t state_of_charge = 1.0);

    ///
    /// @brief Add to the current drawn from the pack during this step [A]. Negative charges it
    ///
    void draw(real_t current) noexcept { drawn_ += current; }

    ///
    /// @brief Advance the pack by dt [s] with the current drawn during it, which then starts
    /// again from zero
    ///
    void step(real_t dt);

    ///
    /// @return The voltage at the terminals with the current of the last step: what the loads see
    /// during the next one [V]. Zero once the protection has cut the pack off
    ///
    real_t voltage() const noexcept { return voltage_; }

    /// The current drawn during the last step [A]
    real_t current() const noexcept { return current_; }

    /// The open-circuit voltage at the present state of charge [V]
    real_t open_circuit_voltage() const { return parameters_.open_circuit_voltage(soc_); }

    /// The charge left, as a fraction of the capacity
    real_t state_of_charge() const noexcept { return soc_; }

    /// The charge drawn since the start, net of the charge put back [A h]
    real_t charge_drawn() const noexcept { return charge_drawn_; }

    /// The energy drawn since the start, net of the energy put back [W h]
    real_t energy_drawn() const noexcept { return energy_drawn_; }

    /// The voltage of the polarisation, v1 [V]
    real_t polarisation_voltage() const noexcept { return v1_; }

    /// Whether the protection has cut the pack off
    bool is_cut_off() const noexcept { return cut_off_; }

    ///
    /// @brief Start again from the state of charge, at rest, with the protection closed
    ///
    void reset(real_t state_of_charge);

    const BatteryParameters &parameters() const noexcept { return parameters_; }

  private:
    void update_voltage_();

    BatteryParameters parameters_;
    real_t soc_{1.0};
    real_t v1_{0.0};
    real_t drawn_{0.0};
    real_t current_{0.0};
    real_t voltage_{0.0};
    real_t charge_drawn_{0.0};
    real_t energy_drawn_{0.0};
    bool cut_off_{false};
};

} // namespace actuators
} // namespace bitsim

#endif // BITSIM_ACTUATORS_BATTERY_H
