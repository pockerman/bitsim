#ifndef BITSIM_ACTUATORS_H_BRIDGE_H
#define BITSIM_ACTUATORS_H_BRIDGE_H

#include "bitsim/bitsim_types.h"
#include "bitsim/extern/nlohmann/json/json.hpp"

#include <limits>

namespace bitsim
{
namespace actuators
{

///
/// @ingroup bitsim_actuators
/// @brief The constants of an H-bridge motor driver. The defaults are those of a MOSFET driver
/// such as the TB6612FNG
///
struct HBridgeParameters
{
    /// The resistance of the two switches the current flows through, together [Ohm]
    real_t on_resistance{0.5};

    /// A drop across the switches whatever the current, as of the bipolar transistors of an
    /// L298N [V]
    real_t voltage_drop{0.0};

    /// The driver stops driving while the motor current is above this [A]
    real_t current_limit{std::numeric_limits<real_t>::infinity()};

    /// The TB6612FNG: MOSFETs of about 0.25 Ohm each, 3.2 A at most for a moment
    static HBridgeParameters tb6612();

    /// The L298N: bipolar transistors that drop about 2 V together, 2 A a channel
    static HBridgeParameters l298n();

    ///
    /// @brief Read the parameters that are in the JSON object. The others keep their values
    ///
    void read(const nlohmann::json &j);
};

/**
 * @class HBridge
 * @ingroup bitsim_actuators
 * @brief An H-bridge motor driver: it switches the supply across a motor, one way or the other,
 * with a pulse width modulated duty cycle d in [-1, 1].
 *
 * Averaged over a period of the modulation, the motor sees
 * \f$ V = d\,V_s - R_{on} I - V_{drop} \f$, with \f$V_s\f$ the supply voltage and I the motor
 * current, and the drop opposing the drive. The supply gives \f$ d\,I \f$: the switches carry the
 * motor current for the fraction d of the time. It is negative when the motor drives the current
 * back against the supply, braking regeneratively. While the motor current is above the limit, the
 * driver stops driving, and the motor sees no voltage.
 */
class HBridge
{
  public:
    explicit HBridge(const HBridgeParameters &parameters = HBridgeParameters());

    ///
    /// @brief The voltage across the motor [V], for the duty cycle d, clamped to [-1, 1], the
    /// supply voltage [V] and the motor current [A]
    ///
    real_t output_voltage(real_t duty, real_t supply_voltage, real_t current) const;

    ///
    /// @brief The current drawn from the supply [A], for the duty cycle and the motor current
    ///
    real_t supply_current(real_t duty, real_t current) const;

    /// Whether the motor current is above the limit, so the driver does not drive
    bool is_limiting(real_t current) const noexcept;

    const HBridgeParameters &parameters() const noexcept { return parameters_; }

  private:
    HBridgeParameters parameters_;
};

} // namespace actuators
} // namespace bitsim

#endif // BITSIM_ACTUATORS_H_BRIDGE_H
