#ifndef BITSIM_ACTUATORS_BACKENDS_SIM_SERVO_BACKEND_H
#define BITSIM_ACTUATORS_BACKENDS_SIM_SERVO_BACKEND_H

#include "bitsim/actuators/backends/servo_backend_base.h"
#include "bitsim/actuators/battery.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/extern/nlohmann/json/json.hpp"

#include <memory>
#include <string>

namespace bitsim
{
namespace actuators::backends
{

///
/// @ingroup bitsim_actuators
/// @brief The constants of a hobby servo. The defaults are those of a standard size servo with
/// metal gears, such as an MG996R, at 6 V
///
struct ServoParameters
{
    // The command: a pulse of min_pulse to max_pulse turns the shaft from min_angle to max_angle
    real_t min_angle{-1.0471975511965976}; ///< [rad], -60 degrees
    real_t max_angle{1.0471975511965976};  ///< [rad], 60 degrees
    real_t min_pulse{1000.0};              ///< [us]
    real_t max_pulse{2000.0};              ///< [us]
    real_t pulse_resolution{1.0};          ///< the step the pulse width is set in [us]
    real_t deadband{4.0};                  ///< the motor is off while the error is within [us]

    // The motor and its controller, at the nominal voltage
    real_t nominal_voltage{6.0};  ///< [V]
    real_t max_speed{7.48};       ///< with no load: 60 degrees in 0.14 s [rad/s]
    real_t stall_torque{1.0};     ///< [N m]
    real_t friction_torque{0.03}; ///< of the gears, which also holds the shaft when idle [N m]
    real_t gain{200.0};           ///< the speed per angle of error, up to max_speed [1/s]

    // The current it draws, at the nominal voltage
    real_t idle_current{0.01}; ///< [A]
    real_t stall_current{2.5}; ///< [A]

    ///
    /// @brief A standard servo, such as an MG996R: 1 N m and 0.14 s per 60 degrees at 6 V
    ///
    static ServoParameters standard();

    ///
    /// @brief A micro servo, such as an SG90: 0.18 N m and 0.1 s per 60 degrees at 4.8 V
    ///
    static ServoParameters micro();

    ///
    /// @brief Read the parameters that are in the JSON object. The others keep their values
    ///
    void read(const nlohmann::json &j);

    /// The angle a pulse of the width commands [rad], clamped to the range
    real_t pulse_to_angle(real_t pulse) const;

    /// The pulse that commands the angle [us], clamped to the range, in steps of the resolution
    real_t angle_to_pulse(real_t angle) const;

    /// The angle the deadband spans either way [rad]
    real_t deadband_angle() const;
};

/**
 * @class SIM_ServoBackend
 * @ingroup bitsim_actuators
 * @brief A model of a hobby servo: a small DC motor behind a gearbox, run by a controller that
 * turns the output shaft to the angle a pulse width commands.
 *
 * The controller drives the motor with \f$ u = g\,e/\omega_{max} \f$, clamped to [-1, 1], for an
 * angle error e, and turns it off while e is within the deadband. The motor, a DC motor at the
 * output, gives \f$ T = T_{stall} (u - \omega/\omega_{max}) \f$, and the shaft turns at the speed
 * at which that torque balances the load on it and the friction of the gears; the shaft has
 * little inertia next to the gearbox, so it is taken to have none. So with no load the shaft
 * moves at up to max_speed, under a load more slowly, and a load larger than the stall torque
 * drives it back. The shaft stops at the ends of its range.
 *
 * The motor draws \f$ I_{idle} + I_{stall} |u - \omega/\omega_{max}| \f$: more the harder it
 * pushes, holding against a load as well as moving it. connect() puts it on a Battery: its speed,
 * torque and current then scale with the battery's voltage over the nominal, and the current is
 * drawn from the battery. Step the battery after the servos and motors that draw from it.
 */
class SIM_ServoBackend final : public ServoBackendBase
{
  public:
    static const std::string BACKEND_TYPE;

    explicit SIM_ServoBackend(const ServoParameters &parameters = ServoParameters());

    void set_target_angle(real_t angle) override;
    void step(real_t dt) override;
    real_t angle() const override { return angle_; }
    real_t speed() const override { return speed_; }

    /// The angle the servo is commanded to, after the pulse width quantised it [rad]
    real_t target_angle() const noexcept { return target_; }

    ///
    /// @brief The torque the load applies to the shaft [N m], in the direction of positive angle.
    /// The aligning torque of a steered wheel, for example, is -k angle
    ///
    void set_load_torque(real_t torque) noexcept { load_torque_ = torque; }
    real_t load_torque() const noexcept { return load_torque_; }

    /// The torque the motor gives the shaft [N m]
    real_t torque() const noexcept { return torque_; }

    /// The current the servo draws [A]
    real_t current() const noexcept { return current_; }

    ///
    /// @brief Draw the servo's current from the battery, at its voltage, in place of the ideal
    /// supply at the nominal voltage. Throws std::invalid_argument for no battery
    ///
    void connect(std::shared_ptr<Battery> battery);
    const std::shared_ptr<Battery> &battery() const noexcept { return battery_; }

    const ServoParameters &parameters() const noexcept { return parameters_; }

    ///
    /// @brief Put the shaft at the angle, at rest, and command it there
    ///
    void reset(real_t angle);

  private:
    ServoParameters parameters_;
    real_t target_{0.0};
    real_t angle_{0.0};
    real_t speed_{0.0};
    real_t load_torque_{0.0};
    real_t torque_{0.0};
    real_t current_{0.0};
    std::shared_ptr<Battery> battery_;
};

} // namespace actuators::backends
} // namespace bitsim

#endif // BITSIM_ACTUATORS_BACKENDS_SIM_SERVO_BACKEND_H
