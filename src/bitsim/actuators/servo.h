#ifndef BITSIM_ACTUATORS_SERVO_H
#define BITSIM_ACTUATORS_SERVO_H

#include "bitsim/actuators/backends/servo_backend_base.h"
#include "bitsim/actuators/backends/sim_servo_backend.h"
#include "bitsim/actuators/battery.h"
#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"

#include <memory>
#include <string>

namespace bitsim
{
namespace actuators
{

/**
 * @class Servo
 * @ingroup bitsim_actuators
 * @brief A servo: the application commands the angle of the output shaft and reads back where it
 * is. The backend decides what the servo is; for now backends::SIM_ServoBackend, a model that
 * runs in the simulation only.
 *
 * Call step() once per simulation step.
 */
class Servo
{
  public:
    ///
    /// @brief A servo with a SIM_ServoBackend, on an ideal supply at its nominal voltage
    ///
    static std::shared_ptr<Servo>
    create_simulated(const backends::ServoParameters &parameters = backends::ServoParameters(),
                     const std::string &name = consts::INVALID_STR);

    ///
    /// @brief A servo with a SIM_ServoBackend on a battery: see backends::SIM_ServoBackend::connect
    ///
    static std::shared_ptr<Servo> create_simulated(const backends::ServoParameters &parameters,
                                                   std::shared_ptr<Battery> battery,
                                                   const std::string &name = consts::INVALID_STR);

    ///
    /// @brief Throws std::logic_error for no backend
    ///
    explicit Servo(std::shared_ptr<backends::ServoBackendBase> backend,
                   const std::string &name = consts::INVALID_STR);

    ///
    /// @brief Command the angle of the output shaft [rad]
    ///
    void set_angle(real_t angle) { backend_->set_target_angle(angle); }

    ///
    /// @brief Advance the servo by dt [s]
    ///
    void step(real_t dt) { backend_->step(dt); }

    /// The angle of the output shaft [rad]
    real_t angle() const { return backend_->angle(); }

    /// The speed of the output shaft [rad/s]
    real_t speed() const { return backend_->speed(); }

    bool is_ready() const { return backend_->is_ready(); }
    const std::string &name() const noexcept { return name_; }
    const std::string &backend_type_str() const noexcept { return backend_->backend_type_str(); }
    std::shared_ptr<backends::ServoBackendBase> backend_ptr() const noexcept { return backend_; }

  private:
    std::shared_ptr<backends::ServoBackendBase> backend_;
    std::string name_;
};

} // namespace actuators
} // namespace bitsim

#endif // BITSIM_ACTUATORS_SERVO_H
