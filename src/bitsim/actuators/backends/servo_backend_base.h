#ifndef BITSIM_ACTUATORS_BACKENDS_SERVO_BACKEND_BASE_H
#define BITSIM_ACTUATORS_BACKENDS_SERVO_BACKEND_BASE_H

#include "bitsim/bitsim_types.h"

#include <string>

namespace bitsim
{
namespace actuators::backends
{

/**
 * @class ServoBackendBase
 * @ingroup bitsim_actuators
 * @brief Base class for the implementations of a servo: a backend takes the angle the servo is
 * commanded to and moves its output shaft there, as a model of a servo, or a real servo on a
 * board would.
 */
class ServoBackendBase
{
  public:
    virtual ~ServoBackendBase() = default;

    ///
    /// @brief Command the angle of the output shaft [rad]
    ///
    virtual void set_target_angle(real_t angle) = 0;

    ///
    /// @brief Advance the backend by dt [s]
    ///
    virtual void step(real_t dt) = 0;

    ///
    /// @return The angle of the output shaft [rad]
    ///
    virtual real_t angle() const = 0;

    ///
    /// @return The speed of the output shaft [rad/s]
    ///
    virtual real_t speed() const = 0;

    ///
    /// @return False while the backend cannot be used, for example before a board has reported
    ///
    virtual bool is_ready() const { return true; }

    const std::string &backend_type_str() const noexcept { return backend_type_; }

  protected:
    explicit ServoBackendBase(const std::string &backend_type) : backend_type_(backend_type) {}

  private:
    const std::string backend_type_;
};

} // namespace actuators::backends
} // namespace bitsim

#endif // BITSIM_ACTUATORS_BACKENDS_SERVO_BACKEND_BASE_H
