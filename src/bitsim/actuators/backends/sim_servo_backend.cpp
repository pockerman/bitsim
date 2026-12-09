#include "bitsim/actuators/backends/sim_servo_backend.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace bitsim
{
namespace actuators::backends
{

namespace
{
// The controller of a servo runs at a few hundred Hz to a few kHz; the model takes steps no
// longer than this
const real_t MODEL_STEP = 5.0e-4;

void read_if_present(const nlohmann::json &j, const std::string &key, real_t &value)
{
    if (j.contains(key))
    {
        value = j.at(key).get<real_t>();
    }
}

real_t sign(real_t x) { return x > 0.0 ? 1.0 : (x < 0.0 ? -1.0 : 0.0); }
} // namespace

const std::string SIM_ServoBackend::BACKEND_TYPE = "SIMULATION";

ServoParameters ServoParameters::standard() { return ServoParameters(); }

ServoParameters ServoParameters::micro()
{
    ServoParameters p;
    p.min_angle = -0.7853981633974483; // -45 degrees
    p.max_angle = 0.7853981633974483;
    p.nominal_voltage = 4.8;
    p.max_speed = 10.47; // 60 degrees in 0.1 s
    p.stall_torque = 0.18;
    p.friction_torque = 0.005;
    p.idle_current = 0.005;
    p.stall_current = 0.65;
    return p;
}

void ServoParameters::read(const nlohmann::json &j)
{
    read_if_present(j, "min_angle", min_angle);
    read_if_present(j, "max_angle", max_angle);
    read_if_present(j, "min_pulse", min_pulse);
    read_if_present(j, "max_pulse", max_pulse);
    read_if_present(j, "pulse_resolution", pulse_resolution);
    read_if_present(j, "deadband", deadband);
    read_if_present(j, "nominal_voltage", nominal_voltage);
    read_if_present(j, "max_speed", max_speed);
    read_if_present(j, "stall_torque", stall_torque);
    read_if_present(j, "friction_torque", friction_torque);
    read_if_present(j, "gain", gain);
    read_if_present(j, "idle_current", idle_current);
    read_if_present(j, "stall_current", stall_current);
}

real_t ServoParameters::pulse_to_angle(real_t pulse) const
{
    const real_t p = std::clamp(pulse, min_pulse, max_pulse);
    return min_angle + (p - min_pulse) / (max_pulse - min_pulse) * (max_angle - min_angle);
}

real_t ServoParameters::angle_to_pulse(real_t angle) const
{
    const real_t a = std::clamp(angle, min_angle, max_angle);
    const real_t p =
        min_pulse + (a - min_angle) / (max_angle - min_angle) * (max_pulse - min_pulse);
    return std::clamp(std::round(p / pulse_resolution) * pulse_resolution, min_pulse, max_pulse);
}

real_t ServoParameters::deadband_angle() const
{
    return deadband * (max_angle - min_angle) / (max_pulse - min_pulse);
}

SIM_ServoBackend::SIM_ServoBackend(const ServoParameters &parameters)
    : ServoBackendBase(BACKEND_TYPE), parameters_(parameters)
{
    const auto &p = parameters_;
    if (!(p.max_angle > p.min_angle) || !(p.max_pulse > p.min_pulse) ||
        !(p.pulse_resolution > 0.0) || p.deadband < 0.0 || !(p.nominal_voltage > 0.0) ||
        !(p.max_speed > 0.0) || !(p.stall_torque > 0.0) || p.friction_torque < 0.0 ||
        !(p.gain > 0.0) || p.idle_current < 0.0 || p.stall_current < 0.0)
    {
        throw std::invalid_argument("SIM_ServoBackend: the range, the pulses, the speed, the "
                                    "torque and the gain must be positive");
    }
    reset(0.5 * (p.min_angle + p.max_angle));
}

void SIM_ServoBackend::reset(real_t angle)
{
    const auto &p = parameters_;
    angle_ = std::clamp(angle, p.min_angle, p.max_angle);
    speed_ = 0.0;
    torque_ = 0.0;
    current_ = 0.0;
    set_target_angle(angle_);
}

void SIM_ServoBackend::set_target_angle(real_t angle)
{
    // what the servo gets is a pulse width, in steps of the resolution
    target_ = parameters_.pulse_to_angle(parameters_.angle_to_pulse(angle));
}

void SIM_ServoBackend::connect(std::shared_ptr<Battery> battery)
{
    if (!battery)
    {
        throw std::invalid_argument("SIM_ServoBackend::connect: no battery");
    }
    battery_ = std::move(battery);
}

void SIM_ServoBackend::step(real_t dt)
{
    if (!(dt >= 0.0))
    {
        throw std::invalid_argument("SIM_ServoBackend::step: dt must not be negative");
    }
    const auto &p = parameters_;
    // on a battery the motor is as fast and as strong as the battery's voltage lets it be
    const real_t scale = battery_ ? std::max(battery_->voltage(), 0.0) / p.nominal_voltage : 1.0;
    const real_t stall = p.stall_torque * scale;
    const real_t top = p.max_speed * scale;
    const real_t deadband = p.deadband_angle();

    const int n = std::max(1, static_cast<int>(std::ceil(dt / MODEL_STEP)));
    const real_t h = dt / n;
    real_t charge = 0.0;
    for (int k = 0; k < n; ++k)
    {
        const real_t error = target_ - angle_;
        // the drive, as a duty cycle: off within the deadband, where the motor brakes
        const real_t u =
            std::abs(error) <= deadband ? 0.0 : std::clamp(p.gain * error / p.max_speed, -1.0, 1.0);

        real_t speed = 0.0;
        if (stall > 0.0)
        {
            // the speed at which the motor's torque balances the load, then the friction of the
            // gears, which holds the shaft until the rest overcomes it
            const real_t free = top * (u + load_torque_ / stall);
            const real_t held = top * p.friction_torque / stall;
            speed = std::abs(free) <= held ? 0.0 : free - sign(free) * held;
        }
        // with no supply the gears hold the shaft where it is

        real_t next = angle_ + h * speed;
        if (next <= p.min_angle || next >= p.max_angle)
        {
            next = std::clamp(next, p.min_angle, p.max_angle);
            speed = 0.0; // at an end stop
        }
        angle_ = next;
        speed_ = speed;

        const real_t effort = stall > 0.0 ? u - speed / top : 0.0;
        torque_ = stall * effort;
        current_ = scale > 0.0 ? p.idle_current + p.stall_current * scale * std::abs(effort) : 0.0;
        charge += h * current_;
    }
    if (battery_)
    {
        battery_->draw(dt > 0.0 ? charge / dt : 0.0);
    }
}

} // namespace actuators::backends
} // namespace bitsim
