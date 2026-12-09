#include "bitsim/actuators/servo.h"

#include <stdexcept>
#include <utility>

namespace bitsim
{
namespace actuators
{

std::shared_ptr<Servo> Servo::create_simulated(const backends::ServoParameters &parameters,
                                               const std::string &name)
{
    return std::make_shared<Servo>(std::make_shared<backends::SIM_ServoBackend>(parameters), name);
}

std::shared_ptr<Servo> Servo::create_simulated(const backends::ServoParameters &parameters,
                                               std::shared_ptr<Battery> battery,
                                               const std::string &name)
{
    auto backend = std::make_shared<backends::SIM_ServoBackend>(parameters);
    backend->connect(std::move(battery));
    return std::make_shared<Servo>(backend, name);
}

Servo::Servo(std::shared_ptr<backends::ServoBackendBase> backend, const std::string &name)
    : backend_(std::move(backend)), name_(name)
{
    if (!backend_)
    {
        throw std::logic_error("Servo: no backend");
    }
}

} // namespace actuators
} // namespace bitsim
