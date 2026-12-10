#include "bitsim/bitsim_config.h"

#ifdef BITSIM_MQTT

#include "bitsim/actuators/backends/mqtt_servo_backend.h"

#include <algorithm>

namespace bitsim
{
namespace actuators::backends
{

namespace
{
real_t seconds_between(MQTT_ServoBackend::Clock::time_point from,
                       MQTT_ServoBackend::Clock::time_point to)
{
    return std::chrono::duration<real_t>(to - from).count();
}
} // namespace

const std::string MQTT_ServoBackend::BACKEND_TYPE = "MQTT";

void MQTT_ServoBackend::Config::read(const nlohmann::json &j)
{
    broker = j.value("broker", broker);
    robot = j.value("robot", robot);
    device = j.value("device", device);
    send_pulse = j.value("send_pulse", send_pulse);
    command_period = j.value("command_period", command_period);
    timeout = j.value("timeout", timeout);
    parameters.read(j);
}

std::string MQTT_ServoBackend::Config::command_topic() const
{
    return network::topic(robot, device, network::Stream::COMMAND);
}

std::string MQTT_ServoBackend::Config::state_topic() const
{
    return network::topic(robot, device, network::Stream::STATE);
}

MQTT_ServoBackend::MQTT_ServoBackend(const Config &config)
    : ServoBackendBase(BACKEND_TYPE), config_(config), state_(config.broker, config.state_topic()),
      commands_(config.broker, config.command_topic())
{
}

void MQTT_ServoBackend::connect()
{
    state_.connect();
    commands_.connect();
}

void MQTT_ServoBackend::set_target_angle(real_t angle)
{
    const auto &p = config_.parameters;
    target_ =
        std::clamp(angle, std::min(p.min_angle, p.max_angle), std::max(p.min_angle, p.max_angle));
}

void MQTT_ServoBackend::step(real_t)
{
    while (const auto text = state_.poll(std::chrono::milliseconds(0)))
    {
        receive(*text);
    }
    const auto now = Clock::now();
    if (!last_sent_ || seconds_between(*last_sent_, now) >= config_.command_period)
    {
        const auto command = next_command();
        seq_ = command.header.seq;
        commanded_ = target_;
        last_sent_ = now;
        commands_.publish(command.to_json());
        ++n_sent_;
    }
}

real_t MQTT_ServoBackend::angle() const
{
    if (reported_)
    {
        return *reported_;
    }
    return commanded_ ? *commanded_ : 0.0;
}

bool MQTT_ServoBackend::is_ready() const
{
    return last_received_ && seconds_between(*last_received_, Clock::now()) < config_.timeout;
}

boards::ServoCommand MQTT_ServoBackend::next_command() const
{
    boards::ServoCommand command;
    command.header.seq = seq_ + 1;
    command.header.t = seconds_between(start_, Clock::now());
    command.header.stamp = std::chrono::system_clock::now();
    if (config_.send_pulse)
    {
        command.pulse_us = config_.parameters.angle_to_pulse(target_);
    }
    else
    {
        command.angle = target_;
    }
    return command;
}

bool MQTT_ServoBackend::receive(const std::string &text)
{
    const auto state = boards::ServoState::parse(text);
    if (!state)
    {
        ++n_rejected_;
        return false;
    }
    if (state->angle)
    {
        // the speed from the board's clock, between two reports with an angle
        if (reported_ && reported_t_ && state->header.t > *reported_t_)
        {
            speed_ = (*state->angle - *reported_) / (state->header.t - *reported_t_);
        }
        reported_ = state->angle;
        reported_t_ = state->header.t;
    }
    current_ = state->current;
    if (state->ack > last_ack_ && state->ack <= seq_)
    {
        last_ack_ = state->ack;
    }
    sequence_.accept(state->header.seq);
    last_received_ = Clock::now();
    ++n_received_;
    return true;
}

} // namespace actuators::backends
} // namespace bitsim

#endif
