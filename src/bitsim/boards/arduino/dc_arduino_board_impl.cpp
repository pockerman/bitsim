#include "bitsim/bitsim_config.h"

#ifdef BITSIM_MQTT

#include "bitsim/boards/arduino/dc_arduino_board_impl.h"
#include "bitsim/extern/nlohmann/json/json.hpp"

#include <algorithm>
#include <stdexcept>
#include <thread>

namespace bitsim
{
namespace boards::arduino
{
namespace
{
real_t seconds_between(DCArduinoBoardImpl::Clock::time_point from,
                       DCArduinoBoardImpl::Clock::time_point to)
{
    return std::chrono::duration<real_t>(to - from).count();
}
} // namespace

void DCArduinoBoardImpl::Config::read(const nlohmann::json &j)
{
    broker = j.value("broker", broker);
    robot = j.value("robot", robot);
    device = j.value("device", device);
    n_channels = j.value("n_channels", n_channels);
    command_period = j.value("command_period", command_period);
    timeout = j.value("timeout", timeout);
}

std::string DCArduinoBoardImpl::Config::command_topic() const
{
    return network::topic(robot, device, network::Stream::COMMAND);
}

std::string DCArduinoBoardImpl::Config::state_topic() const
{
    return network::topic(robot, device, network::Stream::STATE);
}

DCArduinoBoardImpl::DCArduinoBoardImpl(const Config &config)
    : config_(config), state_(config.broker, config.state_topic()),
      commands_(config.broker, config.command_topic()), targets_(config.n_channels, 0.0),
      states_(config.n_channels)
{
    if (config_.n_channels == 0)
    {
        throw std::logic_error("DCArduinoBoardImpl needs at least one channel");
    }
}

void DCArduinoBoardImpl::connect()
{
    state_.connect();
    commands_.connect();
}

void DCArduinoBoardImpl::set_target_speed(uint_t channel, real_t speed)
{
    targets_.at(channel) = speed;
}

void DCArduinoBoardImpl::update()
{
    while (const auto text = state_.poll(std::chrono::milliseconds(0)))
    {
        receive(*text);
    }

    const auto now = Clock::now();
    if (!last_sent_ || seconds_between(*last_sent_, now) >= config_.command_period)
    {
        send_command_(now);
    }
}

std::optional<MotorChannelState> DCArduinoBoardImpl::motor_state(uint_t channel) const
{
    return states_.at(channel);
}

bool DCArduinoBoardImpl::is_alive() const
{
    return last_received_ && seconds_between(*last_received_, Clock::now()) < config_.timeout;
}

bool DCArduinoBoardImpl::wait_for_board(std::chrono::milliseconds timeout)
{
    const auto start = Clock::now();
    while (Clock::now() - start < timeout)
    {
        update();
        if (last_received_)
        {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return false;
}

DCMotorsCommand DCArduinoBoardImpl::next_command() const
{
    DCMotorsCommand command;
    command.header.seq = seq_ + 1;
    command.header.t = seconds_between(start_, Clock::now());
    command.header.stamp = std::chrono::system_clock::now();
    command.speed = targets_;
    return command;
}

void DCArduinoBoardImpl::send_command_(Clock::time_point now)
{
    const auto command = next_command();
    seq_ = command.header.seq;
    sent_at_[seq_ % sent_at_.size()] = now;
    last_sent_ = now;
    commands_.publish(command.to_json());
    ++n_sent_;
}

bool DCArduinoBoardImpl::receive(const std::string &text)
{
    // Only a report on every channel
    const auto message = DCMotorsState::parse(text);
    if (!message || message->angle.size() != config_.n_channels)
    {
        ++n_rejected_;
        return false;
    }

    const auto now = Clock::now();
    for (std::size_t c = 0; c < config_.n_channels; ++c)
    {
        MotorChannelState state;
        state.angle = message->angle[c];
        state.speed = message->speed[c];
        if (message->current)
        {
            state.current = (*message->current)[c];
        }
        state.received_at = now;
        states_[c] = state;
    }
    last_received_ = now;
    ++n_received_;
    sequence_.accept(message->header.seq);

    // The time from sending a command to hearing that the board has it
    const auto ack = message->ack;
    if (ack > last_ack_ && ack <= seq_ && seq_ - ack < sent_at_.size())
    {
        last_ack_ = ack;
        round_trip_ = seconds_between(sent_at_[ack % sent_at_.size()], now);
        round_trip_sum_ += round_trip_;
        round_trip_max_ = std::max(round_trip_max_, round_trip_);
        ++n_round_trips_;
    }
    return true;
}

} // namespace boards::arduino
} // namespace bitsim

#endif
