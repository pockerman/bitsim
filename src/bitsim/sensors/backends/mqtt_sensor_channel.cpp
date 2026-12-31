#include "bitsim/bitsim_config.h"

#ifdef BITSIM_MQTT

#include "bitsim/sensors/backends/mqtt_sensor_channel.h"

#include <stdexcept>

namespace bitsim
{
namespace sensors::backends
{

void MQTT_SensorChannel::Config::read(const nlohmann::json &j)
{
    broker = j.value("broker", broker);
    robot = j.value("robot", robot);
    device = j.value("device", device);
    timeout = j.value("timeout", timeout);
}

std::string MQTT_SensorChannel::Config::topic() const
{
    return network::topic(robot, device, network::Stream::DATA);
}

MQTT_SensorChannel::MQTT_SensorChannel(network::MqttSubscriber &subscriber)
    : borrowed_subscriber_(&subscriber)
{
}

network::MqttSubscriber *MQTT_SensorChannel::subscriber()
{
    return borrowed_subscriber_ ? borrowed_subscriber_ : own_subscriber_.get();
}

std::string MQTT_SensorChannel::topic() const
{
    return borrowed_subscriber_ ? borrowed_subscriber_->topic() : config_.topic();
}

void MQTT_SensorChannel::connect()
{
    if (!borrowed_subscriber_ && !own_subscriber_)
    {
        own_subscriber_ =
            std::make_unique<network::MqttSubscriber>(config_.broker, config_.topic());
    }
    auto *sub = subscriber();
    if (!sub->is_connected())
    {
        sub->connect();
    }
}

bool MQTT_SensorChannel::is_connected() const
{
    const auto *sub = borrowed_subscriber_ ? borrowed_subscriber_ : own_subscriber_.get();
    return sub && sub->is_connected();
}

void MQTT_SensorChannel::accepted_(const network::MessageHeader &header)
{
    sequence_.accept(header.seq);
    last_received_ = Clock::now();
    std::atomic_ref<uint_t>(n_received_).fetch_add(1, std::memory_order_relaxed);
}

bool MQTT_SensorChannel::is_alive() const
{
    return last_received_ &&
           std::chrono::duration<real_t>(Clock::now() - *last_received_).count() < config_.timeout;
}

} // namespace sensors::backends
} // namespace bitsim

#endif
