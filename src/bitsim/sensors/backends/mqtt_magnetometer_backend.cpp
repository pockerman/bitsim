#include "bitsim/bitsim_config.h"

#ifdef BITSIM_MQTT

#include "bitsim/sensors/backends/mqtt_magnetometer_backend.h"

#ifdef BITSIM_LOG
#include "bitsim/utils/logger.h"
#endif

namespace bitsim
{
namespace sensors::backends
{

const std::string MQTT_MagnetometerBackend::BACKEND_TYPE = "MQTT";

MQTT_MagnetometerBackend::MQTT_MagnetometerBackend() : MagnetometerBackendBase(BACKEND_TYPE) {}

MQTT_MagnetometerBackend::MQTT_MagnetometerBackend(const MQTT_SensorChannel::Config &config)
    : MagnetometerBackendBase(BACKEND_TYPE)
{
    channel_.set_config(config);
}

MQTT_MagnetometerBackend::MQTT_MagnetometerBackend(network::MqttSubscriber &subscriber)
    : MagnetometerBackendBase(BACKEND_TYPE), channel_(subscriber)
{
}

void MQTT_MagnetometerBackend::load(const nlohmann::json &j)
{
    MagnetometerBackendBase::load(j);

    auto config = channel_.config();
    config.read(j);
    channel_.set_config(config);
}

bool MQTT_MagnetometerBackend::receive(const std::string &text)
{
    return channel_.deliver(text,
                            [this](const nlohmann::json &message) { return accept_(message); });
}

bool MQTT_MagnetometerBackend::accept_(const nlohmann::json &json)
{
    const auto message = MagnetometerMessage::parse(json);
    if (!message)
    {
#ifdef BITSIM_LOG
        BITSIM_LOG_WARN << "Ignoring an invalid magnetometer message: " << json.dump();
#endif
        return false;
    }
    last_message_ = *message;
    return true;
}

std::vector<real_t> MQTT_MagnetometerBackend::read_values()
{
    channel_.read([this](const nlohmann::json &message) { return accept_(message); });
    const auto &f = last_message_.field;
    return {f[0], f[1], f[2]};
}

} // namespace sensors::backends
} // namespace bitsim

#endif
