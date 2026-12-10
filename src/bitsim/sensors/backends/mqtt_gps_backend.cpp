#include "bitsim/bitsim_config.h"

#ifdef BITSIM_MQTT

#include "bitsim/sensors/backends/mqtt_gps_backend.h"

#include <stdexcept>

#ifdef BITSIM_LOG
#include "bitsim/utils/logger.h"
#endif

namespace bitsim
{
namespace sensors::backends
{

const std::string MQTT_GPSBackend::BACKEND_TYPE = "MQTT";

MQTT_GPSBackend::MQTT_GPSBackend() : GPSBackendBase(BACKEND_TYPE) {}

MQTT_GPSBackend::MQTT_GPSBackend(const MQTT_SensorChannel::Config &config)
    : GPSBackendBase(BACKEND_TYPE)
{
    channel_.set_config(config);
}

MQTT_GPSBackend::MQTT_GPSBackend(network::MqttSubscriber &subscriber)
    : GPSBackendBase(BACKEND_TYPE), channel_(subscriber)
{
}

void MQTT_GPSBackend::load(const nlohmann::json &j)
{
    if (j.contains("update_rate"))
    {
        const auto rate = j.at("update_rate").get<real_t>();
        if (rate <= 0.0)
        {
            throw std::logic_error("A GPS receiver needs a positive update_rate");
        }
        set_sampling_period(1.0 / rate);
    }

    auto config = channel_.config();
    config.read(j);
    channel_.set_config(config);
}

bool MQTT_GPSBackend::receive(const std::string &text)
{
    return channel_.deliver(text,
                            [this](const nlohmann::json &message) { return accept_(message); });
}

bool MQTT_GPSBackend::accept_(const nlohmann::json &json)
{
    const auto message = GPSMessage::parse(json);
    if (!message)
    {
#ifdef BITSIM_LOG
        BITSIM_LOG_WARN << "Ignoring an invalid GPS message: " << json.dump();
#endif
        return false;
    }
    last_message_ = *message;
    fix_ = message->to_fix();
    return true;
}

std::vector<real_t> MQTT_GPSBackend::read_values()
{
    channel_.read([this](const nlohmann::json &message) { return accept_(message); });
    return fix_.values();
}

} // namespace sensors::backends
} // namespace bitsim

#endif
