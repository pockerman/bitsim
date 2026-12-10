#include "bitsim/bitsim_config.h"

#ifdef BITSIM_MQTT

#include "bitsim/sensors/backends/mqtt_battery_monitor_backend.h"

#include <limits>

#ifdef BITSIM_LOG
#include "bitsim/utils/logger.h"
#endif

namespace bitsim
{
namespace sensors::backends
{

const std::string MQTT_BatteryMonitorBackend::BACKEND_TYPE = "MQTT";

MQTT_BatteryMonitorBackend::MQTT_BatteryMonitorBackend() : BatteryMonitorBackendBase(BACKEND_TYPE)
{
}

MQTT_BatteryMonitorBackend::MQTT_BatteryMonitorBackend(const MQTT_SensorChannel::Config &config)
    : BatteryMonitorBackendBase(BACKEND_TYPE)
{
    channel_.set_config(config);
}

MQTT_BatteryMonitorBackend::MQTT_BatteryMonitorBackend(network::MqttSubscriber &subscriber)
    : BatteryMonitorBackendBase(BACKEND_TYPE), channel_(subscriber)
{
}

void MQTT_BatteryMonitorBackend::load(const nlohmann::json &j)
{
    BatteryMonitorBackendBase::load(j);

    auto config = channel_.config();
    config.read(j);
    channel_.set_config(config);
}

bool MQTT_BatteryMonitorBackend::receive(const std::string &text)
{
    return channel_.deliver(text,
                            [this](const nlohmann::json &message) { return accept_(message); });
}

bool MQTT_BatteryMonitorBackend::accept_(const nlohmann::json &json)
{
    const auto message = BatteryMessage::parse(json);
    if (!message)
    {
#ifdef BITSIM_LOG
        BITSIM_LOG_WARN << "Ignoring an invalid battery message: " << json.dump();
#endif
        return false;
    }
    last_message_ = *message;
    return true;
}

std::vector<real_t> MQTT_BatteryMonitorBackend::read_values()
{
    channel_.read([this](const nlohmann::json &message) { return accept_(message); });
    if (channel_.n_received() == 0)
    {
        return {0.0, 0.0, std::numeric_limits<real_t>::quiet_NaN(), 0.0};
    }
    const auto &m = last_message_;
    return {m.voltage, m.current,
            m.state_of_charge ? *m.state_of_charge : std::numeric_limits<real_t>::quiet_NaN(),
            m.cut_off ? 1.0 : 0.0};
}

} // namespace sensors::backends
} // namespace bitsim

#endif
