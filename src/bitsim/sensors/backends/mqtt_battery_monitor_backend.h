#ifndef BITSIM_SENSORS_BACKENDS_MQTT_BATTERY_MONITOR_BACKEND_H
#define BITSIM_SENSORS_BACKENDS_MQTT_BATTERY_MONITOR_BACKEND_H

#include "bitsim/bitsim_config.h"

#ifdef BITSIM_MQTT

#include "bitsim/network/mqtt_subscriber.h"
#include "bitsim/sensors/backends/battery_monitor_backend_base.h"
#include "bitsim/sensors/backends/mqtt_sensor_channel.h"
#include "bitsim/sensors/messages/battery.h"

#include <string>
#include <vector>

namespace bitsim
{
namespace sensors::backends
{

/**
 * @class MQTT_BatteryMonitorBackend
 * @ingroup bitsim_sensors_backends
 * @brief A real battery monitor on a board that publishes its readings over MQTT, as a
 * BatteryMessage, on `<robot>/<device>/data` (\ref bitsim_mqtt):
 *
 * @code
 * {"seq": 812, "t": 81.234, "voltage": 11.62, "current": 0.84, "soc": 0.71}
 * @endcode
 *
 * read_values() never waits for the board. It takes every message that has arrived and reports the
 * latest. Until the first reading arrives it reports zeros, with the state of charge NaN, so check
 * is_alive() before trusting a reading: a board that has gone quiet keeps reporting its last one.
 */
class MQTT_BatteryMonitorBackend final : public BatteryMonitorBackendBase
{
  public:
    static const std::string BACKEND_TYPE;

    ///
    /// @brief A backend that subscribes on its own, see connect(). Give it a robot and a device
    /// with set_channel_config() or load()
    ///
    MQTT_BatteryMonitorBackend();
    explicit MQTT_BatteryMonitorBackend(const MQTT_SensorChannel::Config &config);

    ///
    /// @brief A backend that reads a subscriber the application connected. The subscriber must
    /// outlive the backend
    ///
    explicit MQTT_BatteryMonitorBackend(network::MqttSubscriber &subscriber);

    ///
    /// @brief Read the settings, see BatteryMonitorBackendBase::load(). Also reads `broker`,
    /// `robot`, `device` and `timeout` [s], all optional; see MQTT_SensorChannel::Config
    ///
    void load(const nlohmann::json &j) override;

    void set_channel_config(const MQTT_SensorChannel::Config &config)
    {
        channel_.set_config(config);
    }

    ///
    /// @brief Connect to the broker, unless the subscriber already is
    ///
    void connect() { channel_.connect(); }

    ///
    /// @brief Take the readings that have arrived
    /// @return The latest voltage [V], current [A], state of charge, NaN if the board does not
    /// send it, and 1 if the battery is cut off, else 0
    /// @throws std::logic_error If the backend is not connected
    ///
    std::vector<real_t> read_values() override;

    ///
    /// @brief Take one message, as read_values() does for each message that arrives. Use it to
    /// feed the backend without a broker
    /// @return True if it was a valid BatteryMessage
    ///
    bool receive(const std::string &text);

    std::optional<uint_t> reading_count() const override { return channel_.n_received(); }

    bool is_ready() override
    {
        return channel_.is_ready([this] { read_values(); });
    }

    bool is_alive() const { return channel_.is_alive(); }

    const MQTT_SensorChannel &channel() const noexcept { return channel_; }

    const BatteryMessage &last_value_read() const noexcept { return last_message_; }

  private:
    bool accept_(const nlohmann::json &message);

    MQTT_SensorChannel channel_;
    BatteryMessage last_message_;
};

} // namespace sensors::backends
} // namespace bitsim

#endif

#endif // BITSIM_SENSORS_BACKENDS_MQTT_BATTERY_MONITOR_BACKEND_H
