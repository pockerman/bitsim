#ifndef BITSIM_SENSORS_BACKENDS_MQTT_GPS_BACKEND_H
#define BITSIM_SENSORS_BACKENDS_MQTT_GPS_BACKEND_H

#include "bitsim/bitsim_config.h"

#ifdef BITSIM_MQTT

#include "bitsim/network/mqtt_subscriber.h"
#include "bitsim/sensors/backends/gps_backend_base.h"
#include "bitsim/sensors/backends/mqtt_sensor_channel.h"
#include "bitsim/sensors/messages/gps.h"

#include <string>
#include <vector>

namespace bitsim
{
namespace sensors::backends
{

/**
 * @class MQTT_GPSBackend
 * @ingroup bitsim_sensors_backends
 * @brief A real GPS receiver on a board that publishes its fixes over MQTT, as a
 * GPSMessage, on `<robot>/<device>/data` (\ref bitsim_mqtt):
 *
 * @code
 * {"seq": 812, "t": 81.2, "fix": 1, "lat": 51.477912, "lon": -0.001473, "alt": 46.2}
 * @endcode
 *
 * read_values() never waits for the board. It takes every message that has arrived and reports the
 * latest. Until the first fix arrives, and after a message with `"fix": 0`, it reports no fix, so
 * check is_alive() before trusting a reading: a board that has gone quiet keeps reporting its last
 * one.
 */
class MQTT_GPSBackend final : public GPSBackendBase
{
  public:
    static const std::string BACKEND_TYPE;

    ///
    /// @brief A backend that subscribes on its own, see connect(). Give it a robot and a device
    /// with set_channel_config() or load()
    ///
    MQTT_GPSBackend();
    explicit MQTT_GPSBackend(const MQTT_SensorChannel::Config &config);

    ///
    /// @brief A backend that reads a subscriber the application connected. The subscriber must
    /// outlive the backend
    ///
    explicit MQTT_GPSBackend(network::MqttSubscriber &subscriber);

    ///
    /// @brief Read the settings, see GPSBackendBase::load(). Also reads `broker`, `robot`, `device`
    /// and `timeout` [s], all optional; see MQTT_SensorChannel::Config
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
    /// @return The latest fix, as GPSFix::values() gives it
    /// @throws std::logic_error If the backend is not connected
    ///
    std::vector<real_t> read_values() override;

    ///
    /// @brief The latest fix; its time is the `t` of the message, when the receiver measured it
    ///
    const GPSFix &fix() const override { return fix_; }

    ///
    /// @brief Take one message, as read_values() does for each message that arrives. Use it to
    /// feed the backend without a broker
    /// @return True if it was a valid GPSMessage
    ///
    bool receive(const std::string &text);

    std::optional<uint_t> reading_count() const override { return channel_.n_received(); }

    bool is_ready() override
    {
        return channel_.is_ready([this] { read_values(); });
    }

    bool is_alive() const { return channel_.is_alive(); }

    const MQTT_SensorChannel &channel() const noexcept { return channel_; }

    const GPSMessage &last_value_read() const noexcept { return last_message_; }

  private:
    bool accept_(const nlohmann::json &message);

    MQTT_SensorChannel channel_;
    GPSMessage last_message_;
    GPSFix fix_;
};

} // namespace sensors::backends
} // namespace bitsim

#endif

#endif // BITSIM_SENSORS_BACKENDS_MQTT_GPS_BACKEND_H
