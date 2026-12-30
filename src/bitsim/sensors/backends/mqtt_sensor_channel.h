#ifndef BITSIM_SENSORS_BACKENDS_MQTT_SENSOR_CHANNEL_H
#define BITSIM_SENSORS_BACKENDS_MQTT_SENSOR_CHANNEL_H

#include "bitsim/bitsim_config.h"

#ifdef BITSIM_MQTT

#include "bitsim/bitsim_types.h"
#include "bitsim/extern/nlohmann/json/json.hpp"
#include "bitsim/network/messages.h"
#include "bitsim/network/mqtt_subscriber.h"

#include <atomic>
#include <chrono>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

namespace bitsim
{
namespace sensors::backends
{

/**
 * @class MQTT_SensorChannel
 * @ingroup bitsim_sensors_backends
 * @brief The topic a sensor on a board publishes its readings to, `<robot>/<device>/data`
 * (\ref bitsim_mqtt).
 *
 * The channel either uses a subscriber the application connected, or makes and connects its own
 * from config() when connect() is called. Reading the channel never waits: it hands over every
 * message that has arrived since the last read, so a simulation that reads it every step keeps up
 * with a board that publishes often, and sees the latest reading.
 *
 * Every message is checked once, here, for every sensor: one that is not a JSON object with the
 * header of the convention is rejected before the backend sees it. The `seq` of the ones the
 * backend accepts shows the messages lost and the board starting again.
 */
class MQTT_SensorChannel
{
  public:
    using Clock = std::chrono::steady_clock;

    struct Config
    {
        std::string broker{"tcp://localhost:1883"};
        std::string robot;  ///< the robot's name in the topics
        std::string device; ///< the sensor's name in the topics, its name in the robot file

        ///
        /// @brief No reading for this long means the board is gone [s]
        ///
        real_t timeout{0.5};

        ///
        /// @brief Read the keys broker, robot, device and timeout, all optional
        ///
        void read(const nlohmann::json &j);

        ///
        /// @brief `<robot>/<device>/data`. Throws std::invalid_argument if the robot or the device
        /// is not set, or cannot be in a topic
        ///
        std::string topic() const;
    };

    ///
    /// @brief A channel that makes its own subscriber when connect() is called
    ///
    MQTT_SensorChannel() = default;

    ///
    /// @brief A channel that reads the given subscriber. It must outlive the channel
    ///
    explicit MQTT_SensorChannel(network::MqttSubscriber &subscriber);

    const Config &config() const noexcept { return config_; }
    void set_config(const Config &config) { config_ = config; }

    ///
    /// @brief The topic read: the subscriber's, or the config's
    ///
    std::string topic() const;

    ///
    /// @brief Connect to the broker, unless the subscriber already is
    /// @throws std::invalid_argument If the config has no robot or device for the topic
    ///
    void connect();

    bool is_connected() const;

    ///
    /// @brief Before the driver starts, poll its queue for the first valid reading.
    /// Once one has arrived, leave all further reads to the driver.
    ///
    template <typename Poll> bool is_ready(Poll poll)
    {
        if (n_received() == 0 && is_connected())
        {
            poll();
        }
        return n_received() != 0;
    }

    ///
    /// @brief Pass every message that has arrived to receive, oldest first, without waiting; see
    /// deliver()
    /// @throws std::logic_error If the channel is not connected
    ///
    template <typename Receive> void read(Receive &&receive);

    ///
    /// @brief Check the text of a message, and pass it to receive, a function of the message as a
    /// JSON object that returns true if it used it. A message that is not a JSON object with a
    /// header, or that receive does not use, is counted as rejected
    /// @return Whether receive used the message
    ///
    template <typename Receive> bool deliver(const std::string &text, Receive &&receive);

    ///
    /// @return True if a reading arrived within the timeout
    ///
    bool is_alive() const;

    uint_t n_received() const noexcept
    {
        return std::atomic_ref<uint_t>(n_received_).load(std::memory_order_relaxed);
    }
    uint_t n_rejected() const noexcept { return n_rejected_; }

    /// The messages lost and the restarts of the board, from the seq of those received
    const network::SequenceTracker &sequence() const noexcept { return sequence_; }

  private:
    network::MqttSubscriber *subscriber();
    void accepted_(const network::MessageHeader &header);

    Config config_;
    std::unique_ptr<network::MqttSubscriber> own_subscriber_;
    network::MqttSubscriber *borrowed_subscriber_{nullptr};
    std::optional<Clock::time_point> last_received_;
    // Readiness can be checked while the driver counts messages. Keep the channel movable.
    alignas(std::atomic_ref<uint_t>::required_alignment) mutable uint_t n_received_{0};
    uint_t n_rejected_{0};
    network::SequenceTracker sequence_;
};

template <typename Receive>
bool MQTT_SensorChannel::deliver(const std::string &text, Receive &&receive)
{
    const auto message = network::parse_message(text);
    const auto header = message ? network::MessageHeader::read(*message) : std::nullopt;
    if (!header || !receive(*message))
    {
        ++n_rejected_;
        return false;
    }
    accepted_(*header);
    return true;
}

template <typename Receive> void MQTT_SensorChannel::read(Receive &&receive)
{
    auto *sub = subscriber();
    if (!sub || !sub->is_connected())
    {
        throw std::logic_error("The MQTT sensor channel is not connected: call connect()");
    }
    while (const auto text = sub->poll(std::chrono::milliseconds(0)))
    {
        deliver(*text, receive);
    }
}

} // namespace sensors::backends
} // namespace bitsim

#endif

#endif // BITSIM_SENSORS_BACKENDS_MQTT_SENSOR_CHANNEL_H
