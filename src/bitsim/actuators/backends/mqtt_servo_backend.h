#ifndef BITSIM_ACTUATORS_BACKENDS_MQTT_SERVO_BACKEND_H
#define BITSIM_ACTUATORS_BACKENDS_MQTT_SERVO_BACKEND_H

#include "bitsim/bitsim_config.h"

#ifdef BITSIM_MQTT

#include "bitsim/actuators/backends/servo_backend_base.h"
#include "bitsim/actuators/backends/sim_servo_backend.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/boards/servo_messages.h"
#include "bitsim/extern/nlohmann/json/json.hpp"
#include "bitsim/network/messages.h"
#include "bitsim/network/mqtt_publisher.h"
#include "bitsim/network/mqtt_subscriber.h"

#include <chrono>
#include <optional>
#include <string>

namespace bitsim
{
namespace actuators::backends
{

/**
 * @class MQTT_ServoBackend
 * @ingroup bitsim_actuators
 * @brief A real servo on a board, which takes its commands and reports over MQTT, in the messages
 * of the \ref bitsim_mqtt "MQTT convention":
 *
 * @code
 * <robot>/<device>/command: {"seq": 12, "t": 81.234, "angle": 0.35}, or "pulse_us": 1667
 * <robot>/<device>/state:   {"seq": 4095, "t": 81.240, "ack": 12}, with "angle" and "current"
 *                           from a servo that measures them
 * @endcode
 *
 * step() takes the reports that have arrived and sends the target when it is time, never waiting.
 * A board that only passes the pulse on gets `pulse_us`, from the target with the servo's
 * parameters. Most hobby servos cannot measure their angle: then angle() is the angle last
 * commanded, and speed() is zero. is_ready() is true while the board reports.
 */
class MQTT_ServoBackend final : public ServoBackendBase
{
  public:
    static const std::string BACKEND_TYPE;
    using Clock = std::chrono::steady_clock;

    struct Config
    {
        std::string broker{"tcp://localhost:1883"};
        std::string robot;           ///< the robot's name in the topics
        std::string device{"servo"}; ///< the servo's name in the topics

        ///
        /// @brief Command the pulse width, `pulse_us`, in place of the angle
        ///
        bool send_pulse{false};

        ///
        /// @brief The range of the servo, and the pulse that commands each angle
        ///
        ServoParameters parameters;

        real_t command_period{0.02}; ///< how often the target is sent [s]
        real_t timeout{0.5};         ///< no report for this long means the board is gone [s]

        ///
        /// @brief Read the keys broker, robot, device, send_pulse, command_period, timeout, and
        /// the servo's parameters, see ServoParameters::read(), all optional
        ///
        void read(const nlohmann::json &j);

        ///
        /// @brief `<robot>/<device>/command` and `<robot>/<device>/state`. Throw
        /// std::invalid_argument if the robot or the device is not set, or cannot be in a topic
        ///
        std::string command_topic() const;
        std::string state_topic() const;
    };

    ///
    /// @throws std::invalid_argument If the config has no robot or device for the topics
    ///
    explicit MQTT_ServoBackend(const Config &config);

    void connect();

    ///
    /// @brief The target [rad], clamped to the range of the servo
    ///
    void set_target_angle(real_t angle) override;

    ///
    /// @brief Take the reports that have arrived, and send the target if it is time
    ///
    void step(real_t dt) override;

    /// The angle the servo reports, or the one last commanded if it measures none [rad]
    real_t angle() const override;

    /// The speed between the last two reported angles, or zero [rad/s]
    real_t speed() const override { return speed_; }

    bool is_ready() const override;

    real_t target_angle() const noexcept { return target_; }

    /// The current the servo reports [A], if it measures it
    std::optional<real_t> current() const noexcept { return current_; }

    ///
    /// @brief Take a report as if it had arrived on the state topic, as step() does. Use it to
    /// feed the backend without a broker
    /// @return True if it was a ServoState
    ///
    bool receive(const std::string &text);

    ///
    /// @brief The command step() sends next, with the current target
    ///
    boards::ServoCommand next_command() const;

    const Config &config() const noexcept { return config_; }

    uint_t n_sent() const noexcept { return n_sent_; }
    uint_t n_received() const noexcept { return n_received_; }
    uint_t n_rejected() const noexcept { return n_rejected_; }
    const network::SequenceTracker &sequence() const noexcept { return sequence_; }

    ///
    /// @return The seq of the last command the board acted on, 0 before the first
    ///
    std::uint64_t acknowledged() const noexcept { return last_ack_; }

  private:
    Config config_;
    network::MqttSubscriber state_;
    network::MqttPublisher commands_;
    Clock::time_point start_{Clock::now()};

    real_t target_{0.0};
    std::optional<real_t> commanded_; // the angle of the last command sent
    std::optional<real_t> reported_;
    std::optional<real_t> reported_t_;
    std::optional<real_t> current_;
    real_t speed_{0.0};

    std::uint64_t seq_{0};
    std::uint64_t last_ack_{0};
    std::optional<Clock::time_point> last_sent_;
    std::optional<Clock::time_point> last_received_;
    uint_t n_sent_{0};
    uint_t n_received_{0};
    uint_t n_rejected_{0};
    network::SequenceTracker sequence_;
};

} // namespace actuators::backends
} // namespace bitsim

#endif

#endif // BITSIM_ACTUATORS_BACKENDS_MQTT_SERVO_BACKEND_H
