#ifndef BITSIM_BOARDS_ARDUINO_DC_ARDUINO_BOARD_IMPL_H
#define BITSIM_BOARDS_ARDUINO_DC_ARDUINO_BOARD_IMPL_H

#include "bitsim/bitsim_config.h"

#ifdef BITSIM_MQTT

#include "bitsim/bitsim_types.h"
#include "bitsim/boards/dc_motor_board_base.h"
#include "bitsim/boards/dc_motor_messages.h"
#include "bitsim/network/mqtt_publisher.h"
#include "bitsim/network/mqtt_subscriber.h"

#include <array>
#include <chrono>
#include <optional>
#include <string>
#include <vector>

namespace bitsim
{
namespace boards::arduino
{

/**
 * @class DCArduinoBoardImpl
 * @ingroup bitsim_boards
 * @brief An Arduino that drives DC motors with encoders and talks over MQTT, in the messages of
 * the \ref bitsim_mqtt "MQTT convention".
 *
 * The application publishes the target speeds, a boards::DCMotorsCommand, on
 * `<robot>/<device>/command`, and the board publishes what its encoders measure, a
 * boards::DCMotorsState, on `<robot>/<device>/state`:
 *
 * @code
 * command: {"seq": 12, "t": 81.234, "speed": [2.5, 2.5]}
 * state:   {"seq": 4095, "t": 81.240, "ack": 12, "angle": [41.85, 41.12], "speed": [2.49, 2.51]}
 * @endcode
 *
 * Speeds and angles are those of the output shafts, in rad/s and rad, in channel order. The board
 * needs no wheel radius: the robot applies its own. `ack` is the `seq` of the last command the
 * board acted on, which gives the round trip of the messages.
 */
class DCArduinoBoardImpl final : public DCMotorBoardBase
{
  public:
    using Clock = std::chrono::steady_clock;

    struct Config
    {
        std::string broker{"tcp://localhost:1883"};
        std::string robot;            ///< the robot's name in the topics
        std::string device{"motors"}; ///< the board's name in the topics

        ///
        /// @brief The number of motors, the length of the arrays of the messages
        ///
        uint_t n_channels{2};

        ///
        /// @brief How often the targets are sent [s]
        ///
        real_t command_period{0.02};

        ///
        /// @brief No report for this long means the board is gone [s]
        ///
        real_t timeout{0.5};

        ///
        /// @brief Read the keys broker, robot, device, n_channels, command_period and timeout, all
        /// optional. network::device_section() gives a robot file's motors section the robot and
        /// the broker of its mqtt section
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
    /// @throws std::logic_error If it has no channels
    ///
    explicit DCArduinoBoardImpl(const Config &config);

    void connect() override;

    uint_t n_motors() const noexcept override { return config_.n_channels; }

    void set_target_speed(uint_t channel, real_t speed) override;

    void update() override;

    std::optional<MotorChannelState> motor_state(uint_t channel) const override;

    bool is_alive() const override;

    ///
    /// @brief Wait until the board reports, for at most timeout
    /// @return True if it did
    ///
    bool wait_for_board(std::chrono::milliseconds timeout);

    ///
    /// @brief Take a message of the board as if it had arrived on the state topic. update() passes
    /// every message there here; call it to feed the board without a broker
    /// @return True if it was a state with one value per channel
    ///
    bool receive(const std::string &text);

    ///
    /// @brief The command update() sends next, with the current targets
    ///
    DCMotorsCommand next_command() const;

    const Config &config() const noexcept { return config_; }

    ///
    /// @return The last round trip: from sending a command until hearing that
    /// the board has it [s]
    ///
    real_t round_trip() const noexcept { return round_trip_; }
    real_t mean_round_trip() const noexcept
    {
        return n_round_trips_ ? round_trip_sum_ / n_round_trips_ : 0.0;
    }
    real_t max_round_trip() const noexcept { return round_trip_max_; }
    uint_t n_sent() const noexcept { return n_sent_; }
    uint_t n_received() const noexcept { return n_received_; }
    uint_t n_rejected() const noexcept { return n_rejected_; }

    /// The reports lost and the restarts of the board, from their seq
    const network::SequenceTracker &sequence() const noexcept { return sequence_; }

  private:
    void send_command_(Clock::time_point now);

    Config config_;
    network::MqttSubscriber state_;
    network::MqttPublisher commands_;
    Clock::time_point start_{Clock::now()};

    std::vector<real_t> targets_;
    std::vector<std::optional<MotorChannelState>> states_;
    std::optional<Clock::time_point> last_received_;
    std::optional<Clock::time_point> last_sent_;

    std::uint64_t seq_{0};
    std::array<Clock::time_point, 256> sent_at_{};
    std::uint64_t last_ack_{0};
    uint_t n_sent_{0};
    uint_t n_received_{0};
    uint_t n_rejected_{0};
    network::SequenceTracker sequence_;

    real_t round_trip_{0.0};
    real_t round_trip_sum_{0.0};
    real_t round_trip_max_{0.0};
    uint_t n_round_trips_{0};
};

} // namespace boards::arduino
} // namespace bitsim

#endif
#endif // BITSIM_BOARDS_ARDUINO_DC_ARDUINO_BOARD_IMPL_H
