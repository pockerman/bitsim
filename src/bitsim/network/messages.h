#ifndef BITSIM_NETWORK_MESSAGES_H
#define BITSIM_NETWORK_MESSAGES_H

#include "bitsim/bitsim_types.h"
#include "bitsim/extern/nlohmann/json/json.hpp"

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>

namespace bitsim
{
namespace network
{

/**
 * @file messages.h
 * @brief What every message of the MQTT convention, \ref bitsim_mqtt, has in common: its topic,
 * its header, and the status of the robot's board.
 *
 * None of it needs an MQTT client: a backend reads and writes the JSON with these, and an
 * MqttSubscriber or MqttPublisher carries it.
 */

///
/// @brief The streams of a device: what a sensor reads, what an actuator is to do, what it did
///
enum class Stream
{
    DATA,    ///< a sensor's readings, from the board
    COMMAND, ///< an actuator's commands, to the board
    STATE    ///< what an actuator did, from the board
};

/// "data", "command" or "state"
std::string to_string(Stream stream);

///
/// @brief The topic `<robot>/<device>/<stream>`. Throws std::invalid_argument for a name that is
/// empty, or has a /, + or #, which MQTT gives a meaning in a topic
///
std::string topic(const std::string &robot, const std::string &device, Stream stream);

///
/// @brief The topic `<robot>/status`, which the board's status and its last will are on. Throws
/// std::invalid_argument as topic() does
///
std::string status_topic(const std::string &robot);

///
/// @brief The moment in UTC, ISO 8601 with milliseconds: "2026-12-09T14:03:21.125Z"
///
std::string utc_stamp(std::chrono::system_clock::time_point time);

///
/// @brief The moment of a stamp as utc_stamp() writes it, with or without its milliseconds; none
/// if the text is not one
///
std::optional<std::chrono::system_clock::time_point> parse_utc_stamp(const std::string &text);

///
/// @brief The header every message has: `seq`, `t` and, optionally, `stamp`
///
struct MessageHeader
{
    std::uint64_t seq{0}; ///< counts up by one for each message on the topic
    real_t t{0.0};        ///< the board's clock when it measured, or the command was sent [s]
    std::optional<std::chrono::system_clock::time_point> stamp; ///< the same moment in UTC

    ///
    /// @brief The header of the message, or none if `seq` is not a whole number that is not
    /// negative, `t` not a number, or `stamp` there but not a stamp
    ///
    static std::optional<MessageHeader> read(const nlohmann::json &message);

    /// Put the header into the message, a JSON object
    void write(nlohmann::json &message) const;
};

///
/// @brief The text of a message as a JSON object, or none if it is not one
///
std::optional<nlohmann::json> parse_message(const std::string &text);

/**
 * @class SequenceTracker
 * @brief Follows the `seq` of the messages on a topic, and counts what it shows: a message that
 * skips numbers follows lost ones, and one with a smaller number than the last, the board starting
 * again.
 */
class SequenceTracker
{
  public:
    ///
    /// @brief Take the next message's seq
    /// @return How many messages were lost before it: 0 for the next in line, the first, or the
    /// first after a restart
    ///
    std::uint64_t accept(std::uint64_t seq);

    /// The messages accepted
    std::uint64_t n_received() const noexcept { return n_received_; }

    /// The messages lost: the numbers skipped
    std::uint64_t n_lost() const noexcept { return n_lost_; }

    /// The times the board started again
    std::uint64_t n_restarts() const noexcept { return n_restarts_; }

    /// The seq of the last message, if there was one
    const std::optional<std::uint64_t> &last() const noexcept { return last_; }

  private:
    std::optional<std::uint64_t> last_;
    std::uint64_t n_received_{0};
    std::uint64_t n_lost_{0};
    std::uint64_t n_restarts_{0};
};

///
/// @brief The status of a robot's board, retained on `<robot>/status`: what the board publishes
/// on connecting, and its last will, `{"online": false}`, which the broker publishes when it drops
///
struct StatusMessage
{
    bool online{false};
    std::optional<real_t> t;            ///< the board's clock [s]
    std::optional<std::string> board;   ///< what the board is
    std::optional<std::string> version; ///< its firmware's version

    /// The status in the message, or none if `online` is not true or false
    static std::optional<StatusMessage> read(const nlohmann::json &message);

    /// The status as a JSON object, with only what it has
    nlohmann::json to_json() const;
};

///
/// @brief The section of a device in a robot file, with what the robot's `mqtt` section,
/// `{"robot": "odysseus", "broker": "tcp://localhost:1883"}`, gives every device: its `robot` and
/// `broker`, and its `device` name, its key in the robot file. What the section sets itself stays
///
nlohmann::json device_section(const nlohmann::json &section, const std::string &device,
                              const nlohmann::json &mqtt);

} // namespace network
} // namespace bitsim

#endif // BITSIM_NETWORK_MESSAGES_H
