#ifndef BITSIM_BOARDS_SERVO_MESSAGES_H
#define BITSIM_BOARDS_SERVO_MESSAGES_H

#include "bitsim/bitsim_types.h"
#include "bitsim/extern/nlohmann/json/json.hpp"
#include "bitsim/network/messages.h"

#include <cstdint>
#include <optional>
#include <string>

namespace bitsim
{
namespace boards
{

/**
 * @struct ServoCommand
 * @ingroup bitsim_boards
 * @brief The command to a servo on a board, on `<robot>/<servo>/command` (\ref bitsim_mqtt): the
 * angle, or the width of the pulse for a board that only passes it on:
 *
 * @code
 * {"seq": 12, "t": 81.234, "angle": 0.35}
 * {"seq": 13, "t": 81.254, "pulse_us": 1667}
 * @endcode
 *
 * `angle` [rad] or `pulse_us` [us], exactly one of them.
 */
struct ServoCommand
{
    network::MessageHeader header;
    std::optional<real_t> angle;
    std::optional<real_t> pulse_us;

    nlohmann::json to_json() const;

    /// The command, or none if the message is not one
    static std::optional<ServoCommand> parse(const nlohmann::json &message);
    static std::optional<ServoCommand> parse(const std::string &text);
    static std::optional<ServoCommand> parse(const char *text) { return parse(std::string(text)); }
};

/**
 * @struct ServoState
 * @ingroup bitsim_boards
 * @brief What a servo's board reports, on `<robot>/<servo>/state` (\ref bitsim_mqtt):
 *
 * @code
 * {"seq": 4095, "t": 81.240, "ack": 13}
 * {"seq": 4096, "t": 81.260, "ack": 13, "angle": 0.348, "current": 0.21}
 * @endcode
 *
 * `ack`, the `seq` of the last command the board acted on, 0 before the first, is required.
 * `angle` [rad] and `current` [A] come only from a servo that can measure them, as most hobby
 * servos cannot.
 */
struct ServoState
{
    network::MessageHeader header;
    std::uint64_t ack{0};
    std::optional<real_t> angle;
    std::optional<real_t> current;

    nlohmann::json to_json() const;

    /// The state, or none if the message is not one
    static std::optional<ServoState> parse(const nlohmann::json &message);
    static std::optional<ServoState> parse(const std::string &text);
    static std::optional<ServoState> parse(const char *text) { return parse(std::string(text)); }
};

} // namespace boards
} // namespace bitsim

#endif // BITSIM_BOARDS_SERVO_MESSAGES_H
