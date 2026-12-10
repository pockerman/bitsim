#ifndef BITSIM_BOARDS_DC_MOTOR_MESSAGES_H
#define BITSIM_BOARDS_DC_MOTOR_MESSAGES_H

#include "bitsim/bitsim_types.h"
#include "bitsim/extern/nlohmann/json/json.hpp"
#include "bitsim/network/messages.h"

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace bitsim
{
namespace boards
{

/**
 * @struct DCMotorsCommand
 * @ingroup bitsim_boards
 * @brief The target speeds of the motors of a board, on `<robot>/<motors>/command`
 * (\ref bitsim_mqtt):
 *
 * @code
 * {"seq": 12, "t": 81.234, "speed": [2.5, 2.5]}
 * @endcode
 *
 * `speed` is the target speed of each output shaft [rad/s], in channel order. The `seq` and `t` of
 * the header are the application's.
 */
struct DCMotorsCommand
{
    network::MessageHeader header;
    std::vector<real_t> speed;

    nlohmann::json to_json() const;

    /// The command, or none if the message is not one
    static std::optional<DCMotorsCommand> parse(const nlohmann::json &message);
    static std::optional<DCMotorsCommand> parse(const std::string &text);
    static std::optional<DCMotorsCommand> parse(const char *text)
    {
        return parse(std::string(text));
    }
};

/**
 * @struct DCMotorsState
 * @ingroup bitsim_boards
 * @brief What a board measured on its motors, on `<robot>/<motors>/state` (\ref bitsim_mqtt):
 *
 * @code
 * {"seq": 4095, "t": 81.240, "ack": 12, "angle": [41.85, 41.12], "speed": [2.49, 2.51],
 *  "current": [0.31, 0.29]}
 * @endcode
 *
 * `ack` is the `seq` of the last command the board acted on, 0 before the first. `angle` is the
 * angle of each output shaft since the board started, from its encoder [rad], and `speed` its
 * measured speed [rad/s]. `current`, the current of each motor [A], is optional. All in channel
 * order, and of the same length.
 */
struct DCMotorsState
{
    network::MessageHeader header;
    std::uint64_t ack{0};
    std::vector<real_t> angle;
    std::vector<real_t> speed;
    std::optional<std::vector<real_t>> current;

    nlohmann::json to_json() const;

    /// The state, or none if the message is not one
    static std::optional<DCMotorsState> parse(const nlohmann::json &message);
    static std::optional<DCMotorsState> parse(const std::string &text);
    static std::optional<DCMotorsState> parse(const char *text) { return parse(std::string(text)); }
};

} // namespace boards
} // namespace bitsim

#endif // BITSIM_BOARDS_DC_MOTOR_MESSAGES_H
