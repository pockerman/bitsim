#ifndef BITSIM_SENSORS_MESSAGES_MESSAGE_BASE_H
#define BITSIM_SENSORS_MESSAGES_MESSAGE_BASE_H

#include "bitsim/bitsim_types.h"
#include "bitsim/extern/nlohmann/json/json.hpp"

#include <chrono>
#include <cstdint>

namespace bitsim
{
namespace sensors
{

/**
 * @struct MessageBase
 * @brief What every message from a sensor on a board has: the header of the MQTT convention, see
 * \ref bitsim_mqtt.
 */
struct MessageBase
{
    /// Counts up by one for each message on the topic
    std::uint64_t seq{0};

    /// The board's clock when the sensor measured [s]
    real_t t{0.0};

    /// The moment in UTC: the message's `stamp`, or, without one, when it arrived
    std::chrono::system_clock::time_point source_timestamp;

    /// When the message arrived
    std::chrono::system_clock::time_point received_timestamp{std::chrono::system_clock::now()};

    ///
    /// @brief Read the header of the message: false, and nothing read, if it has none
    ///
    bool read_header(const nlohmann::json &message);
};

} // namespace sensors
} // namespace bitsim

#endif // BITSIM_SENSORS_MESSAGES_MESSAGE_BASE_H
