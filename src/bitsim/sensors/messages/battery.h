#ifndef BITSIM_SENSORS_MESSAGES_BATTERY_H
#define BITSIM_SENSORS_MESSAGES_BATTERY_H

#include "bitsim/bitsim_types.h"
#include "bitsim/extern/nlohmann/json/json.hpp"
#include "bitsim/sensors/messages/message_base.h"

#include <optional>
#include <string>

namespace bitsim
{
namespace sensors
{

/**
 * @struct BatteryMessage
 * @brief A reading of a battery monitor, such as an INA219, on `<robot>/<battery>/data`
 * (\ref bitsim_mqtt):
 *
 * @code
 * {"seq": 812, "t": 81.234, "voltage": 11.62, "current": 0.84, "soc": 0.71}
 * @endcode
 *
 * `voltage` at the terminals [V] and `current` drawn [A], negative while the battery charges, are
 * required. `soc`, the state of charge from 0 to 1, if the board works it out, and `cut_off`, true
 * once the protection has opened the battery, are optional.
 */
struct BatteryMessage : MessageBase
{
    real_t voltage{0.0};
    real_t current{0.0};
    std::optional<real_t> state_of_charge;
    bool cut_off{false};

    /// The message, or none if it is not one
    static std::optional<BatteryMessage> parse(const nlohmann::json &message);
    static std::optional<BatteryMessage> parse(const std::string &text);
    static std::optional<BatteryMessage> parse(const char *text)
    {
        return parse(std::string(text));
    }
};

} // namespace sensors
} // namespace bitsim

#endif // BITSIM_SENSORS_MESSAGES_BATTERY_H
