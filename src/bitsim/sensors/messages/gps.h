#ifndef BITSIM_SENSORS_MESSAGES_GPS_H
#define BITSIM_SENSORS_MESSAGES_GPS_H

#include "bitsim/bitsim_types.h"
#include "bitsim/extern/nlohmann/json/json.hpp"
#include "bitsim/sensors/backends/gps_backend_base.h"
#include "bitsim/sensors/messages/message_base.h"

#include <array>
#include <optional>
#include <string>

namespace bitsim
{
namespace sensors
{

/**
 * @struct GPSMessage
 * @brief One fix of a GPS receiver, on `<robot>/<gps>/data` (\ref bitsim_mqtt):
 *
 * @code
 * {"seq": 812, "t": 81.2, "fix": 1, "lat": 51.477912, "lon": -0.001473, "alt": 46.2,
 *  "vel": [1.21, 0.88, 0.0], "hdop": 0.9, "sats": 11}
 * @endcode
 *
 * `fix` is the quality of the fix as NMEA's GGA gives it: 0 none, 1 standalone, 2 differential,
 * 4 RTK fixed, 5 RTK float. With a fix, `lat` and `lon` [degrees, WGS84] and `alt` [m, above the
 * ellipsoid] are required. `vel`, east, north and up [m/s], `hdop` and `sats` are optional. `t` is
 * when the receiver measured the fix.
 */
struct GPSMessage : MessageBase
{
    /// The fix qualities of NMEA's GGA that the convention has
    enum class Quality
    {
        NONE = 0,
        STANDALONE = 1,
        DIFFERENTIAL = 2,
        RTK_FIXED = 4,
        RTK_FLOAT = 5
    };

    Quality quality{Quality::NONE};
    real_t latitude{0.0};  ///< [degrees]
    real_t longitude{0.0}; ///< [degrees]
    real_t altitude{0.0};  ///< [m]
    std::optional<std::array<real_t, 3>> velocity;
    std::optional<real_t> hdop;
    std::optional<uint_t> satellites;

    /// True with a fix
    bool has_fix() const noexcept { return quality != Quality::NONE; }

    /// The fix, measured at t; its velocity is zero if the message has none
    GPSFix to_fix() const;

    /// The message, or none if it is not one
    static std::optional<GPSMessage> parse(const nlohmann::json &message);
    static std::optional<GPSMessage> parse(const std::string &text);
    static std::optional<GPSMessage> parse(const char *text) { return parse(std::string(text)); }
};

} // namespace sensors
} // namespace bitsim

#endif // BITSIM_SENSORS_MESSAGES_GPS_H
