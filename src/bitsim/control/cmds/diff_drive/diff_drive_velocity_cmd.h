#ifndef BITSIM_CONTROL_CMDS_DIFF_DRIVE_DIFF_DRIVE_VELOCITY_CMD_H
#define BITSIM_CONTROL_CMDS_DIFF_DRIVE_DIFF_DRIVE_VELOCITY_CMD_H

#include "bitsim/bitsim_types.h"
#include "bitsim/extern/nlohmann/json/json_fwd.hpp"

namespace bitsim
{
namespace control::cmds
{

///
/// @ingroup bitsim_control
/// @brief What a differential drive robot is told to do: drive at v [m/s] and turn at omega
/// [rad/s], counterclockwise positive
///
struct DiffDriveVelocityCmd
{
    real_t v{0.0};
    real_t omega{0.0};

    /// @brief As JSON, as it goes from one process to another
    nlohmann::json to_json() const;

    ///
    /// @brief The one that to_json() wrote
    /// @throws nlohmann::json::exception if the JSON is not one
    ///
    static DiffDriveVelocityCmd from_json(const nlohmann::json &value);
};

} // namespace control::cmds
} // namespace bitsim

#endif // BITSIM_CONTROL_CMDS_DIFF_DRIVE_DIFF_DRIVE_VELOCITY_CMD_H
