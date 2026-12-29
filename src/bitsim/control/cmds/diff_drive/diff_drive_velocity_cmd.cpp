#include "bitsim/control/cmds/diff_drive/diff_drive_velocity_cmd.h"
#include "bitsim/extern/nlohmann/json/json.hpp"

namespace bitsim
{
namespace control::cmds
{

nlohmann::json DiffDriveVelocityCmd::to_json() const { return {{"v", v}, {"omega", omega}}; }

DiffDriveVelocityCmd DiffDriveVelocityCmd::from_json(const nlohmann::json &value)
{
    return {value.at("v").get<real_t>(), value.at("omega").get<real_t>()};
}

} // namespace control::cmds
} // namespace bitsim
