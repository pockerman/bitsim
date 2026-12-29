#include "bitsim/runtime/message_registry.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/control/cmds/diff_drive/diff_drive_velocity_cmd.h"
#include "bitsim/geometry/pose.h"
#include "bitsim/runtime/clock/clock_sync_messages.h"
#include "bitsim/runtime/diff_drive_interface_base.h"
#include "bitsim/sensors/messages/sensor_reading.h"

#include <algorithm>
#include <stdexcept>
#include <unordered_map>

namespace bitsim
{
namespace runtime
{

using json = MessageRegistry::json;

struct MessageRegistry::Types
{
    std::unordered_map<std::type_index, MessageType> by_type;
};

// The library's types: each writes and reads itself
MessageRegistry::Types MessageRegistry::library_types_()
{
    using control::cmds::DiffDriveVelocityCmd;
    using sensors::SensorReading;
    using OdometryPose = DiffDriveInterfaceBase::Pose;

    return {{
        {typeid(SensorReading), message_type_<SensorReading>("sensor_reading")},
        {typeid(geometry::Pose), message_type_<geometry::Pose>("pose")},
        {typeid(OdometryPose), message_type_<OdometryPose>("diff_drive_pose")},
        {typeid(DiffDriveVelocityCmd),
         message_type_<DiffDriveVelocityCmd>("diff_drive_velocity_cmd")},
        {typeid(ClockSyncRequest), message_type_<ClockSyncRequest>("clock_sync_request")},
        {typeid(ClockSyncResponse), message_type_<ClockSyncResponse>("clock_sync_response")},
    }};
}

// They are there from the first use, before anything looks for a type
MessageRegistry::Types &MessageRegistry::types_()
{
    static Types types = library_types_();
    return types;
}

const MessageRegistry::MessageType &MessageRegistry::find_(std::type_index type)
{
    const auto &types = types_().by_type;
    const auto found = types.find(type);
    if (found == types.end())
    {
        throw std::invalid_argument(std::string("MessageRegistry: no message type is registered "
                                                "for the C++ type ") +
                                    type.name());
    }
    return found->second;
}

void MessageRegistry::check_functions_(const std::string &name, bool complete)
{
    if (name.empty() || !complete)
    {
        throw std::invalid_argument("MessageRegistry: a message type needs a name, and functions "
                                    "that write it and read it");
    }
}

void MessageRegistry::add_(std::type_index type, MessageType message_type)
{
    auto &types = types_().by_type;
    const auto taken =
        std::any_of(types.begin(), types.end(),
                    [&](const auto &entry)
                    { return entry.first != type && entry.second.name == message_type.name; });
    if (taken)
    {
        throw std::invalid_argument("MessageRegistry: another type is named " + message_type.name);
    }
    types.insert_or_assign(type, std::move(message_type));
}

bool MessageRegistry::is_registered(std::type_index type)
{
    return types_().by_type.count(type) > 0;
}

const std::string &MessageRegistry::name(std::type_index type) { return find_(type).name; }

json MessageRegistry::to_json(std::type_index type, const void *value)
{
    return find_(type).to_json(value);
}

std::shared_ptr<const void> MessageRegistry::from_json(std::type_index type, const json &value)
{
    const auto &message_type = find_(type);
    try
    {
        return message_type.from_json(value);
    }
    catch (const json::exception &error)
    {
        throw std::invalid_argument("MessageRegistry: " + value.dump() + " is not a " +
                                    message_type.name + ": " + error.what());
    }
}

} // namespace runtime
} // namespace bitsim
