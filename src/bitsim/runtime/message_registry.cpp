#include "bitsim/runtime/message_registry.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/control/cmds/diff_drive/diff_drive_velocity_cmd.h"
#include "bitsim/runtime/clock/clock_sync_messages.h"
#include "bitsim/runtime/diff_drive_interface_base.h"
#include "bitsim/sensors/messages/sensor_reading.h"

#include <algorithm>
#include <stdexcept>
#include <unordered_map>
#include <vector>

namespace bitsim
{
namespace runtime
{

namespace
{

using json = MessageRegistry::json;
using control::cmds::DiffDriveVelocityCmd;
using sensors::SensorReading;
using Pose = DiffDriveInterfaceBase::Pose;

json write_reading(const SensorReading &reading)
{
    return {{"sensor", reading.sensor}, {"values", reading.values}};
}

SensorReading read_reading(const json &value)
{
    return {value.at("sensor").get<std::string>(), value.at("values").get<std::vector<real_t>>()};
}

json write_pose(const Pose &pose) { return {{"x", pose.x}, {"y", pose.y}, {"yaw", pose.yaw}}; }

Pose read_pose(const json &value)
{
    return {value.at("x").get<real_t>(), value.at("y").get<real_t>(),
            value.at("yaw").get<real_t>()};
}

json write_command(const DiffDriveVelocityCmd &command)
{
    return {{"v", command.v}, {"omega", command.omega}};
}

DiffDriveVelocityCmd read_command(const json &value)
{
    return {value.at("v").get<real_t>(), value.at("omega").get<real_t>()};
}

json write_request(const ClockSyncRequest &request)
{
    return {{"client", request.client}, {"t1", request.t1}};
}

ClockSyncRequest read_request(const json &value)
{
    return {value.at("client").get<std::string>(), value.at("t1").get<real_t>()};
}

json write_response(const ClockSyncResponse &response)
{
    return {
        {"client", response.client}, {"t1", response.t1}, {"t2", response.t2}, {"t3", response.t3}};
}

ClockSyncResponse read_response(const json &value)
{
    return {value.at("client").get<std::string>(), value.at("t1").get<real_t>(),
            value.at("t2").get<real_t>(), value.at("t3").get<real_t>()};
}

} // namespace

struct MessageRegistry::Types
{
    std::unordered_map<std::type_index, MessageType> by_type;
};

// The library's types are registered at the first use, before anything looks for a type
MessageRegistry::Types &MessageRegistry::types_()
{
    static Types types;
    static const bool registered = []
    {
        const auto add = []<typename T>(const std::string &name, json (*write)(const T &),
                                        T (*read)(const json &))
        {
            types.by_type.emplace(
                typeid(T), MessageType{name,
                                       [write](const void *value)
                                       { return write(*static_cast<const T *>(value)); },
                                       [read](const json &value) -> std::shared_ptr<const void>
                                       { return std::make_shared<const T>(read(value)); }});
        };
        add("sensor_reading", write_reading, read_reading);
        add("diff_drive_pose", write_pose, read_pose);
        add("diff_drive_velocity_cmd", write_command, read_command);
        add("clock_sync_request", write_request, read_request);
        add("clock_sync_response", write_response, read_response);
        return true;
    }();
    static_cast<void>(registered);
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
