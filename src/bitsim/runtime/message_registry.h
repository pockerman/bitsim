#ifndef BITSIM_RUNTIME_MESSAGE_REGISTRY_H
#define BITSIM_RUNTIME_MESSAGE_REGISTRY_H

#include "bitsim/extern/nlohmann/json/json.hpp"

#include <functional>
#include <memory>
#include <string>
#include <typeindex>
#include <typeinfo>
#include <utility>

namespace bitsim
{
namespace runtime
{

// The rows of the table must stay one line each
// clang-format off
///
/// @ingroup bitsim_runtime
/// @brief The types of message that can go from one process to another, by name, and how each is
/// written as JSON and read back
///
/// @details Inside a program a message is a pointer, and its type needs no registration. Between
/// two it is bytes, MessagePack of the JSON. The library's types:
///
/// | Name | Type |
/// | ---- | ---- |
/// | "sensor_reading" | sensors::SensorReading |
/// | "pose" | geometry::Pose, in 3D: an aircraft's, a drone's |
/// | "diff_drive_pose" | DiffDriveInterfaceBase::Pose, a differential drive's odometry, on the plane |
/// | "diff_drive_velocity_cmd" | control::cmds::DiffDriveVelocityCmd |
/// | "clock_sync_request" | ClockSyncRequest |
/// | "clock_sync_response" | ClockSyncResponse |
///
/// An application registers its own, in every program of the stack, before it runs: the registry
/// does not lock. A type with the members `json to_json() const` and
/// `static T from_json(const json &)`, as the library's have, needs only a name:
///
/// @code
/// MessageRegistry::register_type<Waypoint>("waypoint");
/// @endcode
///
/// Any other is given the two functions:
///
/// @code
/// MessageRegistry::register_type<Goal>(
///     "goal", [](const Goal &goal) { return nlohmann::json{{"x", goal.x}, {"y", goal.y}}; },
///     [](const nlohmann::json &value)
///     { return Goal{value.at("x").get<real_t>(), value.at("y").get<real_t>()}; });
/// @endcode
///
// clang-format on
class MessageRegistry
{
  public:
    using json = nlohmann::json;

    ///
    /// @brief Add a type, or replace how T is written and read
    /// @throws std::invalid_argument for an empty name, one another type has, or a missing function
    ///
    template <typename T>
    static void register_type(const std::string &name, std::function<json(const T &)> to_json,
                              std::function<T(const json &)> from_json);

    ///
    /// @brief As above, for a T that writes and reads itself, with T::to_json() and T::from_json()
    ///
    template <typename T> static void register_type(const std::string &name);

    static bool is_registered(std::type_index type);

    ///
    /// @brief The name of a type
    /// @throws std::invalid_argument for a type not registered
    ///
    static const std::string &name(std::type_index type);

    ///
    /// @brief The value, of the type given, as JSON
    /// @throws as name()
    ///
    static json to_json(std::type_index type, const void *value);

    ///
    /// @brief The value of the type given that the JSON describes
    /// @throws as name(), and std::invalid_argument for JSON that does not describe one
    ///
    static std::shared_ptr<const void> from_json(std::type_index type, const json &value);

  private:
    struct MessageType
    {
        std::string name;
        std::function<json(const void *)> to_json;
        std::function<std::shared_ptr<const void>(const json &)> from_json;
    };
    struct Types;

    template <typename T>
    static MessageType message_type_(const std::string &name,
                                     std::function<json(const T &)> to_json = &T::to_json,
                                     std::function<T(const json &)> from_json = &T::from_json);
    static Types library_types_();
    static Types &types_();
    static const MessageType &find_(std::type_index type);
    static void add_(std::type_index type, MessageType message_type);
    static void check_functions_(const std::string &name, bool complete);
};

template <typename T>
void MessageRegistry::register_type(const std::string &name, std::function<json(const T &)> to_json,
                                    std::function<T(const json &)> from_json)
{
    check_functions_(name, to_json && from_json);
    add_(typeid(T), message_type_<T>(name, std::move(to_json), std::move(from_json)));
}

template <typename T> void MessageRegistry::register_type(const std::string &name)
{
    register_type<T>(name, &T::to_json, &T::from_json);
}

template <typename T>
MessageRegistry::MessageType
MessageRegistry::message_type_(const std::string &name, std::function<json(const T &)> to_json,
                               std::function<T(const json &)> from_json)
{
    return {name,
            [write = std::move(to_json)](const void *value)
            { return write(*static_cast<const T *>(value)); },
            [read = std::move(from_json)](const json &value) -> std::shared_ptr<const void>
            { return std::make_shared<const T>(read(value)); }};
}

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_MESSAGE_REGISTRY_H
