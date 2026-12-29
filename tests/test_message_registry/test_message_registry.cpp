// Tests of MessageRegistry: every type of the library, through the bytes that go between processes.

#include "bitsim/bitsim_types.h"
#include "bitsim/control/cmds/diff_drive/diff_drive_velocity_cmd.h"
#include "bitsim/geometry/pose.h"
#include "bitsim/runtime/clock/clock_sync_messages.h"
#include "bitsim/runtime/diff_drive_interface_base.h"
#include "bitsim/runtime/message_registry.h"
#include "bitsim/sensors/messages/sensor_reading.h"

#include <gtest/gtest.h>

#include <memory>
#include <stdexcept>
#include <string>
#include <typeinfo>
#include <vector>

namespace
{

using bitsim::real_t;
using bitsim::control::cmds::DiffDriveVelocityCmd;
using bitsim::geometry::Pose;
using bitsim::runtime::ClockSyncRequest;
using bitsim::runtime::ClockSyncResponse;
using bitsim::runtime::DiffDriveInterfaceBase;
using bitsim::runtime::MessageRegistry;
using bitsim::sensors::SensorReading;
using json = nlohmann::json;

struct Goal
{
    real_t x{0.0};
};

// A type that writes and reads itself
struct Waypoint
{
    json to_json() const { return {{"x", x}}; }
    static Waypoint from_json(const json &value) { return {value.at("x").get<real_t>()}; }

    real_t x{0.0};
};

struct Unregistered
{
};

// The value after MessagePack, as another process reads it
template <typename T> T sent(const T &value)
{
    const auto bytes = json::to_msgpack(MessageRegistry::to_json(typeid(T), &value));
    return *std::static_pointer_cast<const T>(
        MessageRegistry::from_json(typeid(T), json::from_msgpack(bytes)));
}

json write_goal(const Goal &goal) { return {{"x", goal.x}}; }
Goal read_goal(const json &value) { return {value.at("x").get<real_t>()}; }

} // namespace

// Exactly: MessagePack keeps the doubles
TEST(TestMessageRegistry, TheLibrarysTypes)
{
    const auto reading = sent(SensorReading{"IMU", {0.1, -9.81, 1.0 / 3.0}});
    EXPECT_EQ(reading.sensor, "IMU");
    EXPECT_EQ(reading.values, (std::vector<real_t>{0.1, -9.81, 1.0 / 3.0}));

    const auto pose = sent(DiffDriveInterfaceBase::Pose{1.1, -2.2, 0.3});
    EXPECT_EQ(pose.x, 1.1);
    EXPECT_EQ(pose.y, -2.2);
    EXPECT_EQ(pose.yaw, 0.3);

    const auto command = sent(DiffDriveVelocityCmd{0.5, -1.7});
    EXPECT_EQ(command.v, 0.5);
    EXPECT_EQ(command.omega, -1.7);

    const auto request = sent(ClockSyncRequest{"control", 0.7});
    EXPECT_EQ(request.client, "control");
    EXPECT_EQ(request.t1, 0.7);

    const auto response = sent(ClockSyncResponse{"control", 0.7, 0.8, 0.9});
    EXPECT_EQ(response.client, "control");
    EXPECT_EQ(response.t1, 0.7);
    EXPECT_EQ(response.t2, 0.8);
    EXPECT_EQ(response.t3, 0.9);
}

TEST(TestMessageRegistry, ClientsRegisterTheirOwn)
{
    MessageRegistry::register_type<Goal>("goal", write_goal, read_goal);
    EXPECT_TRUE(MessageRegistry::is_registered(typeid(Goal)));
    EXPECT_EQ(MessageRegistry::name(typeid(Goal)), "goal");
    EXPECT_EQ(sent(Goal{4.2}).x, 4.2);
    // Again is allowed; a name another type has is not
    EXPECT_NO_THROW(MessageRegistry::register_type<Goal>("goal", write_goal, read_goal));
    EXPECT_THROW(MessageRegistry::register_type<Goal>("sensor_reading", write_goal, read_goal),
                 std::invalid_argument);
    EXPECT_THROW(MessageRegistry::register_type<Goal>("", write_goal, read_goal),
                 std::invalid_argument);
    EXPECT_THROW(MessageRegistry::register_type<Goal>("goal", nullptr, read_goal),
                 std::invalid_argument);
}

TEST(TestMessageRegistry, ATypeThatWritesItselfNeedsOnlyAName)
{
    MessageRegistry::register_type<Waypoint>("waypoint");
    EXPECT_EQ(MessageRegistry::name(typeid(Waypoint)), "waypoint");
    EXPECT_EQ(sent(Waypoint{4.2}).x, 4.2);
}

// An aircraft's: every element of the position and the rotation, exactly
TEST(TestMessageRegistry, APoseIn3D)
{
    const auto pose =
        Pose::from_yaw_pitch_roll(bitsim::RealColVec3d(10.0, -20.0, 120.5), 0.3, -0.1, 0.7);
    const auto read = sent(pose);
    EXPECT_EQ(read.position, pose.position);
    EXPECT_EQ(read.rotation, pose.rotation);
    EXPECT_THROW(MessageRegistry::from_json(typeid(Pose), {{"position", {1.0, 2.0}}}),
                 std::invalid_argument);
}

TEST(TestMessageRegistry, Errors)
{
    EXPECT_FALSE(MessageRegistry::is_registered(typeid(Unregistered)));
    EXPECT_THROW(MessageRegistry::name(typeid(Unregistered)), std::invalid_argument);
    EXPECT_THROW(MessageRegistry::from_json(typeid(DiffDriveVelocityCmd), {{"v", 1.0}}),
                 std::invalid_argument);
}
