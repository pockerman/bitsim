#include "bitsim/actuators/backends/mqtt_servo_backend.h"
#include "bitsim/actuators/servo.h"
#include "bitsim/boards/servo_messages.h"
#include "bitsim/network/messages.h"
#include "bitsim/network/mqtt_publisher.h"
#include "bitsim/network/mqtt_subscriber.h"

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>

namespace
{
using bitsim::real_t;
using bitsim::actuators::backends::MQTT_ServoBackend;
using bitsim::boards::ServoCommand;
using bitsim::boards::ServoState;

const std::string BROKER = "tcp://localhost:1883";

MQTT_ServoBackend::Config steering()
{
    MQTT_ServoBackend::Config config;
    config.broker = BROKER;
    config.robot = "odysseus";
    config.device = "steering";
    return config;
}
} // namespace

TEST(TestMqttServo, TheTopicsAreThoseOfTheRobotAndTheServo)
{
    EXPECT_EQ(steering().command_topic(), "odysseus/steering/command");
    EXPECT_EQ(steering().state_topic(), "odysseus/steering/state");

    MQTT_ServoBackend::Config read;
    read.read(bitsim::network::device_section(
        nlohmann::json::parse(R"({"send_pulse": true, "min_pulse": 500, "max_pulse": 2500})"),
        "steering", nlohmann::json::parse(R"({"robot": "rover"})")));
    EXPECT_EQ(read.command_topic(), "rover/steering/command");
    EXPECT_TRUE(read.send_pulse);
    EXPECT_DOUBLE_EQ(read.parameters.max_pulse, 2500.0);

    EXPECT_THROW(MQTT_ServoBackend(MQTT_ServoBackend::Config()), std::invalid_argument);
}

TEST(TestMqttServo, CommandsTheAngleOrThePulse)
{
    MQTT_ServoBackend servo(steering());
    servo.set_target_angle(0.35);
    auto command = servo.next_command();
    EXPECT_EQ(command.header.seq, 1u);
    EXPECT_DOUBLE_EQ(*command.angle, 0.35);
    EXPECT_FALSE(command.pulse_us);

    // clamped to the range: 60 degrees either way by default
    servo.set_target_angle(3.0);
    EXPECT_DOUBLE_EQ(servo.target_angle(), servo.config().parameters.max_angle);

    // a board that only passes the pulse on: 1000 to 2000 us over -60 to 60 degrees
    auto config = steering();
    config.send_pulse = true;
    MQTT_ServoBackend pulsed(config);
    pulsed.set_target_angle(0.0);
    command = pulsed.next_command();
    EXPECT_FALSE(command.angle);
    EXPECT_DOUBLE_EQ(*command.pulse_us, 1500.0);
}

TEST(TestMqttServo, AHobbyServoReportsOnlyWhatItActedOn)
{
    MQTT_ServoBackend servo(steering());
    EXPECT_FALSE(servo.is_ready());
    EXPECT_DOUBLE_EQ(servo.angle(), 0.0);

    EXPECT_TRUE(servo.receive(R"({"seq": 0, "t": 0.5, "ack": 0})"));
    EXPECT_TRUE(servo.is_ready());
    EXPECT_FALSE(servo.current());
    EXPECT_DOUBLE_EQ(servo.speed(), 0.0);
    EXPECT_FALSE(servo.receive(R"({"seq": 1, "t": 0.52})")); // no ack
    EXPECT_FALSE(servo.receive(R"({"ack": 0})"));            // no header
    EXPECT_EQ(servo.n_rejected(), 2u);
}

TEST(TestMqttServo, AServoThatMeasuresReportsItsAngle)
{
    MQTT_ServoBackend servo(steering());
    EXPECT_TRUE(servo.receive(R"({"seq": 0, "t": 1.0, "ack": 0, "angle": 0.10, "current": 0.2})"));
    EXPECT_TRUE(servo.receive(R"({"seq": 3, "t": 1.1, "ack": 0, "angle": 0.15, "current": 0.3})"));
    EXPECT_DOUBLE_EQ(servo.angle(), 0.15);
    EXPECT_NEAR(servo.speed(), 0.5, 1e-12); // 0.05 rad in 0.1 s of the board's clock
    EXPECT_DOUBLE_EQ(*servo.current(), 0.3);
    EXPECT_EQ(servo.sequence().n_lost(), 2u);
}

// Talks to a broker on this computer, if there is one
TEST(TestMqttServo, DrivesAServoOverTheBroker)
{
    auto config = steering();
    config.robot = "bitsim-test";
    config.command_period = 0.0; // a command on every step
    auto backend = std::make_shared<MQTT_ServoBackend>(config);

    bitsim::network::MqttSubscriber commands(BROKER, config.command_topic());
    bitsim::network::MqttPublisher reports(BROKER, config.state_topic());
    try
    {
        backend->connect();
        commands.connect();
        reports.connect();
    }
    catch (const std::exception &e)
    {
        GTEST_SKIP() << "No MQTT broker at " << BROKER << ": " << e.what();
    }

    // the application's side: a Servo, as with a simulated backend
    bitsim::actuators::Servo servo(backend, "steering");
    servo.set_angle(-0.2);
    servo.step(0.02);
    EXPECT_DOUBLE_EQ(servo.angle(), -0.2); // what it was told, until the board says otherwise

    const auto text = commands.poll(std::chrono::milliseconds(3000));
    ASSERT_TRUE(text);
    const auto command = ServoCommand::parse(*text);
    ASSERT_TRUE(command);
    EXPECT_DOUBLE_EQ(*command->angle, -0.2);

    ServoState state;
    state.header.seq = 0;
    state.header.t = 0.5;
    state.ack = command->header.seq;
    reports.publish(state.to_json(), 1);

    const auto start = std::chrono::steady_clock::now();
    while (backend->acknowledged() == 0 &&
           std::chrono::steady_clock::now() - start < std::chrono::seconds(3))
    {
        servo.step(0.02);
    }
    EXPECT_EQ(backend->acknowledged(), command->header.seq);
    EXPECT_TRUE(backend->is_ready());
}
