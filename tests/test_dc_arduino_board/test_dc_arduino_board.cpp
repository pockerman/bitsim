#include "bitsim/boards/arduino/dc_arduino_board_impl.h"
#include "bitsim/boards/dc_motor_messages.h"
#include "bitsim/network/messages.h"
#include "bitsim/network/mqtt_publisher.h"
#include "bitsim/network/mqtt_subscriber.h"

#include <gtest/gtest.h>

#include <chrono>
#include <stdexcept>
#include <string>
#include <thread>

namespace
{
using bitsim::real_t;
using bitsim::boards::DCMotorsCommand;
using bitsim::boards::DCMotorsState;
using bitsim::boards::arduino::DCArduinoBoardImpl;

const std::string BROKER = "tcp://localhost:1883";

DCArduinoBoardImpl::Config odysseus()
{
    DCArduinoBoardImpl::Config config;
    config.broker = BROKER;
    config.robot = "odysseus";
    return config;
}

std::string state(unsigned seq, unsigned ack, real_t left, real_t right)
{
    DCMotorsState s;
    s.header.seq = seq;
    s.header.t = 0.02 * seq;
    s.ack = ack;
    s.angle = {left, right};
    s.speed = {2.0, 2.5};
    return s.to_json().dump();
}
} // namespace

TEST(TestDCArduinoBoard, TheTopicsAreThoseOfTheRobotAndTheBoard)
{
    const auto config = odysseus();
    EXPECT_EQ(config.command_topic(), "odysseus/motors/command");
    EXPECT_EQ(config.state_topic(), "odysseus/motors/state");

    // a robot file: the robot and the broker of its mqtt section, and the motors section's key
    DCArduinoBoardImpl::Config read;
    read.read(bitsim::network::device_section(
        nlohmann::json::parse(R"({"backend": "MQTT", "n_channels": 4, "command_period": 0.05})"),
        "motors", nlohmann::json::parse(R"({"robot": "rover", "broker": "tcp://pi:1883"})")));
    EXPECT_EQ(read.command_topic(), "rover/motors/command");
    EXPECT_EQ(read.broker, "tcp://pi:1883");
    EXPECT_EQ(read.n_channels, 4u);
    EXPECT_DOUBLE_EQ(read.command_period, 0.05);

    // no robot, no topics
    EXPECT_THROW(DCArduinoBoardImpl(DCArduinoBoardImpl::Config()), std::invalid_argument);
    auto none = odysseus();
    none.n_channels = 0;
    EXPECT_THROW((DCArduinoBoardImpl(none)), std::logic_error);
}

TEST(TestDCArduinoBoard, CommandsCarryTheTargetsInChannelOrder)
{
    DCArduinoBoardImpl board(odysseus());
    board.set_target_speed(0, 2.5);
    board.set_target_speed(1, -1.0);
    const auto command = board.next_command();
    EXPECT_EQ(command.header.seq, 1u);
    EXPECT_GE(command.header.t, 0.0);
    EXPECT_TRUE(command.header.stamp);
    EXPECT_EQ(command.speed, (std::vector<real_t>{2.5, -1.0}));
    EXPECT_THROW(board.set_target_speed(2, 1.0), std::out_of_range);
}

TEST(TestDCArduinoBoard, KeepsWhatTheBoardReports)
{
    DCArduinoBoardImpl board(odysseus());
    EXPECT_FALSE(board.motor_state(0));
    EXPECT_FALSE(board.is_alive());

    EXPECT_TRUE(board.receive(state(1, 0, 0.5, 0.75)));
    EXPECT_TRUE(board.is_alive());
    EXPECT_DOUBLE_EQ(board.motor_state(0)->angle, 0.5);
    EXPECT_DOUBLE_EQ(board.motor_state(1)->angle, 0.75);
    EXPECT_DOUBLE_EQ(board.motor_state(1)->speed, 2.5);
    EXPECT_FALSE(board.motor_state(1)->current);

    // the current, when the board measures it
    EXPECT_TRUE(board.receive(R"({"seq": 2, "t": 0.04, "ack": 0, "angle": [0.6, 0.8],
        "speed": [2, 2.5], "current": [0.31, 0.29]})"));
    EXPECT_DOUBLE_EQ(*board.motor_state(0)->current, 0.31);

    // one value per channel, the header, and the format of the convention
    EXPECT_FALSE(board.receive(R"({"seq": 3, "t": 0.06, "ack": 0, "angle": [1], "speed": [2]})"));
    EXPECT_FALSE(board.receive(R"({"ack": 0, "angle": [1, 1], "speed": [2, 2]})"));
    EXPECT_FALSE(board.receive(R"({"ack": 12, "left_distance": 0.53, "right_distance": 0.52,
        "left_speed": 2.49, "right_speed": 2.51, "t_ms": 81234})"));
    EXPECT_EQ(board.n_received(), 2u);
    EXPECT_EQ(board.n_rejected(), 3u);
    EXPECT_DOUBLE_EQ(board.motor_state(0)->angle, 0.6);

    // reports lost on the way
    EXPECT_TRUE(board.receive(state(7, 0, 0.9, 1.0)));
    EXPECT_EQ(board.sequence().n_lost(), 4u);
}

// Talks to a broker on this computer, if there is one
TEST(TestDCArduinoBoard, ExchangesMessagesWithABoardOverTheBroker)
{
    auto config = odysseus();
    config.robot = "bitsim-test";
    config.command_period = 0.0; // a command on every update
    DCArduinoBoardImpl board(config);

    // the board's side
    bitsim::network::MqttSubscriber commands(BROKER, config.command_topic());
    bitsim::network::MqttPublisher reports(BROKER, config.state_topic());
    try
    {
        board.connect();
        commands.connect();
        reports.connect();
    }
    catch (const std::exception &e)
    {
        GTEST_SKIP() << "No MQTT broker at " << BROKER << ": " << e.what();
    }

    board.set_target_speed(0, 1.5);
    board.set_target_speed(1, 2.0);
    board.update();

    const auto text = commands.poll(std::chrono::milliseconds(3000));
    ASSERT_TRUE(text);
    const auto command = DCMotorsCommand::parse(*text);
    ASSERT_TRUE(command);
    EXPECT_EQ(command->speed, (std::vector<real_t>{1.5, 2.0}));

    reports.publish(state(0, static_cast<unsigned>(command->header.seq), 3.0, 4.0), 1);
    ASSERT_TRUE(board.wait_for_board(std::chrono::seconds(3)));
    EXPECT_DOUBLE_EQ(board.motor_state(1)->angle, 4.0);
    EXPECT_GT(board.round_trip(), 0.0);
    EXPECT_EQ(board.sequence().n_lost(), 0u);
}
