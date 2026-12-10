#include "bitsim/boards/dc_motor_messages.h"
#include "bitsim/boards/servo_messages.h"
#include "bitsim/sensors/messages/battery.h"
#include "bitsim/network/messages.h"

#include <gtest/gtest.h>

#include <chrono>
#include <stdexcept>
#include <string>

namespace
{
using namespace bitsim::network;
using std::chrono::milliseconds;
using std::chrono::system_clock;

system_clock::time_point at(long long ms) { return system_clock::time_point(milliseconds(ms)); }
} // namespace

TEST(TestTopics, RobotDeviceStream)
{
    EXPECT_EQ(topic("odysseus", "front-sonar", Stream::DATA), "odysseus/front-sonar/data");
    EXPECT_EQ(topic("odysseus", "motors", Stream::COMMAND), "odysseus/motors/command");
    EXPECT_EQ(topic("odysseus", "motors", Stream::STATE), "odysseus/motors/state");
    EXPECT_EQ(status_topic("odysseus"), "odysseus/status");
    EXPECT_EQ(to_string(Stream::STATE), "state");
    for (const std::string bad : {"", "a/b", "+", "imu#"})
    {
        EXPECT_THROW(topic("odysseus", bad, Stream::DATA), std::invalid_argument) << bad;
        EXPECT_THROW(topic(bad, "imu", Stream::DATA), std::invalid_argument) << bad;
        EXPECT_THROW(status_topic(bad), std::invalid_argument) << bad;
    }
}

TEST(TestStamps, WrittenAndReadToTheMillisecond)
{
    EXPECT_EQ(utc_stamp(at(1125)), "1970-01-01T00:00:01.125Z");
    // 2026-12-09T14:03:21.125Z
    const auto moment = at(1796825001125LL);
    const std::string text = utc_stamp(moment);
    EXPECT_EQ(text, "2026-12-09T14:03:21.125Z");
    EXPECT_EQ(parse_utc_stamp(text), moment);
    // without milliseconds, or with fewer or more digits
    EXPECT_EQ(parse_utc_stamp("2026-12-09T14:03:21Z"), at(1796825001000LL));
    EXPECT_EQ(parse_utc_stamp("2026-12-09T14:03:21.5Z"), at(1796825001500LL));
    EXPECT_EQ(parse_utc_stamp("2026-12-09T14:03:21.1259Z"), at(1796825001125LL));
    // not stamps
    for (const std::string bad :
         {"2026-12-09 14:03:21", "2026-12-09T14:03:21", "2026-12-09T14:03:21.Z",
          "2026-12-09T14:03:21Zand", "yesterday", ""})
    {
        EXPECT_FALSE(parse_utc_stamp(bad)) << bad;
    }
    // before the epoch the milliseconds still count forward
    EXPECT_EQ(utc_stamp(at(-250)), "1969-12-31T23:59:59.750Z");
}

TEST(TestMessageHeader, ReadAndWrite)
{
    const auto header = MessageHeader::read(
        nlohmann::json::parse(R"({"seq": 812, "t": 81.234, "accel": [0, 0, 9.81]})"));
    ASSERT_TRUE(header);
    EXPECT_EQ(header->seq, 812u);
    EXPECT_DOUBLE_EQ(header->t, 81.234);
    EXPECT_FALSE(header->stamp);

    const auto stamped = MessageHeader::read(
        nlohmann::json::parse(R"({"seq": 0, "t": 0, "stamp": "2026-12-09T14:03:21.125Z"})"));
    ASSERT_TRUE(stamped);
    EXPECT_EQ(stamped->stamp, at(1796825001125LL));

    // what a header is not
    for (const std::string bad :
         {R"({"t": 1.0})", R"({"seq": 1})", R"({"seq": -1, "t": 1.0})", R"({"seq": 1.5, "t": 1.0})",
          R"({"seq": "1", "t": 1.0})", R"({"seq": 1, "t": "now"})",
          R"({"seq": 1, "t": 1.0, "stamp": "2026-12-09 14:03:21"})",
          R"({"seq": 1, "t": 1.0, "stamp": 7})", R"([1, 2])"})
    {
        EXPECT_FALSE(MessageHeader::read(nlohmann::json::parse(bad))) << bad;
    }

    nlohmann::json message{{"distance", 0.62}};
    MessageHeader{13, 4.5, at(1796825001125LL)}.write(message);
    EXPECT_EQ(message.at("seq"), 13);
    EXPECT_DOUBLE_EQ(message.at("t").get<double>(), 4.5);
    EXPECT_EQ(message.at("stamp"), "2026-12-09T14:03:21.125Z");
    const auto back = MessageHeader::read(message);
    ASSERT_TRUE(back);
    EXPECT_EQ(back->seq, 13u);
    EXPECT_EQ(back->stamp, at(1796825001125LL));
    nlohmann::json unstamped = nlohmann::json::object();
    MessageHeader{1, 2.0, std::nullopt}.write(unstamped);
    EXPECT_FALSE(unstamped.contains("stamp"));
}

TEST(TestParseMessage, OnlyJsonObjects)
{
    EXPECT_TRUE(parse_message(R"({"seq": 1, "t": 0})"));
    EXPECT_FALSE(parse_message("[1, 2, 3]"));
    EXPECT_FALSE(parse_message("62 cm"));
    EXPECT_FALSE(parse_message(""));
}

TEST(TestSequenceTracker, LostMessagesAndRestarts)
{
    SequenceTracker tracker;
    EXPECT_FALSE(tracker.last());
    EXPECT_EQ(tracker.accept(10), 0u); // the first, whatever its number
    EXPECT_EQ(tracker.accept(11), 0u);
    EXPECT_EQ(tracker.accept(14), 2u); // 12 and 13 were lost
    EXPECT_EQ(tracker.accept(3), 0u);  // the board started again
    EXPECT_EQ(tracker.accept(4), 0u);
    EXPECT_EQ(tracker.n_received(), 5u);
    EXPECT_EQ(tracker.n_lost(), 2u);
    EXPECT_EQ(tracker.n_restarts(), 1u);
    EXPECT_EQ(tracker.last(), 4u);
}

TEST(TestStatusMessage, OnlineAndLastWill)
{
    const auto online = StatusMessage::read(nlohmann::json::parse(
        R"({"online": true, "t": 0.0, "board": "arduino-nano-33-iot", "version": "1.0.0"})"));
    ASSERT_TRUE(online);
    EXPECT_TRUE(online->online);
    EXPECT_EQ(online->board, "arduino-nano-33-iot");
    EXPECT_EQ(online->version, "1.0.0");
    EXPECT_DOUBLE_EQ(*online->t, 0.0);

    const auto will = StatusMessage::read(nlohmann::json::parse(R"({"online": false})"));
    ASSERT_TRUE(will);
    EXPECT_FALSE(will->online);
    EXPECT_FALSE(will->board);
    EXPECT_EQ(will->to_json(), nlohmann::json::parse(R"({"online": false})"));
    EXPECT_EQ(online->to_json().at("version"), "1.0.0");

    EXPECT_FALSE(StatusMessage::read(nlohmann::json::parse(R"({"online": "yes"})")));
    EXPECT_FALSE(StatusMessage::read(nlohmann::json::parse(R"({"board": "x"})")));
}

TEST(TestMqttMessages, DCMotorCommandsAreSpeedsInChannelOrder)
{
    using bitsim::boards::DCMotorsCommand;
    DCMotorsCommand command;
    command.header.seq = 12;
    command.header.t = 81.234;
    command.speed = {2.5, -1.0};
    const auto json = command.to_json();
    EXPECT_EQ(json.at("seq"), 12);
    EXPECT_EQ(json.at("speed"), nlohmann::json::parse("[2.5, -1.0]"));

    const auto back = DCMotorsCommand::parse(json.dump());
    ASSERT_TRUE(back);
    EXPECT_EQ(back->header.seq, 12u);
    EXPECT_EQ(back->speed, command.speed);

    EXPECT_FALSE(DCMotorsCommand::parse(R"({"seq": 1, "t": 0, "speed": []})"));
    EXPECT_FALSE(DCMotorsCommand::parse(R"({"seq": 1, "t": 0, "speed": [1, "fast"]})"));
    // the format before the convention
    EXPECT_FALSE(DCMotorsCommand::parse(R"({"seq": 12, "left_speed": 2.5, "right_speed": 2.5})"));
}

TEST(TestMqttMessages, DCMotorStatesAreAnglesAndSpeeds)
{
    using bitsim::boards::DCMotorsState;
    const auto state = DCMotorsState::parse(
        R"({"seq": 4095, "t": 81.24, "ack": 12, "angle": [41.85, 41.12], "speed": [2.49, 2.51],
            "current": [0.31, 0.29]})");
    ASSERT_TRUE(state);
    EXPECT_EQ(state->header.seq, 4095u);
    EXPECT_EQ(state->ack, 12u);
    EXPECT_DOUBLE_EQ(state->angle[1], 41.12);
    EXPECT_DOUBLE_EQ(state->speed[0], 2.49);
    ASSERT_TRUE(state->current);
    EXPECT_DOUBLE_EQ((*state->current)[1], 0.29);
    EXPECT_EQ(DCMotorsState::parse(state->to_json())->angle, state->angle);

    // current is optional; ack is 0 before the first command
    const auto plain =
        DCMotorsState::parse(R"({"seq": 0, "t": 0.0, "ack": 0, "angle": [0], "speed": [0]})");
    ASSERT_TRUE(plain);
    EXPECT_FALSE(plain->current);

    EXPECT_FALSE(DCMotorsState::parse(R"({"seq": 1, "t": 0, "angle": [0], "speed": [0]})"));
    EXPECT_FALSE(
        DCMotorsState::parse(R"({"seq": 1, "t": 0, "ack": -1, "angle": [0], "speed": [0]})"));
    EXPECT_FALSE(
        DCMotorsState::parse(R"({"seq": 1, "t": 0, "ack": 0, "angle": [0, 1], "speed": [0]})"));
    EXPECT_FALSE(DCMotorsState::parse(
        R"({"seq": 1, "t": 0, "ack": 0, "angle": [0], "speed": [0], "current": [0, 1]})"));
    // the format before the convention
    EXPECT_FALSE(DCMotorsState::parse(
        R"({"ack": 12, "left_distance": 0.53, "right_distance": 0.52, "left_speed": 2.49,
            "right_speed": 2.51, "t_ms": 81234})"));
}

TEST(TestMqttMessages, BatteryMessagesHaveTheVoltageAndTheCurrent)
{
    using bitsim::sensors::BatteryMessage;
    const auto m =
        BatteryMessage::parse(R"({"seq": 812, "t": 81.234, "voltage": 11.62, "current": -0.84,
            "soc": 0.71, "cut_off": false})");
    ASSERT_TRUE(m);
    EXPECT_DOUBLE_EQ(m->voltage, 11.62);
    EXPECT_DOUBLE_EQ(m->current, -0.84); // charging
    EXPECT_DOUBLE_EQ(*m->state_of_charge, 0.71);
    EXPECT_FALSE(m->cut_off);

    const auto plain = BatteryMessage::parse(R"({"seq": 1, "t": 0, "voltage": 0, "current": 0, "cut_off": true})");
    ASSERT_TRUE(plain);
    EXPECT_FALSE(plain->state_of_charge);
    EXPECT_TRUE(plain->cut_off);

    EXPECT_FALSE(BatteryMessage::parse(R"({"seq": 1, "t": 0, "voltage": 11.6})"));
    EXPECT_FALSE(BatteryMessage::parse(R"({"seq": 1, "t": 0, "voltage": -1, "current": 0})"));
    EXPECT_FALSE(BatteryMessage::parse(R"({"seq": 1, "t": 0, "voltage": 11, "current": 0, "soc": 1.2})"));
    EXPECT_FALSE(BatteryMessage::parse(R"({"seq": 1, "t": 0, "voltage": 11, "current": 0, "cut_off": 1})"));
    EXPECT_FALSE(BatteryMessage::parse(R"({"voltage": 11.6, "current": 0.8})")); // no header
}

TEST(TestMqttMessages, ServoCommandsAreAnAngleOrAPulse)
{
    using bitsim::boards::ServoCommand;
    const auto angle = ServoCommand::parse(R"({"seq": 12, "t": 81.234, "angle": 0.35})");
    ASSERT_TRUE(angle);
    EXPECT_DOUBLE_EQ(*angle->angle, 0.35);
    EXPECT_FALSE(angle->pulse_us);
    const auto pulse = ServoCommand::parse(R"({"seq": 13, "t": 81.254, "pulse_us": 1667})");
    ASSERT_TRUE(pulse);
    EXPECT_DOUBLE_EQ(*pulse->pulse_us, 1667.0);
    EXPECT_EQ(ServoCommand::parse(pulse->to_json())->pulse_us, pulse->pulse_us);

    EXPECT_FALSE(ServoCommand::parse(R"({"seq": 1, "t": 0})"));
    EXPECT_FALSE(ServoCommand::parse(R"({"seq": 1, "t": 0, "angle": 0.1, "pulse_us": 1500})"));
    EXPECT_FALSE(ServoCommand::parse(R"({"seq": 1, "t": 0, "angle": "left"})"));
}

TEST(TestMqttMessages, ServoStatesNeedOnlyTheAck)
{
    using bitsim::boards::ServoState;
    const auto hobby = ServoState::parse(R"({"seq": 4095, "t": 81.24, "ack": 13})");
    ASSERT_TRUE(hobby);
    EXPECT_EQ(hobby->ack, 13u);
    EXPECT_FALSE(hobby->angle);
    EXPECT_FALSE(hobby->current);

    const auto smart =
        ServoState::parse(R"({"seq": 4096, "t": 81.26, "ack": 13, "angle": 0.348, "current": 0.21})");
    ASSERT_TRUE(smart);
    EXPECT_DOUBLE_EQ(*smart->angle, 0.348);
    EXPECT_DOUBLE_EQ(*ServoState::parse(smart->to_json())->current, 0.21);

    EXPECT_FALSE(ServoState::parse(R"({"seq": 1, "t": 0})"));
    EXPECT_FALSE(ServoState::parse(R"({"seq": 1, "t": 0, "ack": 0, "angle": "up"})"));
}
