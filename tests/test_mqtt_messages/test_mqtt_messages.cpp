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
