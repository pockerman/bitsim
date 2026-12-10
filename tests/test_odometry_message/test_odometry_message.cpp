#include "bitsim/network/messages.h"
#include "bitsim/sensors/messages/odometry.h"

#include <gtest/gtest.h>

using bitsim::sensors::OdometryMessage;

TEST(TestOdometryMessage, ParsesAPose)
{
    const auto m = OdometryMessage::parse(R"({"seq": 812, "t": 81.234, "x": 1.25, "y": -0.4, "yaw": 0.52})");
    ASSERT_TRUE(m.has_value());
    EXPECT_EQ(m->seq, 812u);
    EXPECT_DOUBLE_EQ(m->t, 81.234);
    EXPECT_DOUBLE_EQ(m->x, 1.25);
    EXPECT_DOUBLE_EQ(m->y, -0.4);
    EXPECT_DOUBLE_EQ(m->yaw, 0.52);
    // without a stamp the message counts from when it arrived
    EXPECT_EQ(m->source_timestamp, m->received_timestamp);
}

TEST(TestOdometryMessage, ReadsTheStamp)
{
    const auto m = OdometryMessage::parse(
        R"({"seq": 1, "t": 0.5, "x": 0, "y": 0, "yaw": 0, "stamp": "2026-12-09T14:03:21.125Z"})");
    ASSERT_TRUE(m.has_value());
    EXPECT_EQ(m->source_timestamp, bitsim::network::parse_utc_stamp("2026-12-09T14:03:21.125Z"));
}

TEST(TestOdometryMessage, RejectsWhatIsNotAPose)
{
    EXPECT_FALSE(OdometryMessage::parse("not json").has_value());
    EXPECT_FALSE(OdometryMessage::parse("[1, 2, 3]").has_value());
    // no header: the formats before the convention are not read
    EXPECT_FALSE(OdometryMessage::parse(R"({"x": 1, "y": 2, "yaw": 0})").has_value());
    EXPECT_FALSE(OdometryMessage::parse(R"({"seq": 1, "t": 0, "x": 1, "y": 2})").has_value());
    EXPECT_FALSE(OdometryMessage::parse(R"({"seq": 1, "t": 0, "x": "1", "y": 2, "yaw": 0})").has_value());
    EXPECT_FALSE(OdometryMessage::parse(
                     R"({"seq": 1, "t": 0, "x": 1, "y": 2, "yaw": 0, "stamp": "2026-11-18 10:15:02"})")
                     .has_value());
}
