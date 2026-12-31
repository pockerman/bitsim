#include "bitsim/network/messages.h"
#include "bitsim/network/mqtt_publisher.h"
#include "bitsim/sensors/backends/mqtt_battery_monitor_backend.h"
#include "bitsim/sensors/backends/mqtt_gps_backend.h"
#include "bitsim/sensors/backends/mqtt_imu_backend.h"
#include "bitsim/sensors/backends/mqtt_infrared_backend.h"
#include "bitsim/sensors/backends/mqtt_magnetometer_backend.h"
#include "bitsim/sensors/backends/mqtt_ultrasound_backend.h"
#include "bitsim/sensors/backends/range_sensor_backend_base.h"
#include "bitsim/sensors/messages/gps.h"
#include "bitsim/sensors/messages/magnetometer.h"
#include "bitsim/sensors/messages/ultrasound.h"
#include "bitsim/sensors/ultrasonic_sensor.h"

#ifdef BITSIM_OPENCV
#include "bitsim/sensors/messages/camera.h"

#include <boost/beast/core/detail/base64.hpp>
#endif

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

namespace
{
using bitsim::real_t;
using bitsim::sensors::UltrasoundMessage;
using bitsim::sensors::backends::MQTT_InfraredBackend;
using bitsim::sensors::backends::MQTT_SensorChannel;
using bitsim::sensors::backends::MQTT_UltrasonicBackend;

const std::string BROKER = "tcp://localhost:1883";

// A reading of a sonar, as the convention has it
std::string sonar_message(unsigned seq, const std::string &distance)
{
    return R"({"seq": )" + std::to_string(seq) + R"(, "t": )" + std::to_string(0.1 * seq) +
           R"(, "distance": )" + distance + "}";
}
} // namespace

TEST(TestMqttSensorBackends, UltrasoundMessagesAreInMetres)
{
    const auto m = UltrasoundMessage::parse(R"({"seq": 812, "t": 81.234, "distance": 0.62})");
    ASSERT_TRUE(m);
    EXPECT_EQ(m->seq, 812u);
    EXPECT_DOUBLE_EQ(m->t, 81.234);
    EXPECT_DOUBLE_EQ(*m->distance, 0.62);

    // no echo
    const auto none = UltrasoundMessage::parse(R"({"seq": 813, "t": 81.334, "distance": null})");
    ASSERT_TRUE(none);
    EXPECT_FALSE(none->distance);

    EXPECT_FALSE(UltrasoundMessage::parse(R"({"seq": 1, "t": 0})"));
    EXPECT_FALSE(UltrasoundMessage::parse(R"({"seq": 1, "t": 0, "distance": "far"})"));
    EXPECT_FALSE(UltrasoundMessage::parse(R"({"seq": 1, "t": 0, "distance": -0.1})"));
    // no header, or a unit: the format before the convention is not read
    EXPECT_FALSE(UltrasoundMessage::parse(R"({"distance": 62.0, "unit": "cm"})"));
    EXPECT_FALSE(UltrasoundMessage::parse(R"({"seq": -1, "t": 0, "distance": 0.5})"));
}

TEST(TestMqttSensorBackends, UltrasonicBackendKeepsTheLatestValidReading)
{
    MQTT_UltrasonicBackend backend;
    EXPECT_FALSE(backend.is_alive());
    EXPECT_TRUE(backend.receive(sonar_message(1, "0.8")));
    EXPECT_FALSE(backend.receive("garbage"));
    EXPECT_FALSE(backend.receive(R"({"distance": 0.5})")); // no header
    EXPECT_TRUE(backend.is_alive());
    EXPECT_DOUBLE_EQ(*backend.last_value_read().distance, 0.8);
    EXPECT_EQ(backend.channel().n_received(), 1u);
    EXPECT_EQ(backend.channel().n_rejected(), 2u);

    // Reading needs a connection: a forgotten connect() must not look like a
    // clear path
    EXPECT_THROW(backend.read_values(), std::logic_error);
}

TEST(TestMqttSensorBackends, TheChannelCountsTheMessagesLost)
{
    MQTT_UltrasonicBackend backend;
    EXPECT_TRUE(backend.receive(sonar_message(10, "0.5")));
    EXPECT_TRUE(backend.receive(sonar_message(11, "0.5")));
    EXPECT_TRUE(backend.receive(sonar_message(15, "null"))); // 12, 13 and 14 lost
    EXPECT_EQ(backend.channel().sequence().n_lost(), 3u);
    EXPECT_TRUE(backend.receive(sonar_message(0, "0.5"))); // the board started again
    EXPECT_EQ(backend.channel().sequence().n_restarts(), 1u);
    EXPECT_EQ(backend.channel().n_received(), 4u);
}

TEST(TestMqttSensorBackends, LoadsTheChannelAndRangeFromJson)
{
    MQTT_UltrasonicBackend backend;
    backend.load(nlohmann::json::parse(R"({"max_distance": 4.0, "min_distance": 0.02,
        "broker": "tcp://robot:1883", "robot": "odysseus", "device": "front-sonar", "timeout": 0.3})"));
    EXPECT_DOUBLE_EQ(backend.max_distance(), 4.0);
    EXPECT_EQ(backend.channel().config().broker, "tcp://robot:1883");
    EXPECT_EQ(backend.channel().topic(), "odysseus/front-sonar/data");
    EXPECT_DOUBLE_EQ(backend.channel().config().timeout, 0.3);

    EXPECT_EQ(bitsim::sensors::backends::RangeSensorBackendBase::create("MQTT")->backend_type_str(),
              "MQTT");
    // no robot or device, so no topic
    EXPECT_THROW(MQTT_UltrasonicBackend().connect(), std::invalid_argument);
}

TEST(TestMqttSensorBackends, ARobotFileGivesEveryDeviceItsRobotAndName)
{
    const auto mqtt = nlohmann::json::parse(R"({"robot": "odysseus", "broker": "tcp://pi:1883"})");
    const auto section = bitsim::network::device_section(
        nlohmann::json::parse(R"({"type": "imu", "backend": "MQTT"})"), "imu", mqtt);
    EXPECT_EQ(section.at("robot"), "odysseus");
    EXPECT_EQ(section.at("broker"), "tcp://pi:1883");
    EXPECT_EQ(section.at("device"), "imu");
    EXPECT_EQ(section.at("type"), "imu");

    // what the section sets itself stays
    const auto own = bitsim::network::device_section(
        nlohmann::json::parse(R"({"device": "imu0", "broker": "tcp://other:1883"})"), "imu", mqtt);
    EXPECT_EQ(own.at("device"), "imu0");
    EXPECT_EQ(own.at("broker"), "tcp://other:1883");
    EXPECT_EQ(own.at("robot"), "odysseus");

    // a robot file with no mqtt section only names the device
    const auto plain = bitsim::network::device_section(nlohmann::json::object(), "imu", nullptr);
    EXPECT_FALSE(plain.contains("robot"));
    EXPECT_EQ(plain.at("device"), "imu");
}

TEST(TestMqttSensorBackends, InfraredBackendNeedsOneValuePerElement)
{
    MQTT_InfraredBackend backend;
    backend.set_elements({{0.2, 0.04, 0.0}, {0.2, 0.0, 0.0}, {0.2, -0.04, 0.0}});
    EXPECT_FALSE(backend.receive(R"({"seq": 1, "t": 0.1, "values": [0.9, 0.1]})"));
    EXPECT_FALSE(backend.is_alive());
    EXPECT_TRUE(backend.receive(R"({"seq": 2, "t": 0.2, "values": [0.9, 0.1, 0.8]})"));
    EXPECT_TRUE(backend.is_alive());
    EXPECT_DOUBLE_EQ(backend.last_value_read().values[1], 0.1);
    EXPECT_EQ(backend.channel().n_received(), 1u);
    EXPECT_EQ(backend.channel().n_rejected(), 1u);
}

TEST(TestMqttSensorBackends, IMUBackendKeepsTheLatestValidReading)
{
    bitsim::sensors::backends::MQTT_IMUBackend backend;
    EXPECT_FALSE(backend.receive(R"({"seq": 1, "t": 0.1, "accel": [0, 0, 9.8]})"));
    EXPECT_FALSE(backend.is_alive());
    EXPECT_TRUE(
        backend.receive(R"({"seq": 2, "t": 0.2, "accel": [0.1, 0, 9.8], "gyro": [0, 0, 0.5]})"));
    EXPECT_TRUE(backend.is_alive());
    EXPECT_DOUBLE_EQ(backend.last_value_read().gyro[2], 0.5);
    EXPECT_THROW(backend.read_values(), std::logic_error); // not connected
}

#ifdef BITSIM_OPENCV
TEST(TestMqttSensorBackends, CameraMessagesCarryTheFrameInBase64)
{
    cv::Mat frame(24, 32, CV_8UC3, cv::Scalar(30, 160, 220));
    std::vector<uchar> png;
    ASSERT_TRUE(cv::imencode(".png", frame, png));
    std::string encoded(boost::beast::detail::base64::encoded_size(png.size()), '\0');
    encoded.resize(boost::beast::detail::base64::encode(encoded.data(), png.data(), png.size()));

    nlohmann::json message{{"seq", 12}, {"t", 24.03}, {"format", "png"}, {"image", encoded}};
    const auto m = bitsim::sensors::CameraMessage::parse(message);
    ASSERT_TRUE(m);
    EXPECT_EQ(m->seq, 12u);
    ASSERT_EQ(m->image.cols, 32);
    ASSERT_EQ(m->image.rows, 24);
    EXPECT_EQ(m->image.at<cv::Vec3b>(5, 5), cv::Vec3b(30, 160, 220)); // png keeps every pixel
    EXPECT_TRUE(bitsim::sensors::CameraMessage::parse(message.dump()));

    message["format"] = "gif";
    EXPECT_FALSE(bitsim::sensors::CameraMessage::parse(message));
    message["format"] = "jpeg";
    message["image"] = "bm90IGFuIGltYWdl"; // "not an image"
    EXPECT_FALSE(bitsim::sensors::CameraMessage::parse(message));
    // the frame alone, as before the convention
    EXPECT_FALSE(bitsim::sensors::CameraMessage::parse(encoded));
}
#endif

TEST(TestMqttSensorBackends, MagnetometerBackendKeepsTheLatestField)
{
    using bitsim::sensors::MagnetometerMessage;
    const auto m = MagnetometerMessage::parse(R"({"seq": 1, "t": 0.1, "field": [19.6, -3.2, -44.8]})");
    ASSERT_TRUE(m);
    EXPECT_DOUBLE_EQ(m->field[2], -44.8);
    EXPECT_FALSE(MagnetometerMessage::parse(R"({"seq": 1, "t": 0.1, "field": [19.6, -3.2]})"));
    EXPECT_FALSE(MagnetometerMessage::parse(R"({"field": [19.6, -3.2, -44.8]})")); // no header

    bitsim::sensors::backends::MQTT_MagnetometerBackend backend;
    EXPECT_EQ(backend.n_read_values(), 3u);
    EXPECT_FALSE(backend.receive(R"({"seq": 1, "t": 0.1, "field": [1, 2, "north"]})"));
    EXPECT_TRUE(backend.receive(R"({"seq": 2, "t": 0.2, "field": [19.6, -3.2, -44.8]})"));
    EXPECT_TRUE(backend.is_alive());
    EXPECT_DOUBLE_EQ(backend.last_value_read().field[0], 19.6);
    EXPECT_THROW(backend.read_values(), std::logic_error); // not connected

    EXPECT_EQ(
        bitsim::sensors::backends::MagnetometerBackendBase::create("MQTT")->backend_type_str(),
        "MQTT");
}

TEST(TestMqttSensorBackends, GPSMessagesAreFixesOfNmeaQuality)
{
    using bitsim::sensors::GPSMessage;
    const auto m = GPSMessage::parse(R"({"seq": 812, "t": 81.2, "fix": 2, "lat": 51.477912,
        "lon": -0.001473, "alt": 46.2, "vel": [1.21, 0.88, 0.0], "hdop": 0.9, "sats": 11})");
    ASSERT_TRUE(m);
    EXPECT_EQ(m->quality, GPSMessage::Quality::DIFFERENTIAL);
    EXPECT_DOUBLE_EQ(m->latitude, 51.477912);
    EXPECT_DOUBLE_EQ((*m->velocity)[1], 0.88);
    EXPECT_DOUBLE_EQ(*m->hdop, 0.9);
    EXPECT_EQ(*m->satellites, 11u);
    const auto fix = m->to_fix();
    EXPECT_TRUE(fix.valid);
    EXPECT_DOUBLE_EQ(fix.time, 81.2); // when the receiver measured it
    EXPECT_DOUBLE_EQ(fix.position.longitude, -0.001473);
    EXPECT_DOUBLE_EQ(fix.velocity[0], 1.21);

    // no fix needs no position
    const auto none = GPSMessage::parse(R"({"seq": 813, "t": 81.4, "fix": 0, "sats": 2})");
    ASSERT_TRUE(none);
    EXPECT_FALSE(none->has_fix());
    EXPECT_FALSE(none->to_fix().valid);

    EXPECT_FALSE(GPSMessage::parse(R"({"seq": 1, "t": 0, "fix": 1, "lat": 51.4, "lon": 0.0})"));
    EXPECT_FALSE(GPSMessage::parse(R"({"seq": 1, "t": 0, "fix": 3})"));   // not in the convention
    EXPECT_FALSE(GPSMessage::parse(R"({"seq": 1, "t": 0, "fix": 1.0, "lat": 1, "lon": 1, "alt": 1})"));
    EXPECT_FALSE(GPSMessage::parse(R"({"seq": 1, "t": 0, "fix": 1, "lat": 91, "lon": 0, "alt": 0})"));
    EXPECT_FALSE(GPSMessage::parse(R"({"seq": 1, "t": 0, "fix": 0, "vel": [1, 2]})"));
    EXPECT_FALSE(GPSMessage::parse(R"({"seq": 1, "t": 0, "fix": 0, "sats": -1})"));
    EXPECT_FALSE(GPSMessage::parse(R"({"fix": 0})")); // no header
}

TEST(TestMqttSensorBackends, GPSBackendReportsTheLatestFix)
{
    bitsim::sensors::backends::MQTT_GPSBackend backend;
    EXPECT_EQ(backend.n_read_values(), 7u);
    EXPECT_FALSE(backend.fix().valid);
    EXPECT_TRUE(backend.receive(
        R"({"seq": 1, "t": 10.0, "fix": 1, "lat": 51.5, "lon": -0.1, "alt": 40.0, "vel": [1, 0, 0]})"));
    EXPECT_TRUE(backend.fix().valid);
    EXPECT_DOUBLE_EQ(backend.fix().time, 10.0);
    EXPECT_EQ(backend.fix().values(), (std::vector<real_t>{1.0, 51.5, -0.1, 40.0, 1.0, 0.0, 0.0}));

    // the fix is lost, in a tunnel
    EXPECT_TRUE(backend.receive(R"({"seq": 2, "t": 11.0, "fix": 0})"));
    EXPECT_FALSE(backend.fix().valid);
    EXPECT_FALSE(backend.receive(R"({"seq": 3, "t": 12.0, "fix": 1})"));
    EXPECT_EQ(backend.channel().n_rejected(), 1u);

    backend.load(nlohmann::json::parse(R"({"update_rate": 5, "robot": "odysseus", "device": "gps"})"));
    EXPECT_DOUBLE_EQ(backend.sampling_period(), 0.2);
    EXPECT_EQ(backend.channel().topic(), "odysseus/gps/data");
    EXPECT_EQ(bitsim::sensors::backends::GPSBackendBase::create("MQTT")->backend_type_str(), "MQTT");
}

TEST(TestMqttSensorBackends, BatteryMonitorBackendKeepsTheLatestReading)
{
    bitsim::sensors::backends::MQTT_BatteryMonitorBackend backend;
    EXPECT_EQ(backend.n_read_values(), 4u);
    EXPECT_FALSE(backend.receive(R"({"seq": 1, "t": 0.1, "voltage": 11.6})"));
    EXPECT_TRUE(backend.receive(R"({"seq": 2, "t": 0.2, "voltage": 11.62, "current": 0.84})"));
    EXPECT_TRUE(backend.is_alive());
    EXPECT_DOUBLE_EQ(backend.last_value_read().voltage, 11.62);
    EXPECT_FALSE(backend.last_value_read().state_of_charge);
    EXPECT_THROW(backend.read_values(), std::logic_error); // not connected

    backend.load(nlohmann::json::parse(R"({"robot": "odysseus", "device": "battery"})"));
    EXPECT_EQ(backend.channel().topic(), "odysseus/battery/data");
    EXPECT_EQ(bitsim::sensors::backends::BatteryMonitorBackendBase::create("MQTT")
                  ->backend_type_str(),
              "MQTT");
}

// Talks to a broker on this computer, if there is one
TEST(TestMqttSensorBackends, ReadsTheLatestMessagesFromTheBrokerWithoutWaiting)
{
    MQTT_SensorChannel::Config sonar_config;
    sonar_config.broker = BROKER;
    sonar_config.robot = "bitsim-test";
    sonar_config.device = "sonar";
    auto sonar = std::make_shared<MQTT_UltrasonicBackend>(sonar_config);
    sonar->set_max_distance(4.0);
    bitsim::sensors::UltrasonicSensor sensor(sonar);
    sensor.init();

    MQTT_SensorChannel::Config ir_config = sonar_config;
    ir_config.device = "ir";
    MQTT_InfraredBackend ir(ir_config);
    ir.set_elements({{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}});

    bitsim::network::MqttPublisher sonar_board(BROKER, sonar_config.topic());
    bitsim::network::MqttPublisher ir_board(BROKER, ir_config.topic());
    try
    {
        sonar->connect();
        ir.connect();
        sonar_board.connect();
        ir_board.connect();
    }
    catch (const std::exception &e)
    {
        GTEST_SKIP() << "No MQTT broker at " << BROKER << ": " << e.what();
    }

    // Nothing yet: the path looks clear and the floor white, but not alive
    EXPECT_FALSE(sensor.has_reading());
    EXPECT_DOUBLE_EQ(sonar->read_values().at(0), 4.0);
    EXPECT_EQ(ir.read_values(), (std::vector<real_t>{1.0, 1.0}));
    EXPECT_FALSE(sonar->is_alive());

    for (unsigned i = 1; i <= 5; ++i)
    {
        sonar_board.publish(sonar_message(i, std::to_string(0.1 * i)), 1);
    }
    ir_board.publish(std::string(R"({"seq": 1, "t": 0.1, "values": [0.9, 0.2]})"), 1);

    // The readiness query leaves queued messages for the explicit startup poll.
    EXPECT_FALSE(sensor.has_reading());
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (!sensor.has_reading() && std::chrono::steady_clock::now() < deadline)
    {
        sensor.poll();
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    ASSERT_TRUE(sensor.has_reading());

    // Wait for the messages to arrive, then one read takes all of them
    const auto start = std::chrono::steady_clock::now();
    while (sonar->channel().n_received() < 5 &&
           std::chrono::steady_clock::now() - start < std::chrono::seconds(3))
    {
        sonar->read_values();
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    EXPECT_NEAR(sonar->read_values().at(0), 0.5, 1.0e-12);
    EXPECT_TRUE(sonar->is_alive());
    EXPECT_EQ(sonar->channel().sequence().n_lost(), 0u);

    // no echo reads as nothing in range
    sonar_board.publish(sonar_message(6, "null"), 1);
    const auto again = std::chrono::steady_clock::now();
    while (sonar->channel().n_received() < 6 &&
           std::chrono::steady_clock::now() - again < std::chrono::seconds(3))
    {
        sonar->read_values();
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    EXPECT_DOUBLE_EQ(sonar->read_values().at(0), 4.0);

    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    EXPECT_EQ(ir.read_values(), (std::vector<real_t>{0.9, 0.2}));

    // read_values returns at once when nothing new has arrived
    const auto before = std::chrono::steady_clock::now();
    sonar->read_values();
    EXPECT_LT(std::chrono::steady_clock::now() - before, std::chrono::milliseconds(50));
}
