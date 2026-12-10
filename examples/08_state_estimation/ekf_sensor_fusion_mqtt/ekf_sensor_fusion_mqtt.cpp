// Sensor fusion over MQTT with ExtendedKalmanFilter. A Python program, extended_kalman_filter.py,
// simulates a robot that drives a circle and publishes its noisy GPS fixes and its noisy measured
// motion, in the messages of the MQTT convention (doc/mqtt.md). This program reads them from the
// broker, predicts with each motion, corrects with each fix, and publishes the estimate back. The
// filter is the one of the other examples; MQTT only carries the readings in and the estimate out.
//
// Usage: ekf_sensor_fusion_mqtt [BROKER]     (default tcp://localhost:1883)

#include "bitsim/bitsim_config.h"

#ifdef BITSIM_MQTT

#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/dynamics/system_state.h"
#include "bitsim/estimation/extended_kalman_filter.h"
#include "bitsim/geometry/geodetic.h"
#include "bitsim/network/messages.h"
#include "bitsim/network/mqtt_publisher.h"
#include "bitsim/network/mqtt_subscriber.h"
#include "bitsim/sensors/messages/gps.h"
#include "bitsim/utils/unit_converter.h"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

namespace ekf_sensor_fusion_mqtt
{
using bitsim::DynMat;
using bitsim::DynVec;
using bitsim::real_t;
using bitsim::uint_t;

// The robot "odysseus": its GPS receiver, the motion its wheels measure, and the estimate
using bitsim::network::Stream;
const std::string GPS_TOPIC = bitsim::network::topic("odysseus", "gps", Stream::DATA);
const std::string INPUT_TOPIC = bitsim::network::topic("odysseus", "drive", Stream::DATA);
const std::string STATE_TOPIC = bitsim::network::topic("odysseus", "ekf", Stream::DATA);

// Where x = y = 0 is: the Python program puts its fixes around the same place
const bitsim::geometry::Geodetic ORIGIN{51.477928, -0.001545, 46.0};
const real_t DT = 0.1; // [s] between two readings, as in the Python program

// Wait this long for the Python program to start, and stop when it has sent nothing for
// QUIET_TIME
const std::chrono::milliseconds START_TIME(60000);
const std::chrono::milliseconds QUIET_TIME(5000);

// The state is (x, y, yaw, v); the input u = (v, omega). Each step
//   x += v cos(yaw) dt,  y += v sin(yaw) dt,  yaw += omega dt,  v = u_v
// as in the Python program, whose Jacobian this one copies
class MotionModel
{
  public:
    using state_type = bitsim::dynamics::SysState<4>;
    using matrix_type = DynMat<real_t>;
    using input_type = DynVec<real_t>;

    MotionModel()
        : state_({"X", "Y", "YAW", "V"}, 0.0), F_(matrix_type::Identity(4, 4)),
          L_(matrix_type::Identity(4, 4))
    {
    }

    state_type &evaluate(const input_type &u)
    {
        const real_t yaw = state_[2];
        const real_t v = u[0];

        // The Jacobian at the state before the step
        F_.setIdentity();
        F_(0, 2) = -DT * v * std::sin(yaw);
        F_(0, 3) = DT * std::cos(yaw);
        F_(1, 2) = DT * v * std::cos(yaw);
        F_(1, 3) = DT * std::sin(yaw);

        state_[0] += DT * v * std::cos(yaw);
        state_[1] += DT * v * std::sin(yaw);
        state_[2] += DT * u[1];
        state_[3] = v;
        return state_;
    }

    // F, and L = I: the noise Q is added to the state as it is
    const matrix_type &get_matrix(const std::string &name) const
    {
        if (name == "F")
        {
            return F_;
        }
        if (name == "L")
        {
            return L_;
        }
        throw std::invalid_argument("MotionModel has no matrix " + name);
    }

    const state_type &get_state() const { return state_; }
    state_type &get_state() { return state_; }

  private:
    state_type state_;
    matrix_type F_;
    matrix_type L_;
};

// The GPS measures x and y
class GPSModel
{
  public:
    GPSModel() : H_(DynMat<real_t>::Zero(2, 4))
    {
        H_(0, 0) = 1.0;
        H_(1, 1) = 1.0;
    }

    DynVec<real_t> evaluate(const DynVec<real_t> &x) const
    {
        DynVec<real_t> z(2);
        z << x[0], x[1];
        return z;
    }

    const DynMat<real_t> &get_matrix(const std::string &name) const
    {
        if (name != "H")
        {
            throw std::invalid_argument("GPSModel has no matrix " + name);
        }
        return H_;
    }

  private:
    DynMat<real_t> H_;
};

// A GPS fix, as the east and north of ORIGIN [m]; none if it is not a fix
std::optional<std::pair<std::uint64_t, DynVec<real_t>>>
read_gps(const std::optional<std::string> &text, const bitsim::geometry::LocalTangentPlane &plane)
{
    const auto fix = text ? bitsim::sensors::GPSMessage::parse(*text) : std::nullopt;
    if (!fix || !fix->has_fix())
    {
        return std::nullopt;
    }
    const auto enu = plane.to_enu({fix->latitude, fix->longitude, fix->altitude});
    DynVec<real_t> z(2);
    z << enu[0], enu[1];
    return std::make_pair(fix->seq, z);
}

// The speed and the rate of turn the wheels measured, {"seq", "t", "v", "w"}
std::optional<std::pair<std::uint64_t, DynVec<real_t>>>
read_input(const std::optional<std::string> &text)
{
    const auto message = text ? bitsim::network::parse_message(*text) : std::nullopt;
    const auto header = message ? bitsim::network::MessageHeader::read(*message) : std::nullopt;
    if (!header || !message->contains("v") || !message->contains("w") ||
        !message->at("v").is_number() || !message->at("w").is_number())
    {
        return std::nullopt;
    }
    DynVec<real_t> u(2);
    u << message->at("v").get<real_t>(), message->at("w").get<real_t>();
    return std::make_pair(header->seq, u);
}

int run(const std::string &broker)
{
    using bitsim::utils::unit_converter::degrees_to_rad;

    MotionModel motion;
    const GPSModel gps;
    bitsim::estimation::ExtendedKalmanFilter<MotionModel> ekf(motion);

    // The matrices of the Python program
    DynMat<real_t> Q = DynMat<real_t>::Zero(4, 4);
    Q(0, 0) = 0.1 * 0.1;                                 // x [m^2]
    Q(1, 1) = 0.1 * 0.1;                                 // y [m^2]
    Q(2, 2) = degrees_to_rad(1.0) * degrees_to_rad(1.0); // yaw [rad^2]
    Q(3, 3) = 1.0;                                       // v [m^2/s^2]
    const DynMat<real_t> R = DynMat<real_t>::Identity(2, 2);
    ekf.with_matrix("P", DynMat<real_t>::Identity(4, 4)).with_matrix("Q", Q);

    bitsim::network::MqttSubscriber gps_topic(broker, GPS_TOPIC);
    bitsim::network::MqttSubscriber input_topic(broker, INPUT_TOPIC);
    bitsim::network::MqttPublisher state_topic(broker, STATE_TOPIC);
    gps_topic.connect();
    input_topic.connect();
    state_topic.connect();
    std::cout << "Listening on " << broker << " for " << GPS_TOPIC << " and " << INPUT_TOPIC
              << "; the estimate goes to " << STATE_TOPIC << "\n"
              << "Start extended_kalman_filter.py now\n\n"
              << "  step    gps x    gps y   est x [m]  est y [m]  yaw [deg]  v [m/s]\n";

    const bitsim::geometry::LocalTangentPlane plane(ORIGIN);
    uint_t n_steps = 0;
    uint_t n_bad = 0;
    while (true)
    {
        // The Python program publishes a GPS fix, then the motion of the same step, with the
        // same seq
        const auto text = gps_topic.poll(n_steps + n_bad == 0 ? START_TIME : QUIET_TIME);
        if (!text)
        {
            break;
        }
        const auto z = read_gps(text, plane);
        const auto u = read_input(input_topic.poll(std::chrono::milliseconds(1000)));
        if (!z || !u || z->first != u->first)
        {
            ++n_bad;
            continue;
        }

        ekf.predict(u->second);
        ekf.update(gps, z->second, R);
        ++n_steps;

        // The estimate, as the odometry of the convention with the speed
        const auto &state = motion.get_state();
        nlohmann::json estimate{
            {"x", state[0]}, {"y", state[1]}, {"yaw", state[2]}, {"v", state[3]}};
        bitsim::network::MessageHeader{z->first, n_steps * DT, std::nullopt}.write(estimate);
        state_topic.publish(estimate);
        std::cout << std::fixed << std::setprecision(3) << std::setw(6) << n_steps << std::setw(9)
                  << z->second[0] << std::setw(9) << z->second[1] << std::setw(12) << state[0]
                  << std::setw(11) << state[1] << std::setprecision(1) << std::setw(11)
                  << state[2] * 180.0 / bitsim::consts::maths::PI << std::setprecision(3)
                  << std::setw(9) << state[3] << std::endl;
    }

    std::cout << "\nNo GPS reading for " << QUIET_TIME.count() / 1000 << " s: " << n_steps
              << " steps, " << n_bad << " readings that could not be used" << std::endl;
    return n_steps > 0 ? 0 : 1;
}

} // namespace ekf_sensor_fusion_mqtt

int main(int argc, char **argv)
{
    const std::string broker = argc > 1 ? argv[1] : "tcp://localhost:1883";
    try
    {
        return ekf_sensor_fusion_mqtt::run(broker);
    }
    catch (const std::exception &e)
    {
        std::cerr << "ekf_sensor_fusion_mqtt: " << e.what() << std::endl;
        return 1;
    }
}

#else

#include <iostream>

int main()
{
    std::cerr << "This example requires MQTT to be enable. Reconfigure bitsim with ENABLE_MQTT=ON"
              << std::endl;
    return 1;
}

#endif
