#include "bitsim/bitsim_config.h"

#ifdef BITSIM_MQTT

#include "bitsim/sensors/backends/mqtt_ultrasound_backend.h"
#include "bitsim/sensors/ultrasonic_sensor.h"
#include "bitsim/utils/io/print_utils.h"

#include <chrono>
#include <iostream>
#include <memory>
#include <thread>

namespace example
{

void run_mqtt()
{
    using namespace bitsim;

    // The sonar called "sonar" on the robot "odysseus", whose readings are on odysseus/sonar/data
    sensors::backends::MQTT_SensorChannel::Config config;
    config.broker = "tcp://localhost:1883";
    config.robot = "odysseus";
    config.device = "sonar";
    config.timeout = 1.0;

    auto sensor_backend = std::make_shared<sensors::backends::MQTT_UltrasonicBackend>(config);
    sensor_backend->set_max_distance(4.0);
    sensor_backend->set_sensor_units("m");
    sensor_backend->connect();
    std::cout << "Reading " << sensor_backend->channel().topic() << std::endl;

    sensors::UltrasonicSensor sensor(sensor_backend, "MyUltrasonicSensor");
    sensor.init();

    // the number of readings shown, and whether the board was alive at the last look
    bitsim::uint_t n_shown = 0;
    bool was_alive = false;
    while (true)
    {
        const auto values = sensor.read_values();
        const auto &channel = sensor_backend->channel();
        const auto &message = sensor_backend->last_value_read();
        if (channel.n_received() > n_shown)
        {
            n_shown = channel.n_received();
            std::cout << "seq " << message.seq << ", board time " << message.t << " s: ";
            if (message.distance)
            {
                std::cout << "echo at " << *message.distance << " m";
            }
            else
            {
                std::cout << "no echo";
            }
            std::cout << ", read as " << values[0] << " " << sensor.sensor_units() << ", "
                      << channel.sequence().n_lost() << " lost so far" << std::endl;
            utils::io::print_time_point(std::cout << "    measured at ", message.source_timestamp)
                << std::endl;
        }
        const bool alive = sensor_backend->is_alive();
        if (was_alive && !alive)
        {
            std::cout << "The board has gone quiet" << std::endl;
        }
        was_alive = alive;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}

} // namespace example

int main()
{
    example::run_mqtt();
    return 0;
}
#endif
