// Motors on a battery. A small robot runs its two wheel motors from a 3S lithium polymer pack
// through an H-bridge driver. The pack's voltage sags under the load and falls as it drains, the
// driver loses some of it, and the motors' speed controllers make up for the difference as long
// as they can. The example shows the pack's discharge curve, the motors starting on a full pack,
// how fast they can go as it drains, and what the driver costs.
//
// Usage: battery_powered_motors

#include "bitsim/actuators/backends/sim_dc_motor_backend.h"
#include "bitsim/actuators/battery.h"
#include "bitsim/actuators/h_bridge.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/utils/io/print_utils.h"

#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

namespace battery_powered_motors
{

using bitsim::real_t;
using namespace bitsim::actuators;
using bitsim::actuators::backends::SIM_DCMotorBackend;

const real_t DT = 0.001;    // the step of the simulation [s]
const real_t LOAD = 0.1;    // the load on each wheel [N m]
const real_t TARGET = 25.0; // the speed the wheels are asked for [rad/s], about 240 rpm

// The two wheel motors of the robot, on the battery through the driver
struct Robot
{
    std::shared_ptr<Battery> battery;
    SIM_DCMotorBackend left;
    SIM_DCMotorBackend right;

    Robot(real_t state_of_charge, const HBridgeParameters &driver)
        : battery(std::make_shared<Battery>(BatteryParameters(), state_of_charge))
    {
        for (SIM_DCMotorBackend *motor : {&left, &right})
        {
            motor->connect(battery, driver);
            motor->set_load_torque(LOAD);
        }
    }

    void set_speed(real_t speed)
    {
        left.set_target_speed(speed);
        right.set_target_speed(speed);
    }

    // the motors draw from the battery during the step, then the battery advances
    void step()
    {
        left.step(DT);
        right.step(DT);
        battery->step(DT);
    }

    void run(real_t duration)
    {
        for (int k = 0; k < static_cast<int>(std::lround(duration / DT)); ++k)
        {
            step();
        }
    }
};

void discharge(real_t c_rate)
{
    Battery battery;
    const real_t current = c_rate * battery.parameters().capacity;
    std::cout << "  at " << std::fixed << std::setprecision(0) << c_rate << " C, "
              << std::setprecision(1) << current << " A\n"
              << "    minutes  charge  open circuit [V]  terminals [V]\n";
    int seconds = 0;
    const int every = static_cast<int>(std::lround(600.0 / c_rate));
    while (!battery.is_cut_off())
    {
        if (seconds % every == 0)
        {
            std::cout << std::setw(11) << std::setprecision(1) << seconds / 60.0 << std::setw(7)
                      << std::setprecision(0) << battery.state_of_charge() * 100.0 << "%"
                      << std::setw(18) << std::setprecision(2) << battery.open_circuit_voltage()
                      << std::setw(15) << battery.voltage() << "\n";
        }
        battery.draw(current);
        battery.step(1.0);
        ++seconds;
    }
    std::cout << "    cut off after " << std::setprecision(1) << seconds / 60.0 << " minutes, with "
              << std::setprecision(0) << battery.state_of_charge() * 100.0 << "% left; "
              << std::setprecision(2) << battery.energy_drawn() << " W h drawn\n";
}

void run()
{
    bitsim::utils::io::print_title("1. The discharge curve of a 3S lithium polymer pack, 2200 mAh");
    discharge(1.0);
    std::cout << "\n";
    discharge(4.0);

    bitsim::utils::io::print_title("2. Two wheel motors start on a full pack");
    Robot robot(1.0, HBridgeParameters::tb6612());
    robot.set_speed(TARGET);
    std::cout << std::fixed << "  asked for " << std::setprecision(0) << TARGET
              << " rad/s with a load of " << std::setprecision(1) << LOAD
              << " N m on each, through a TB6612FNG\n"
              << "    time [s]  speed [rad/s]  duty  battery [V]  current [A]\n";
    // closely at the start, where the motors draw most, then more widely
    real_t now = 0.0;
    for (const real_t time : {0.0, 0.05, 0.1, 0.25, 0.5, 1.0, 1.5, 2.0})
    {
        robot.run(time - now);
        now = time;
        std::cout << std::setw(12) << std::setprecision(2) << time << std::setw(15)
                  << robot.left.speed() << std::setw(6) << robot.left.duty() << std::setw(13)
                  << robot.battery->voltage() << std::setw(13) << robot.battery->current() << "\n";
    }

    bitsim::utils::io::print_title("3. As the pack drains");
    std::cout << "  asked for " << std::setprecision(0) << TARGET
              << " rad/s, the wheels reach what the pack lets them\n"
              << "    charge  battery [V]  duty  speed [rad/s]\n";
    for (const real_t charge : {1.0, 0.5, 0.2, 0.05})
    {
        Robot drained(charge, HBridgeParameters::tb6612());
        drained.set_speed(TARGET);
        drained.run(2.0);
        std::cout << std::setw(9) << std::setprecision(0) << charge * 100.0 << "%" << std::setw(13)
                  << std::setprecision(2) << drained.battery->voltage() << std::setw(6)
                  << drained.left.duty() << std::setw(15) << drained.left.speed() << "\n";
    }

    bitsim::utils::io::print_title("4. What the driver costs");
    std::cout << "  at full duty on a full pack\n"
              << "    driver     speed [rad/s]  from the pack [W]  to the motors [W]  efficiency\n";
    const auto compare = [](const std::string &name, const HBridgeParameters &driver)
    {
        Robot flat_out(1.0, driver);
        flat_out.set_speed(100.0); // more than the motors can, so the duty cycle is 1
        flat_out.run(2.0);
        const real_t from_pack = flat_out.battery->voltage() * flat_out.battery->current();
        real_t to_motors = 0.0;
        for (const SIM_DCMotorBackend *motor : {&flat_out.left, &flat_out.right})
        {
            to_motors += motor->voltage() * motor->current();
        }
        std::cout << "    " << std::left << std::setw(11) << name << std::right
                  << std::setprecision(2) << std::setw(13) << flat_out.left.speed() << std::setw(19)
                  << from_pack << std::setw(19) << to_motors << std::setw(11)
                  << std::setprecision(0) << 100.0 * to_motors / from_pack << "%\n";
    };
    compare("TB6612FNG", HBridgeParameters::tb6612());
    compare("L298N", HBridgeParameters::l298n());
}

} // namespace battery_powered_motors

int main()
{
    battery_powered_motors::run();
    return 0;
}
