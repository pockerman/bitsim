// A robot application: what it is, and how to write one for any kind of robot.
//
// Three classes make it up:
//
// - HelloWorldInterfaceBase says what an application can do with the robot: make it say something,
//   and ask how many times it has;
// - HelloWorldRobot is a robot that can do that;
// - HelloWorldApp is the application, RobotApp<HelloWorldInterfaceBase>: every 0.5 s it makes the
//   robot say hello, until it has done so three times.
//
// The application knows the interface, not the robot. It has no loop and reads no clock: a Runner
// has the loop, and is given the clock and the robot.
//
// Usage: hello_world_app

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/clock/clock.h"
#include "bitsim/runtime/robot_app.h"
#include "bitsim/runtime/robot_interface_base.h"
#include "bitsim/runtime/runner.h"
#include "bitsim/sensors/sensor_manager.h"

#include <iostream>
#include <string>

namespace
{

using namespace bitsim;
using namespace bitsim::runtime;

constexpr real_t CONTROL_PERIOD = 0.5;  // how often the application decides [s]
constexpr uint_t N_GREETINGS = 3;       // when it is done
constexpr real_t SIMULATION_STEP = 0.1; // [s]
constexpr real_t TIME_LIMIT = 10.0;     // [s]

// What an application sees of the robot, and can tell it to do
class HelloWorldInterfaceBase : public RobotInterfaceBase
{
  public:
    // Command the robot to say something
    virtual void say(const std::string &text) = 0;

    // How many times it has said something
    virtual uint_t n_said() const = 0;

  protected:
    HelloWorldInterfaceBase() = default;
};

// A robot that has the interface. It speaks on the terminal; another could have a loudspeaker
class HelloWorldRobot final : public HelloWorldInterfaceBase
{
  public:
    void say(const std::string &text) override;
    uint_t n_said() const override { return n_said_; }

    // What every robot has: its sensors, here none, and a way to stop
    sensors::SensorManager &sensors() override { return sensors_; }
    void stop() override;

  private:
    sensors::SensorManager sensors_;
    uint_t n_said_{0};
};

void HelloWorldRobot::say(const std::string &text)
{
    std::cout << "Robot: " << text << "\n";
    ++n_said_;
}

void HelloWorldRobot::stop() { std::cout << "Robot: stopped\n"; }

// The application: it decides what the robot says, and when it is finished
class HelloWorldApp final : public RobotApp<HelloWorldInterfaceBase>
{
  public:
    // How often step() is called [s]
    real_t control_period() const override { return CONTROL_PERIOD; }

    // Look at the robot, decide, and command it
    void step(real_t t, HelloWorldInterfaceBase &robot) override;

    // Whether the application has finished
    bool done() const override { return done_; }

  private:
    bool done_{false};
};

void HelloWorldApp::step(real_t t, HelloWorldInterfaceBase &robot)
{
    std::cout << "App, at " << t << " s: times the robot has spoken: " << robot.n_said() << "\n";
    if (robot.n_said() == N_GREETINGS)
    {
        done_ = true;
        return;
    }
    robot.say("Hello world");
}

} // namespace

int main()
{
    HelloWorldRobot robot;
    // Waiting steps the simulation. Nothing of this robot changes with time, so a step does nothing
    SimulationClock clock(SIMULATION_STEP, [](real_t) {});
    Runner<HelloWorldInterfaceBase> runner(clock, robot);

    HelloWorldApp app;
    runner.run(app, {TIME_LIMIT});
    return 0;
}
