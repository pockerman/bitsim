\page bitsim_example_hello_world_app Hello world: a robot application

An **application** is the code that decides what the robot does: it looks at the robot, and commands it.
This example writes the smallest one, for a robot that can only talk: `HelloWorldApp` makes it say hello
three times.

An application has no loop of its own, reads no clock, and knows the robot only through an interface. So the
same class runs on any robot that has the interface, simulated or real.

## What it introduces

| Piece | What it is | Here |
| ----- | ---------- | ---- |
| \ref bitsim::runtime::RobotInterfaceBase "RobotInterfaceBase" | the base of the interfaces through which an application sees a robot | `HelloWorldInterfaceBase`, and `HelloWorldRobot`, which implements it |
| \ref bitsim::runtime::RobotApp "RobotApp" | the base class of an application, a template on the robot's interface | `HelloWorldApp` |
| \ref bitsim::runtime::Runner "Runner" | the loop that runs an application on a robot | calls `HelloWorldApp` every 0.5 s |
| \ref bitsim::runtime::SimulationClock "SimulationClock" | the time of a simulation, which does not wait for real time to pass | steps of 0.1 s |

## Writing an application

**1. The interface.** It says what an application can do with the robot. This robot can say something, and
tell how many times it has:

```cpp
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
```

**2. The robot.** It implements the interface. `sensors()` and `stop()` come from `RobotInterfaceBase`: every
robot has them.

```cpp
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
```

**3. The application.** It is a `RobotApp` for that interface. `step()` is one decision: it looks at the robot,
commands it, and returns. It must not loop or sleep.

```cpp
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
```

**4. Running it.** A `Runner` has the loop. It calls `step()` every control period until the application is
done, and then stops the robot:

```cpp
HelloWorldRobot robot;
// Waiting steps the simulation. Nothing of this robot changes with time, so a step does nothing
SimulationClock clock(SIMULATION_STEP, [](real_t) {});
Runner<HelloWorldInterfaceBase> runner(clock, robot);

HelloWorldApp app;
runner.run(app, {TIME_LIMIT});
```

The functions of an application:

| Function | Required | Called |
| -------- | -------- | ------ |
| `control_period()` | yes | by the runner, to know how often to call `step()` |
| `step(t, robot)` | yes | every control period |
| `setup(robot)` | no | once, before the first step |
| `on_sensors(read, t)` | no | when sensors of the robot have been read |
| `done()` | no | to know whether to end. If left out, the application runs until its time is up |
| `teardown(robot)` | no | once, at the end. If left out, it stops the robot |

## How to run

```
./hello_world_app
```

The output:

```
App, at 0 s: times the robot has spoken: 0
Robot: Hello world
App, at 0.5 s: times the robot has spoken: 1
Robot: Hello world
App, at 1 s: times the robot has spoken: 2
Robot: Hello world
App, at 1.5 s: times the robot has spoken: 3
Robot: stopped
```

At each step the application asks the robot how many times it has spoken, and decides. After the third
time it is done, and commands nothing more; the runner ends the run and stops the robot.

## Summary

- The interface says what an application can see and command. Each kind of robot has its own.
- The application derives from `RobotApp` of that interface, and only decides.
- The `Runner` has the loop, the clock and the robot.

_bitsim_ has the interface of a differential drive robot, `DiffDriveInterfaceBase`, with an odometry and a
velocity command, and `DiffDriveApp` is `RobotApp<DiffDriveInterfaceBase>`.
\ref bitsim_example_first_robot_app runs one on a robot simulated by Chrono.

## The code

\include hello_world_app.cpp
