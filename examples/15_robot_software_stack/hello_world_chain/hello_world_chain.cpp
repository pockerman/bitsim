// A chain of topics: how long data takes from a sensor to the motor, and how old it is there.
//
// A sensor publishes a reading on /reading every 10 ms. A controller passes the newest one on, on
// /command, and a motor, woken by each command, acts on it. Their jobs need the core for 1, 2 and
// 1 ms, and a message takes 1 ms to arrive. The chain /reading -> /command measures two things:
//
// - the end-to-end latency of a reading: until the first command that acts on it, or on a newer
// one;
// - the data age of a command: how old the reading behind it is when the motor reads the command.
//
// The same tasks run three times, and only the release of the controller changes:
//
// 1. every 20 ms, together with the sensor: it reads before the new reading arrives. Latency up to
//    24 ms, age 14 ms.
// 2. every 20 ms, 2 ms after the sensor: the new reading is there. Latency up to 15 ms, age 5 ms.
// 3. by each reading. Latency and age 5 ms.
//
// Usage: hello_world_chain

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/chain_config.h"
#include "bitsim/runtime/execution_time_models.h"
#include "bitsim/runtime/message.h"
#include "bitsim/runtime/process_config.h"
#include "bitsim/runtime/stack_report.h"
#include "bitsim/runtime/stack_simulation.h"
#include "bitsim/runtime/task_base.h"
#include "bitsim/runtime/task_config.h"
#include "bitsim/runtime/task_context_base.h"
#include "bitsim/runtime/topic_config.h"
#include "bitsim/runtime/topic_endpoints.h"

#include <iostream>
#include <memory>
#include <string>

namespace
{

using namespace bitsim;
using namespace bitsim::runtime;

const std::string READING_TOPIC = "/reading";
const std::string COMMAND_TOPIC = "/command";
const std::string CHAIN = "sensor_to_motor";

constexpr real_t SENSOR_PERIOD = 0.01;         // [s]
constexpr real_t CONTROLLER_PERIOD = 0.02;     // in the first two runs [s]
constexpr real_t CONTROLLER_OFFSET = 0.002;    // in the second run [s]
constexpr real_t SENSOR_EXECUTION = 0.001;     // [s]
constexpr real_t CONTROLLER_EXECUTION = 0.002; // [s]
constexpr real_t MOTOR_EXECUTION = 0.001;      // [s]
constexpr real_t MESSAGE_LATENCY = 0.001;      // from a process to another on the core [s]
constexpr real_t DURATION = 0.059;             // six readings [s]

// Along the chain, so that the sensor never waits
constexpr int_t SENSOR_PRIORITY = 30;
constexpr int_t CONTROLLER_PRIORITY = 20;
constexpr int_t MOTOR_PRIORITY = 10;

real_t to_ms(real_t seconds) { return 1000.0 * seconds; }

// Publishes a reading per job, numbered
class SensorTask final : public TaskBase
{
  public:
    void setup(TaskContextBase &context) override;
    void run(TaskContextBase &context) override;

  private:
    Publisher<std::string> reading_;
};

void SensorTask::setup(TaskContextBase &context)
{
    reading_ = context.advertise<std::string>(READING_TOPIC);
}

void SensorTask::run(TaskContextBase &context)
{
    context.publish(reading_, "hello " + std::to_string(context.job()));
}

// Passes the newest reading on as a command
class ControllerTask final : public TaskBase
{
  public:
    void setup(TaskContextBase &context) override;
    void run(TaskContextBase &context) override;

  private:
    Subscription<std::string> reading_;
    Publisher<std::string> command_;
};

void ControllerTask::setup(TaskContextBase &context)
{
    reading_ = context.subscribe<std::string>(READING_TOPIC);
    command_ = context.advertise<std::string>(COMMAND_TOPIC);
}

void ControllerTask::run(TaskContextBase &context)
{
    if (const auto reading = context.latest(reading_))
    {
        context.publish(command_, reading->value());
    }
}

// The end of the chain: acts on each command
class MotorTask final : public TaskBase
{
  public:
    void setup(TaskContextBase &context) override;
    void run(TaskContextBase &context) override;

  private:
    Subscription<std::string> command_;
};

void MotorTask::setup(TaskContextBase &context)
{
    command_ = context.subscribe<std::string>(COMMAND_TOPIC);
}

void MotorTask::run(TaskContextBase &context)
{
    if (const auto command = context.latest(command_))
    {
        std::cout << to_ms(context.now()) << " ms: the motor acts on '" << command->value()
                  << "'\n";
    }
}

TopicConfig make_topic(const std::string &name)
{
    TopicConfig topic;
    topic.name = name;
    topic.same_core_latency = MESSAGE_LATENCY;
    return topic;
}

// A real-time process on core0 for the task of the same name
ProcessConfig make_process(const std::string &name, int_t priority)
{
    ProcessConfig process;
    process.name = name;
    process.core = "core0";
    process.policy = SchedulingPolicy::FIFO;
    process.priority = priority;
    return process;
}

// A task released every period, from the offset on [s]
TaskConfig make_periodic_task(const std::string &name, real_t execution, real_t period,
                              real_t offset = 0.0)
{
    TaskConfig task;
    task.name = name;
    task.process = name;
    task.period = period;
    task.offset = offset;
    task.execution = std::make_shared<ConstantExecutionTime>(execution);
    return task;
}

// A task released by each message on a topic
TaskConfig make_triggered_task(const std::string &name, real_t execution, const std::string &topic)
{
    TaskConfig task;
    task.name = name;
    task.process = name;
    task.triggers = {topic};
    task.execution = std::make_shared<ConstantExecutionTime>(execution);
    return task;
}

// The path the data takes: its topics, in order
ChainConfig make_chain()
{
    ChainConfig chain;
    chain.name = CHAIN;
    chain.topics = {READING_TOPIC, COMMAND_TOPIC};
    return chain;
}

void print_report(const StackReport &report)
{
    for (const std::string name : {"sensor", "controller", "motor"})
    {
        std::cout << name << ": R = " << to_ms(report.task(name).max_response()) << " ms\n";
    }
    const ChainStats &chain = report.chain(CHAIN);
    std::cout << "end-to-end latency: mean " << to_ms(chain.mean_latency()) << ", max "
              << to_ms(chain.max_latency()) << " ms\n"
              << "data age: mean " << to_ms(chain.mean_age()) << ", max " << to_ms(chain.max_age())
              << " ms\n";

    // A column per millisecond, from the third reading
    std::cout << report.chart({"sensor", "controller", "motor"}, 0.02, 0.05, 0.001) << "\n";
}

// Run the stack with the controller released as its configuration says, and print what happened
void run_with_controller(const std::string &title, const TaskConfig &controller)
{
    StackSimulation sim;
    sim.add_core({"core0"})
        .add_topic(make_topic(READING_TOPIC))
        .add_topic(make_topic(COMMAND_TOPIC))
        .add_process(make_process("sensor", SENSOR_PRIORITY))
        .add_process(make_process("controller", CONTROLLER_PRIORITY))
        .add_process(make_process("motor", MOTOR_PRIORITY))
        .add_task(make_periodic_task("sensor", SENSOR_EXECUTION, SENSOR_PERIOD),
                  std::make_shared<SensorTask>())
        .add_task(controller, std::make_shared<ControllerTask>())
        .add_task(make_triggered_task("motor", MOTOR_EXECUTION, COMMAND_TOPIC),
                  std::make_shared<MotorTask>())
        .add_chain(make_chain());

    std::cout << title << "\n";
    sim.run_until(DURATION);
    print_report(sim.report());
}

} // namespace

int main()
{
    run_with_controller("1. The controller every 20 ms, with the sensor",
                        make_periodic_task("controller", CONTROLLER_EXECUTION, CONTROLLER_PERIOD));
    run_with_controller("2. The controller every 20 ms, 2 ms after the sensor",
                        make_periodic_task("controller", CONTROLLER_EXECUTION, CONTROLLER_PERIOD,
                                           CONTROLLER_OFFSET));
    run_with_controller("3. The controller woken by each reading",
                        make_triggered_task("controller", CONTROLLER_EXECUTION, READING_TOPIC));
    return 0;
}
