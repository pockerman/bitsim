// A topic: how to create one, publish on it and subscribe to it.
//
// A talker publishes "Hello world k" on the topic /hello every 10 ms. Two tasks subscribe to it,
// and neither the talker nor the subscribers know of each other, only of the topic:
//
// - the listener is woken by each message, and reads the newest with latest();
// - the logger runs once, at 35 ms, and reads every message that came with take().
//
// A job needs the core for 1 ms, and a message takes 1 ms to arrive. A message leaves when the job
// that publishes it finishes, so the listener has it 2 ms after the talker's release.
//
// Usage: hello_world_topics

#include "bitsim/bitsim_types.h"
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

const std::string HELLO_TOPIC = "/hello";

constexpr real_t EXECUTION = 0.001;       // C of every task [s]
constexpr real_t MESSAGE_LATENCY = 0.001; // from a process to another on the core [s]
constexpr uint_t QUEUE_DEPTH = 10;        // the messages a subscriber queues
constexpr real_t TALKER_PERIOD = 0.01;    // [s]
constexpr real_t LOGGER_PERIOD = 0.04;    // [s]
constexpr real_t LOGGER_OFFSET = 0.035;   // the logger's first release [s]
constexpr real_t DURATION = 0.039;        // four messages [s]

real_t to_ms(real_t seconds) { return 1000.0 * seconds; }

// Publishes: it advertises the topic in setup(), and publishes on it in run()
class TalkerTask final : public TaskBase
{
  public:
    void setup(TaskContextBase &context) override;
    void run(TaskContextBase &context) override;

  private:
    Publisher<std::string> hello_;
};

void TalkerTask::setup(TaskContextBase &context)
{
    hello_ = context.advertise<std::string>(HELLO_TOPIC);
}

void TalkerTask::run(TaskContextBase &context)
{
    const std::string text = "Hello world " + std::to_string(context.job());
    std::cout << to_ms(context.now()) << " ms, talker: publishes '" << text << "'\n";
    context.publish(hello_, text);
}

// Subscribes: it subscribes to the topic in setup(), and reads the newest message in run()
class ListenerTask final : public TaskBase
{
  public:
    void setup(TaskContextBase &context) override;
    void run(TaskContextBase &context) override;

  private:
    Subscription<std::string> hello_;
};

void ListenerTask::setup(TaskContextBase &context)
{
    hello_ = context.subscribe<std::string>(HELLO_TOPIC);
}

void ListenerTask::run(TaskContextBase &context)
{
    if (const auto message = context.latest(hello_))
    {
        std::cout << to_ms(context.now()) << " ms, listener: '" << message->value() << "', stamped "
                  << to_ms(message->stamp) << " ms\n";
    }
}

// Subscribes to the same topic, and reads every message queued since its last job
class LoggerTask final : public TaskBase
{
  public:
    void setup(TaskContextBase &context) override;
    void run(TaskContextBase &context) override;

  private:
    Subscription<std::string> hello_;
};

void LoggerTask::setup(TaskContextBase &context)
{
    hello_ = context.subscribe<std::string>(HELLO_TOPIC);
}

void LoggerTask::run(TaskContextBase &context)
{
    std::cout << to_ms(context.now()) << " ms, logger:";
    for (const auto &message : context.take(hello_))
    {
        std::cout << " '" << message.value() << "'";
    }
    std::cout << "\n";
}

// The topic: its name, the messages a subscriber queues, and the time a message takes
TopicConfig make_topic()
{
    TopicConfig topic;
    topic.name = HELLO_TOPIC;
    topic.depth = QUEUE_DEPTH;
    topic.same_core_latency = MESSAGE_LATENCY;
    return topic;
}

// A process on core0 for the task of the same name
ProcessConfig make_process(const std::string &name)
{
    ProcessConfig process;
    process.name = name;
    process.core = "core0";
    return process;
}

// A task released every period, from the offset on [s]
TaskConfig make_periodic_task(const std::string &name, real_t period, real_t offset = 0.0)
{
    TaskConfig task;
    task.name = name;
    task.process = name;
    task.period = period;
    task.offset = offset;
    task.execution = std::make_shared<ConstantExecutionTime>(EXECUTION);
    return task;
}

// A task released by each message on a topic
TaskConfig make_triggered_task(const std::string &name, const std::string &topic)
{
    TaskConfig task;
    task.name = name;
    task.process = name;
    task.triggers = {topic};
    task.execution = std::make_shared<ConstantExecutionTime>(EXECUTION);
    return task;
}

} // namespace

int main()
{
    StackSimulation sim;
    sim.add_core({"core0"})
        .add_topic(make_topic())
        .add_process(make_process("talker"))
        .add_process(make_process("listener"))
        .add_process(make_process("logger"))
        .add_task(make_periodic_task("talker", TALKER_PERIOD), std::make_shared<TalkerTask>())
        .add_task(make_triggered_task("listener", HELLO_TOPIC), std::make_shared<ListenerTask>())
        .add_task(make_periodic_task("logger", LOGGER_PERIOD, LOGGER_OFFSET),
                  std::make_shared<LoggerTask>());
    sim.run_until(DURATION);

    // A column per millisecond
    std::cout << "\n" << sim.report().chart({"talker", "listener", "logger"}, 0.0, 0.039, 0.001);
    return 0;
}
