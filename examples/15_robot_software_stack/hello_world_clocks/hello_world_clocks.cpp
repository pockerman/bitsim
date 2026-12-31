// Clocks that disagree, and how to synchronise them.
//
// A talker sends a message every second to a listener in another process, and every message takes
// 2 ms. The listener works out how old each message is as a real one would: its own clock minus the
// message's stamp, which the talker's clock gave. The listener's clock is perfect, the talker's is
// not. Six runs of 5 s:
//
// 1. The talker's clock is perfect: the listener computes the true 2 ms.
// 2. It is 20 ms behind: 22 ms, every time.
// 3. It is 20 ms behind and runs 1000 ppm slow: the error grows by 1 ms every second.
// 4. As 3, and NTP steps the clock every second: the error stays below 1 ms.
// 5. As 4, and NTP corrects the clock's rate too: the error goes away.
// 6. As 5, but the request of NTP takes 6 ms and its answer 2 ms: an error of 2 ms stays.
//
// No task takes time on its core, so that only the clocks and the messages matter.
//
// Usage: hello_world_clocks

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/clock/process_clock.h"
#include "bitsim/runtime/clock/tasks/clock_sync_client_task.h"
#include "bitsim/runtime/clock/tasks/clock_sync_request_task.h"
#include "bitsim/runtime/clock/tasks/clock_sync_server_task.h"
#include "bitsim/runtime/message.h"
#include "bitsim/runtime/process_config.h"
#include "bitsim/runtime/stack_simulation.h"
#include "bitsim/runtime/task_base.h"
#include "bitsim/runtime/task_config.h"
#include "bitsim/runtime/task_context_base.h"
#include "bitsim/runtime/topic_config.h"
#include "bitsim/runtime/topic_endpoints.h"

#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

namespace
{

using namespace bitsim;
using namespace bitsim::runtime;

const std::string HELLO_TOPIC = "/hello";
const std::string REQUEST_TOPIC = "/sync/request";
const std::string RESPONSE_TOPIC = "/sync/response";

constexpr real_t PERIOD = 1.0;                 // of the talker and of NTP [s]
constexpr real_t TALKER_OFFSET = 0.5;          // the talker sends between two rounds of NTP [s]
constexpr real_t SYNC_OFFSET = 1.0;            // the first round of NTP [s]
constexpr real_t DURATION = 5.0;               // five messages [s]
constexpr real_t MESSAGE_LATENCY = 0.002;      // [s]
constexpr real_t SLOW_REQUEST_LATENCY = 0.006; // in the last run [s]

constexpr real_t CLOCK_OFFSET = -0.02;      // the talker's clock is behind [s]
constexpr real_t CLOCK_DRIFT_PPM = -1000.0; // and slow; a real one drifts by tens to hundreds

// Greets once per job. Its process's clock stamps the message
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
    context.publish(hello_, std::string("Hello world"));
}

// Works out the age of each message when it reads it
class ListenerTask final : public TaskBase
{
  public:
    void setup(TaskContextBase &context) override;
    void run(TaskContextBase &context) override;

    // By the stamp, all that a real listener has [s]
    const std::vector<real_t> &computed_ages() const { return computed_ages_; }

    // By the true time the message was produced, which only a simulation knows [s]
    const std::vector<real_t> &true_ages() const { return true_ages_; }

  private:
    Subscription<std::string> hello_;
    std::vector<real_t> computed_ages_;
    std::vector<real_t> true_ages_;
};

void ListenerTask::setup(TaskContextBase &context)
{
    hello_ = context.subscribe<std::string>(HELLO_TOPIC);
}

void ListenerTask::run(TaskContextBase &context)
{
    for (const auto &message : context.take(hello_))
    {
        computed_ages_.push_back(context.now() - message.stamp);
        true_ages_.push_back(context.now() - message.origin);
    }
}

TopicConfig make_topic(const std::string &name, real_t latency)
{
    TopicConfig topic;
    topic.name = name;
    topic.other_core_latency = latency;
    return topic;
}

ProcessConfig make_process(const std::string &name, const std::string &core,
                           const ClockConfig &clock = {})
{
    ProcessConfig process;
    process.name = name;
    process.core = core;
    process.clock = clock;
    return process;
}

// A task released every second of its process's clock, from the offset on [s]
TaskConfig make_periodic_task(const std::string &name, const std::string &process, real_t offset)
{
    TaskConfig task;
    task.name = name;
    task.process = process;
    task.period = PERIOD;
    task.offset = offset;
    return task;
}

// A task released by each message on a topic
TaskConfig make_triggered_task(const std::string &name, const std::string &process,
                               const std::string &topic)
{
    TaskConfig task;
    task.name = name;
    task.process = process;
    task.triggers = {topic};
    return task;
}

// The talker, with the clock it is given, and the listener, with a perfect one
void add_talker_and_listener(StackSimulation &sim, const ClockConfig &talker_clock,
                             const std::shared_ptr<ListenerTask> &listener)
{
    sim.add_cores({"core0", "core1"})
        .add_topic(make_topic(HELLO_TOPIC, MESSAGE_LATENCY))
        .add_process(make_process("talker", "core0", talker_clock))
        .add_process(make_process("listener", "core1"))
        .add_task(make_periodic_task("talker", "talker", TALKER_OFFSET),
                  std::make_shared<TalkerTask>())
        .add_task(make_triggered_task("listener", "listener", HELLO_TOPIC), listener);
}

// NTP over two topics: the talker's process asks the listener's for the time, and the client
// corrects the talker's clock
void add_clock_sync(StackSimulation &sim, real_t request_latency,
                    const std::shared_ptr<ClockSyncClientTask> &client)
{
    sim.add_topic(make_topic(REQUEST_TOPIC, request_latency))
        .add_topic(make_topic(RESPONSE_TOPIC, MESSAGE_LATENCY))
        .add_task(
            make_periodic_task("sync_timer", "talker", SYNC_OFFSET),
            std::make_shared<ClockSyncRequestTask>(ClockSyncRequestConfig{REQUEST_TOPIC, "talker"}))
        .add_task(make_triggered_task("sync_server", "listener", REQUEST_TOPIC),
                  std::make_shared<ClockSyncServerTask>(REQUEST_TOPIC, RESPONSE_TOPIC))
        .add_task(make_triggered_task("sync_client", "talker", RESPONSE_TOPIC), client);
}

// Times in milliseconds, to a tenth
void print_times(const std::string &label, const std::vector<real_t> &times)
{
    std::cout << label << std::fixed << std::setprecision(1);
    for (const auto time : times)
    {
        // Adding 0 turns a -0 into a 0
        std::cout << std::setw(6) << std::round(1.0e4 * time) / 10.0 + 0.0;
    }
    std::cout << "\n";
}

void print_ages(const ListenerTask &listener)
{
    print_times("  true age [ms]:       ", listener.true_ages());
    print_times("  computed age [ms]:   ", listener.computed_ages());
}

// Run the talker with a clock that nothing corrects
void run_with_clock(const std::string &title, const ClockConfig &talker_clock)
{
    auto listener = std::make_shared<ListenerTask>();
    StackSimulation sim;
    add_talker_and_listener(sim, talker_clock, listener);
    sim.run_until(DURATION);

    std::cout << title << "\n";
    print_ages(*listener);
}

// Run the talker with the clock of the third run, corrected by NTP
void run_with_sync(const std::string &title, bool correct_rate, real_t request_latency)
{
    auto listener = std::make_shared<ListenerTask>();
    auto client = std::make_shared<ClockSyncClientTask>(
        ClockSyncClientConfig{RESPONSE_TOPIC, "talker", correct_rate});
    StackSimulation sim;
    add_talker_and_listener(sim, {CLOCK_OFFSET, CLOCK_DRIFT_PPM}, listener);
    add_clock_sync(sim, request_latency, client);
    sim.run_until(DURATION);

    std::vector<real_t> offsets;
    for (const auto &measurement : client->measurements())
    {
        offsets.push_back(measurement.offset);
    }
    std::cout << title << "\n";
    print_ages(*listener);
    print_times("  offset by NTP [ms]:     ", offsets);
}

} // namespace

int main()
{
    run_with_clock("1. A perfect clock", {});
    run_with_clock("2. 20 ms behind", {CLOCK_OFFSET});
    run_with_clock("3. 20 ms behind, 1000 ppm slow", {CLOCK_OFFSET, CLOCK_DRIFT_PPM});
    run_with_sync("4. As 3, NTP steps the clock", false, MESSAGE_LATENCY);
    run_with_sync("5. As 4, NTP corrects its rate too", true, MESSAGE_LATENCY);
    run_with_sync("6. As 5, the request takes 6 ms, the answer 2", true, SLOW_REQUEST_LATENCY);
    return 0;
}
