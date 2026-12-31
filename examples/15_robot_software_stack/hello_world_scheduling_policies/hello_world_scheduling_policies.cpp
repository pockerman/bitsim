// The scheduling policies of a core: which of two ready threads runs.
//
// Two hello world tasks, each in a process of its own, share one core. Each needs it for 12 ms, so
// the core is busy for 24 ms whatever the policy: the policy decides who waits. The same two tasks
// run five times:
//
// 1. FIFO, equal priorities: the first one ready runs until it finishes.
// 2. ROUND_ROBIN, equal priorities: they take turns, a slice of 3 ms each.
// 3. NORMAL, equal nice values: they share the core equally.
// 4. NORMAL, the second at nice 5: it gets the smaller share.
// 5. The first NORMAL, the second FIFO and released 4 ms later: real time preempts NORMAL.
//
// Usage: hello_world_scheduling_policies

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/core_config.h"
#include "bitsim/runtime/execution_time_models.h"
#include "bitsim/runtime/process_config.h"
#include "bitsim/runtime/stack_report.h"
#include "bitsim/runtime/stack_simulation.h"
#include "bitsim/runtime/task_base.h"
#include "bitsim/runtime/task_config.h"
#include "bitsim/runtime/task_context_base.h"

#include <iostream>
#include <memory>
#include <string>

namespace
{

using namespace bitsim;
using namespace bitsim::runtime;

constexpr real_t PERIOD = 0.5;              // T of both tasks [s]
constexpr real_t EXECUTION = 0.012;         // C of both tasks [s]
constexpr real_t DURATION = 0.4;            // one job of each task [s]
constexpr real_t ROUND_ROBIN_SLICE = 0.003; // Linux's 100 ms is longer than a job [s]
constexpr real_t LATER = 0.004;             // the second task's release in the last run [s]

constexpr int_t PRIORITY = 10;
constexpr int_t LOWER_SHARE = 5; // a nice value: the higher, the smaller the share

// The task's code: it says when its job starts
class HelloWorldTask final : public TaskBase
{
  public:
    explicit HelloWorldTask(const std::string &name);
    void run(TaskContextBase &context) override;

  private:
    std::string name_;
};

HelloWorldTask::HelloWorldTask(const std::string &name) : name_(name) {}

void HelloWorldTask::run(TaskContextBase &context)
{
    std::cout << "Hello world from " << name_ << " at " << 1000.0 * context.now() << " ms\n";
}

// A process on core0 of a real-time policy, FIFO or ROUND_ROBIN
ProcessConfig make_real_time(const std::string &name, SchedulingPolicy policy)
{
    ProcessConfig process;
    process.name = name;
    process.core = "core0";
    process.policy = policy;
    process.priority = PRIORITY;
    return process;
}

// A process on core0 of the NORMAL policy, which has a nice value and no priority
ProcessConfig make_normal(const std::string &name, int_t nice = 0)
{
    ProcessConfig process;
    process.name = name;
    process.core = "core0";
    process.policy = SchedulingPolicy::NORMAL;
    process.nice = nice;
    return process;
}

// The one task of a process, with the process's name, first released at the offset [s]
TaskConfig make_task(const std::string &process, real_t offset)
{
    TaskConfig task;
    task.name = process;
    task.process = process;
    task.period = PERIOD;
    task.offset = offset;
    task.execution = std::make_shared<ConstantExecutionTime>(EXECUTION);
    return task;
}

void print_response(const StackReport &report, const std::string &name)
{
    std::cout << name << ": R = " << 1000.0 * report.task(name).max_response() << " ms\n";
}

// Run a hello world task in each process, the second released at the offset [s], and print what
// happened
void run_with_policies(const std::string &title, const ProcessConfig &first,
                       const ProcessConfig &second, real_t second_offset = 0.0)
{
    CoreConfig core;
    core.name = "core0";
    core.round_robin_slice = ROUND_ROBIN_SLICE;

    StackSimulation sim;
    sim.add_core(core)
        .add_process(first)
        .add_process(second)
        .add_task(make_task(first.name, 0.0), std::make_shared<HelloWorldTask>(first.name))
        .add_task(make_task(second.name, second_offset),
                  std::make_shared<HelloWorldTask>(second.name));

    std::cout << title << "\n";
    sim.run_until(DURATION);

    const StackReport report = sim.report();
    print_response(report, first.name);
    print_response(report, second.name);

    // A column per millisecond
    std::cout << report.chart({first.name, second.name}, 0.0, 0.03, 0.001) << "\n";
}

} // namespace

int main()
{
    run_with_policies("1. FIFO, equal priorities",
                      make_real_time("hello_a", SchedulingPolicy::FIFO),
                      make_real_time("hello_b", SchedulingPolicy::FIFO));
    run_with_policies("2. ROUND_ROBIN, equal priorities",
                      make_real_time("hello_a", SchedulingPolicy::ROUND_ROBIN),
                      make_real_time("hello_b", SchedulingPolicy::ROUND_ROBIN));
    run_with_policies("3. NORMAL, equal nice values", make_normal("hello_a"),
                      make_normal("hello_b"));
    run_with_policies("4. NORMAL, hello_b at nice 5", make_normal("hello_a"),
                      make_normal("hello_b", LOWER_SHARE));
    run_with_policies("5. hello_a NORMAL, hello_b FIFO and 4 ms later", make_normal("hello_a"),
                      make_real_time("hello_b", SchedulingPolicy::FIFO), LATER);
    return 0;
}
