// A task on a simulated core, and what more urgent work does to it.
//
// HelloWorldTask prints a line per job, every 0.5 s. A job needs the core for C = 10 ms, but a more
// urgent task is released at the same moments and holds the core for 4 ms first. So every job
// responds in R = 14 ms. The same stack runs with a deadline of 20 ms, which every job meets, and
// of 10 ms, which every job misses.
//
// Usage: hello_world_task

#include "bitsim/bitsim_types.h"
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

constexpr real_t PERIOD = 0.5;             // T [s]
constexpr real_t HELLO_EXECUTION = 0.01;   // C of the hello world task [s]
constexpr real_t URGENT_EXECUTION = 0.004; // C of the urgent task [s]
constexpr real_t DURATION = 1.9;           // four jobs of each task [s]

// The task's code: what one job does
class HelloWorldTask final : public TaskBase
{
  public:
    void run(TaskContextBase &context) override;
};

void HelloWorldTask::run(TaskContextBase &context)
{
    std::cout << "Hello world from job " << context.job() << " at " << context.now() << " s\n";
}

// More urgent work. It only needs the core, so its code does nothing
class UrgentTask final : public TaskBase
{
  public:
    void run(TaskContextBase &context) override;
};

void UrgentTask::run(TaskContextBase &) {}

// A real-time process on core0: the higher priority gets the core first
ProcessConfig make_process(const std::string &name, int_t priority)
{
    ProcessConfig process;
    process.name = name;
    process.core = "core0";
    process.policy = SchedulingPolicy::FIFO;
    process.priority = priority;
    return process;
}

// A periodic task whose every job needs the core for the execution time [s]
TaskConfig make_task(const std::string &name, const std::string &process, real_t execution)
{
    TaskConfig task;
    task.name = name;
    task.process = process;
    task.period = PERIOD;
    task.execution = std::make_shared<ConstantExecutionTime>(execution);
    return task;
}

// Run the two tasks with a deadline for the hello world task [s], and print what happened
void run_with_deadline(real_t deadline)
{
    TaskConfig hello = make_task("hello_world", "hello_process", HELLO_EXECUTION);
    hello.deadline = deadline;
    const TaskConfig urgent = make_task("urgent", "urgent_process", URGENT_EXECUTION);

    StackSimulation sim;
    sim.add_core({"core0"})
        .add_process(make_process("hello_process", 10))
        .add_process(make_process("urgent_process", 20))
        .add_task(hello, std::make_shared<HelloWorldTask>())
        .add_task(urgent, std::make_shared<UrgentTask>());

    std::cout << "Deadline " << 1000.0 * deadline << " ms\n";
    sim.run_until(DURATION);

    const StackReport report = sim.report();
    const TaskStats &stats = report.task("hello_world");
    std::cout << "R = " << 1000.0 * stats.max_response()
              << " ms, deadlines missed: " << stats.n_deadline_misses << " of " << stats.n_finished
              << "\n";

    // The second job of each task, a column per millisecond
    std::cout << report.chart({"urgent", "hello_world"}, 0.5, 0.52, 0.001) << "\n";
}

} // namespace

int main()
{
    run_with_deadline(0.02);
    run_with_deadline(0.01);
    return 0;
}
