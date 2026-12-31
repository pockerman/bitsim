// The two executors of a process: one thread for all its tasks, or a thread for each.
//
// The two tasks of hello_world_task, now in one process. HelloWorldTask needs the core for 10 ms,
// and the urgent task, released 4 ms after it, for 4 ms, with a deadline of 6 ms. The same tasks
// run under each executor:
//
// 1. SINGLE_THREADED: one job at a time, so the urgent job waits for the hello world job to finish.
//    It responds in 10 ms and misses its deadline.
// 2. THREAD_PER_TASK: the urgent task's thread has a higher priority and preempts the hello world
//    job. It responds in 4 ms, and the hello world job in 14 ms instead of 10.
//
// Usage: hello_world_executors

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

constexpr real_t PERIOD = 0.5;             // T of both tasks [s]
constexpr real_t HELLO_EXECUTION = 0.01;   // C of the hello world task [s]
constexpr real_t HELLO_DEADLINE = 0.02;    // D of the hello world task [s]
constexpr real_t URGENT_EXECUTION = 0.004; // C of the urgent task [s]
constexpr real_t URGENT_DEADLINE = 0.006;  // D of the urgent task [s]
constexpr real_t URGENT_OFFSET = 0.004;    // the urgent job is released this long after hello's [s]
constexpr real_t DURATION = 0.9;           // two jobs of each task [s]

constexpr int_t PROCESS_PRIORITY = 10;
constexpr int_t URGENT_PRIORITY = 20;
constexpr int_t SAME_AS_PROCESS = 0; // the task has no priority of its own

// The tasks' code: each says when its job starts
class HelloWorldTask final : public TaskBase
{
  public:
    void run(TaskContextBase &context) override;
};

void HelloWorldTask::run(TaskContextBase &context)
{
    std::cout << "Hello world from job " << context.job() << " at " << context.now() << " s\n";
}

class UrgentTask final : public TaskBase
{
  public:
    void run(TaskContextBase &context) override;
};

void UrgentTask::run(TaskContextBase &context)
{
    std::cout << "Urgent work from job " << context.job() << " at " << context.now() << " s\n";
}

// The one process, real time on core0. Only its executor changes between the runs
ProcessConfig make_process(Executor executor)
{
    ProcessConfig process;
    process.name = "hello_process";
    process.core = "core0";
    process.executor = executor;
    process.policy = SchedulingPolicy::FIFO;
    process.priority = PROCESS_PRIORITY;
    return process;
}

// A periodic task of the process: its execution time and deadline [s]
TaskConfig make_task(const std::string &name, real_t execution, real_t deadline)
{
    TaskConfig task;
    task.name = name;
    task.process = "hello_process";
    task.period = PERIOD;
    task.deadline = deadline;
    task.execution = std::make_shared<ConstantExecutionTime>(execution);
    return task;
}

void print_stats(const TaskStats &stats, const std::string &name)
{
    std::cout << name << ": R = " << 1000.0 * stats.max_response()
              << " ms, deadlines missed: " << stats.n_deadline_misses << " of " << stats.n_finished
              << "\n";
}

// Run the two tasks under an executor, and print what happened
void run_with_executor(const std::string &title, Executor executor, int_t urgent_priority)
{
    const TaskConfig hello = make_task("hello_world", HELLO_EXECUTION, HELLO_DEADLINE);
    TaskConfig urgent = make_task("urgent", URGENT_EXECUTION, URGENT_DEADLINE);
    urgent.offset = URGENT_OFFSET;
    urgent.priority = urgent_priority;

    StackSimulation sim;
    sim.add_core({"core0"})
        .add_process(make_process(executor))
        .add_task(hello, std::make_shared<HelloWorldTask>())
        .add_task(urgent, std::make_shared<UrgentTask>());

    std::cout << title << "\n";
    sim.run_until(DURATION);

    const StackReport report = sim.report();
    print_stats(report.task("hello_world"), "hello_world");
    print_stats(report.task("urgent"), "urgent");

    // The second job of each task, a column per millisecond
    std::cout << report.chart({"urgent", "hello_world"}, 0.5, 0.52, 0.001) << "\n";
}

} // namespace

int main()
{
    // One thread has one priority, the process's: a task cannot have its own
    run_with_executor("SINGLE_THREADED", Executor::SINGLE_THREADED, SAME_AS_PROCESS);
    run_with_executor("THREAD_PER_TASK", Executor::THREAD_PER_TASK, URGENT_PRIORITY);
    return 0;
}
