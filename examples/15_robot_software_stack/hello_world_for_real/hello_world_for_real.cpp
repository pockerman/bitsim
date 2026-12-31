// The same stack file simulated, and run for real.
//
// A talker says hello every 20 ms, in a process of its own. A listener in another process is woken
// by each message and computes for a while. The stack file guesses that this takes 1 ms. Four runs:
//
// 1. simulated, by a StackSimulation, with the guess;
// 2. for real, by a StackRunner: each task on a thread of this program;
// 3. for real, by a StackLauncher: each process of the stack as a process of the computer;
// 4. simulated again, with the times that run 2 measured.
//
// Runs 2 and 3 depend on the computer, and change from run to run. The trace of each run goes to a
// CSV file, which plot_traces.py draws as Gantt charts.
//
// Usage: hello_world_for_real

#include "bitsim/bitsim_types.h"
#include "bitsim/extern/nlohmann/json/json.hpp"
#include "bitsim/maths/math_utils.h"
#include "bitsim/runtime/message_registry.h"
#include "bitsim/runtime/stack_context.h"
#include "bitsim/runtime/stack_launcher.h"
#include "bitsim/runtime/stack_report.h"
#include "bitsim/runtime/stack_runner.h"
#include "bitsim/runtime/stack_simulation.h"
#include "bitsim/runtime/task_base.h"
#include "bitsim/runtime/task_context_base.h"
#include "bitsim/runtime/task_registry.h"
#include "bitsim/runtime/topic_endpoints.h"

#include <cmath>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>

namespace
{

using namespace bitsim;
using namespace bitsim::runtime;
using json = nlohmann::json;

const std::string STACK_FILE = "hello_world_for_real.json";
const std::string HELLO_TOPIC = "/hello";

constexpr real_t DURATION = 2.0;   // of each run [s]
constexpr uint_t N_TERMS = 200000; // how much the listener computes for each message

// The message. To go from one process to another it is written as JSON and read back
struct Hello
{
    std::string text;

    json to_json() const { return {{"text", text}}; }
    static Hello from_json(const json &value) { return {value.at("text").get<std::string>()}; }
};

class TalkerTask final : public TaskBase
{
  public:
    void setup(TaskContextBase &context) override;
    void run(TaskContextBase &context) override;

  private:
    Publisher<Hello> hello_;
};

void TalkerTask::setup(TaskContextBase &context) { hello_ = context.advertise<Hello>(HELLO_TOPIC); }

void TalkerTask::run(TaskContextBase &context) { context.publish(hello_, Hello{"Hello world"}); }

// Computes for each message: a sum that stands for the work of a real task
class ListenerTask final : public TaskBase
{
  public:
    void setup(TaskContextBase &context) override;
    void run(TaskContextBase &context) override;

  private:
    Subscription<Hello> hello_;
    real_t sum_{0.0};
};

void ListenerTask::setup(TaskContextBase &context)
{
    hello_ = context.subscribe<Hello>(HELLO_TOPIC);
}

void ListenerTask::run(TaskContextBase &context)
{
    if (!context.latest(hello_))
    {
        return;
    }
    for (uint_t i = 0; i < N_TERMS; ++i)
    {
        sum_ += std::sin(0.001 * static_cast<real_t>(i));
    }
}

template <typename Task> std::shared_ptr<TaskBase> build_task(const json &, const StackContext &)
{
    return std::make_shared<Task>();
}

// What the stack file names, and what crosses from one process to another
void register_types()
{
    TaskRegistry::register_type("talker", {build_task<TalkerTask>, {}});
    TaskRegistry::register_type("listener", {build_task<ListenerTask>, {}});
    MessageRegistry::register_type<Hello>("hello");
}

json read_stack(const std::filesystem::path &file)
{
    std::ifstream stream(file);
    if (!stream)
    {
        throw std::runtime_error("cannot read " + file.string());
    }
    return json::parse(stream);
}

// The stack, with the listener's guessed execution time replaced by the times measured [s]
json with_measured_times(json stack, const StackReport &measured)
{
    for (auto &task : stack.at("tasks"))
    {
        if (task.at("name") == "listener")
        {
            task["execution"] = {{"samples", measured.task("listener").execution_times}};
        }
    }
    return stack;
}

void print_header()
{
    std::cout << "The listener, times in ms             jobs   computes: mean   response: max"
                 "   late   latency of /hello: median\n";
}

// Print what the listener did, and write the run's trace to a file
void show_run(const std::string &title, const StackReport &report,
              const std::filesystem::path &trace)
{
    const TaskStats &listener = report.task("listener");
    std::cout << std::left << std::setw(36) << title << std::right << std::fixed
              << std::setprecision(3) << std::setw(6) << listener.n_finished << std::setw(17)
              << 1000.0 * maths::mean(listener.execution_times) << std::setw(16)
              << 1000.0 * listener.max_response() << std::setw(7) << listener.n_deadline_misses
              << std::setw(29) << 1000.0 * report.topic(HELLO_TOPIC).latency_percentile(0.5)
              << "\n";
    report.write_trace(trace);
}

void run_all(const json &stack)
{
    print_header();
    const StackReport guessed =
        StackSimulation::from_json(stack, StackContext{}, StackSimulationOptions{}).run(DURATION);
    show_run("1. simulated, guessed time", guessed, "simulated.csv");

    const auto runner = StackRunner::from_json(stack, StackContext{}, StackRunnerOptions{});
    const StackReport on_threads = runner->run(DURATION);
    show_run("2. for real, on threads", on_threads, "on_threads.csv");

    // Flushed, so that the processes, copies of this one, have nothing left to print
    std::cout << std::flush;
    const StackReport as_processes = StackLauncher::from_json(stack).run(DURATION);
    show_run("3. for real, as processes", as_processes, "as_processes.csv");

    const json measured_stack = with_measured_times(stack, on_threads);
    const StackReport measured =
        StackSimulation::from_json(measured_stack, StackContext{}, StackSimulationOptions{})
            .run(DURATION);
    show_run("4. simulated, times measured in 2", measured, "simulated_measured.csv");
}

} // namespace

int main()
{
    try
    {
        register_types();
        run_all(read_stack(STACK_FILE));
    }
    catch (const std::exception &error)
    {
        std::cerr << error.what() << "\n";
        return 1;
    }
    return 0;
}
