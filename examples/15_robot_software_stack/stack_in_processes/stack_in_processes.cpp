// A stack whose processes are processes.
//
// The stack of simulated_and_real, an IMU driver, an estimator, a planner, a controller and a motor
// driver, with its two processes run as two of the operating system, by a StackLauncher. Four runs:
//
// 1. For real, the messages between the processes over Unix sockets.
// 2. For real, over an MQTT broker, if there is one.
// 3. For real, with a task that crashes: its process ends, and the launcher stops the other.
// 4. Simulated, with the execution times and the latencies measured in run 1.
//
// The simulation is last, as it may leave this program with more threads than one: the tasks'
// matrix products use OpenMP where bitsim is built with it, and then no more processes can be
// launched.
//
// It prints how the latencies of the topics and of the chain from the IMU to the motors compare.
// The real runs take as long as they say, and their numbers differ from run to run.
//
// Usage: stack_in_processes [--config <file>]
#include "stack_in_processes_config.h"
#include "stack_in_processes_tasks.h"

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/stack_context.h"
#include "bitsim/runtime/stack_launcher.h"
#include "bitsim/runtime/stack_report.h"
#include "bitsim/runtime/stack_simulation.h"

#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{

using bitsim::real_t;
using bitsim::runtime::StackContext;
using bitsim::runtime::StackLauncher;
using bitsim::runtime::StackReport;
using bitsim::runtime::StackRunnerOptions;
using bitsim::runtime::StackSimulation;
using bitsim::runtime::StackSimulationOptions;
using stack_in_processes::ExampleConfig;
using json = nlohmann::json;

const auto CONFIG_FILE = std::string("stack_in_processes.json");
const auto CHAIN = std::string("imu_to_motors");
// The topics that go from one process to the other
const auto CROSSING = std::vector<std::string>{"/imu", "/cmd_vel"};
const auto MEDIAN = 0.5;
const auto P95 = 0.95;

// What a run gives
struct RunResult
{
    std::string title;
    StackReport report;
};

RunResult show(const std::string &title, const StackReport &report,
               const std::filesystem::path &trace)
{
    report.write_trace(trace);
    std::cout << title << "\n\n"
              << report.summary() << "\nThe trace is in " << trace.string() << "\n\n";
    return {title, report};
}

StackReport run_in_processes(const json &stack, const ExampleConfig &config)
{
    StackRunnerOptions options;
    options.seed = config.seed;
    return StackLauncher::from_json(stack, {}, options).run(config.duration);
}

StackReport simulate(const json &stack, const ExampleConfig &config)
{
    return StackSimulation::from_json(stack, StackContext{},
                                      StackSimulationOptions{config.seed, true})
        .run(config.duration);
}

json over_mqtt(json stack, const std::string &broker)
{
    stack["transport"] = {{"type", "mqtt"}, {"broker", broker}};
    return stack;
}

// The stack with each task taking the times its jobs took in the report, in their order, and each
// topic between the processes the median of its latencies
json with_measurements(json stack, const StackReport &report)
{
    for (auto &task : stack.at("tasks"))
    {
        const auto &times = report.task(task.at("name").get<std::string>()).execution_times;
        if (!times.empty())
        {
            task["execution"] = json{{"samples", times}};
        }
    }
    for (const auto &name : CROSSING)
    {
        const auto latency = report.topic(name).latency_percentile(MEDIAN);
        // The two processes are on two cores
        stack["topics"].push_back({{"name", name}, {"latency", {{"other_core", latency}}}});
    }
    return stack;
}

// The stack with the task of the configuration crashing
json with_crash(json stack, const ExampleConfig &config)
{
    for (auto &task : stack.at("tasks"))
    {
        if (task.at("name") == config.crash_task)
        {
            task["crash_job"] = config.crash_job;
        }
    }
    return stack;
}

std::string row(const std::string &name, const std::string &title, real_t median, real_t p95,
                real_t max)
{
    std::ostringstream text;
    text << std::fixed << std::setprecision(3) << std::left << std::setw(16) << name
         << std::setw(32) << title << std::right << std::setw(8) << 1000.0 * median << std::setw(9)
         << 1000.0 * p95 << std::setw(9) << 1000.0 * max << '\n';
    return text.str();
}

std::string comparison(const std::vector<RunResult> &results)
{
    std::string text =
        "Latencies [ms]:\n\n"
        "                run                               median      95%      max\n";
    for (const auto &name : CROSSING)
    {
        for (const auto &result : results)
        {
            const auto &topic = result.report.topic(name);
            text += row(name, result.title, topic.latency_percentile(MEDIAN),
                        topic.latency_percentile(P95), topic.max_latency());
        }
    }
    for (const auto &result : results)
    {
        const auto &chain = result.report.chain(CHAIN);
        text += row(CHAIN, result.title, chain.latency_percentile(MEDIAN),
                    chain.latency_percentile(P95), chain.max_latency());
    }
    return text;
}

// Run 2, or why there is none: no broker answers, or bitsim was built without MQTT
std::optional<RunResult> run_over_mqtt(const json &stack, const ExampleConfig &config)
{
    const auto title = std::string("2. Processes, MQTT");
    try
    {
        return show(title, run_in_processes(over_mqtt(stack, config.broker), config),
                    config.mqtt_trace);
    }
    catch (const std::runtime_error &error)
    {
        std::cout << title << "\n\nNot run: " << error.what() << "\n\n";
        return std::nullopt;
    }
}

void run_with_crash(const json &stack, const ExampleConfig &config)
{
    std::cout << "3. Processes, " << config.crash_task << " crashes at job " << config.crash_job
              << "\n\n";
    try
    {
        run_in_processes(with_crash(stack, config), config);
        std::cout << "The run ended before that job\n\n";
    }
    catch (const std::runtime_error &error)
    {
        std::cout << "The launcher stopped the other process, and this program goes on. It threw:\n"
                  << error.what() << "\n\n";
    }
}

// The file given with --config, or the example's own; none for other arguments
std::optional<std::filesystem::path> config_file(int argc, char **argv)
{
    if (argc == 1)
    {
        return std::filesystem::path(CONFIG_FILE);
    }
    if (argc == 3 && std::string(argv[1]) == "--config")
    {
        return std::filesystem::path(argv[2]);
    }
    return std::nullopt;
}

} // namespace

int main(int argc, char **argv)
{
    const auto file = config_file(argc, argv);
    if (!file)
    {
        std::cerr << "Usage: stack_in_processes [--config <file>]" << std::endl;
        return 1;
    }
    // Before the processes start, which are copies of this program
    stack_in_processes::register_work_type();
    stack_in_processes::register_message_type();
    const auto config = ExampleConfig::read_from_file(*file);
    std::ifstream stream(config.stack);
    const auto stack = json::parse(stream);

    std::vector<RunResult> results;
    results.push_back(
        show("1. Processes, Unix sockets", run_in_processes(stack, config), config.sockets_trace));
    const auto measured = with_measurements(stack, results.back().report);
    if (const auto mqtt = run_over_mqtt(stack, config))
    {
        results.push_back(*mqtt);
    }
    run_with_crash(stack, config);
    results.push_back(
        show("4. Simulated, as measured in 1", simulate(measured, config), config.simulated_trace));
    std::cout << comparison(results);
    return 0;
}
