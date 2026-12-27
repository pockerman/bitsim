// The same stack, simulated and run for real.
//
// An IMU driver, an estimator, a planner, a controller and a motor driver, in one stack file. The
// tasks compute for real. Three runs of the same file:
//
// 1. Simulated, with the execution times guessed in the file.
// 2. Run for real, by a StackRunner, on threads of this computer, which measures how long each job
//    took.
// 3. Simulated again, with the execution times measured in run 2.
//
// It prints how the tasks' execution and response times and the latency from the IMU to the motors
// compare. The real run takes as long as it says, and its numbers differ from run to run.
//
// Usage: simulated_and_real [--config <file>]
#include "simulated_and_real_config.h"
#include "simulated_and_real_tasks.h"

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/stack_context.h"
#include "bitsim/runtime/stack_report.h"
#include "bitsim/runtime/stack_runner.h"
#include "bitsim/runtime/stack_simulation.h"

#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

namespace
{

using bitsim::real_t;
using bitsim::runtime::StackContext;
using bitsim::runtime::StackReport;
using bitsim::runtime::StackRunner;
using bitsim::runtime::StackRunnerOptions;
using bitsim::runtime::StackSimulation;
using bitsim::runtime::StackSimulationOptions;
using simulated_and_real::ExampleConfig;
using json = nlohmann::json;

const auto CONFIG_FILE = std::string("simulated_and_real.json");
const auto CHAIN = std::string("imu_to_motors");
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

StackReport simulate(const json &stack, const ExampleConfig &config)
{
    return StackSimulation::from_json(stack, StackContext{},
                                      StackSimulationOptions{config.seed, true})
        .run(config.duration);
}

StackReport run_for_real(const json &stack, const ExampleConfig &config)
{
    StackRunnerOptions options;
    options.seed = config.seed;
    return StackRunner::from_json(stack, StackContext{}, options)->run(config.duration);
}

// The stack with each task taking the times its jobs took in the report, in their order
json with_measured_times(json stack, const StackReport &report)
{
    for (auto &task : stack.at("tasks"))
    {
        const auto &times = report.task(task.at("name").get<std::string>()).execution_times;
        if (!times.empty())
        {
            task["execution"] = json{{"samples", times}};
        }
    }
    return stack;
}

std::string comparison(const std::vector<RunResult> &results)
{
    std::ostringstream text;
    text << "The three runs [ms]:\n\n"
            "task            run                             execution: mean"
            "   response: median     p95     max\n"
         << std::fixed << std::setprecision(3);
    for (const auto &task : results.front().report.tasks)
    {
        for (const auto &result : results)
        {
            const auto &stats = result.report.task(task.name);
            text << std::left << std::setw(16) << task.name << std::setw(32) << result.title
                 << std::right << std::setw(15) << 1000.0 * stats.mean_execution() << std::setw(19)
                 << 1000.0 * stats.response_percentile(MEDIAN) << std::setw(8)
                 << 1000.0 * stats.response_percentile(P95) << std::setw(8)
                 << 1000.0 * stats.max_response() << '\n';
        }
    }
    text << "\nchain " << CHAIN << "             latency: median     p95     max   age: median\n";
    for (const auto &result : results)
    {
        const auto &chain = result.report.chain(CHAIN);
        text << std::left << std::setw(32) << result.title << std::right << std::setw(15)
             << 1000.0 * chain.latency_percentile(MEDIAN) << std::setw(8)
             << 1000.0 * chain.latency_percentile(P95) << std::setw(8)
             << 1000.0 * chain.max_latency() << std::setw(14)
             << 1000.0 * chain.age_percentile(MEDIAN) << '\n';
    }
    return text.str();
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
        std::cerr << "Usage: simulated_and_real [--config <file>]" << std::endl;
        return 1;
    }
    simulated_and_real::register_work_type();
    const auto config = ExampleConfig::read_from_file(*file);
    std::ifstream stream(config.stack);
    const auto stack = json::parse(stream);

    std::vector<RunResult> results;
    results.push_back(
        show("1. Simulated, guessed times", simulate(stack, config), config.guessed_trace));
    results.push_back(show("2. Run for real", run_for_real(stack, config), config.real_trace));
    const auto measured = with_measured_times(stack, results.back().report);
    results.push_back(
        show("3. Simulated, measured times", simulate(measured, config), config.measured_trace));
    std::cout << comparison(results);
    return 0;
}
