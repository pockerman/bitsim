#ifndef BITSIM_EXAMPLES_STACK_IN_PROCESSES_CONFIG_H
#define BITSIM_EXAMPLES_STACK_IN_PROCESSES_CONFIG_H

// The configuration of stack_in_processes, as stack_in_processes.json gives it. Every value is
// checked as it is read.

#include "bitsim/bitsim_types.h"
#include "bitsim/utils/io/json_file_reader.h"

#include <filesystem>
#include <string>

namespace stack_in_processes
{

using bitsim::real_t;
using bitsim::uint_t;
using bitsim::utils::io::JSONFileReader;

// Everything in the configuration file. The stack file is found next to it
struct ExampleConfig
{
    ExampleConfig(const JSONFileReader &file, const std::filesystem::path &directory);

    // The configuration in the file at path
    static ExampleConfig read_from_file(const std::filesystem::path &path);

    uint_t seed;
    real_t duration; // [s] of each run
    std::filesystem::path stack;
    // the MQTT broker of run 2
    std::string broker;
    // the task whose process crashes in run 4, and at which of its jobs
    std::string crash_task;
    uint_t crash_job;
    // where the trace of each run goes
    std::filesystem::path sockets_trace;
    std::filesystem::path mqtt_trace;
    std::filesystem::path simulated_trace;
};

inline ExampleConfig::ExampleConfig(const JSONFileReader &file,
                                    const std::filesystem::path &directory)
    : seed(file.get_not_negative<uint_t>("seed")), duration(file.get_positive<real_t>("duration")),
      stack(directory / file.get("stack").get<std::string>()),
      broker(file.get("broker").get<std::string>()),
      crash_task(file.get("crash").at("task").get<std::string>()),
      crash_job(bitsim::utils::io::get_positive<uint_t>(file.get("crash"), "job")),
      sockets_trace(file.get("traces").at("sockets").get<std::string>()),
      mqtt_trace(file.get("traces").at("mqtt").get<std::string>()),
      simulated_trace(file.get("traces").at("simulated").get<std::string>())
{
}

inline ExampleConfig ExampleConfig::read_from_file(const std::filesystem::path &path)
{
    JSONFileReader file(path);
    file.open();
    return ExampleConfig(file, path.parent_path());
}

} // namespace stack_in_processes
#endif // BITSIM_EXAMPLES_STACK_IN_PROCESSES_CONFIG_H
