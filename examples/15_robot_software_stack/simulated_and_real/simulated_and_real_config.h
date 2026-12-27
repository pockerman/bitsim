#ifndef BITSIM_EXAMPLES_SIMULATED_AND_REAL_CONFIG_H
#define BITSIM_EXAMPLES_SIMULATED_AND_REAL_CONFIG_H

// The configuration of simulated_and_real, as simulated_and_real.json gives it. Every value is
// checked as it is read.

#include "bitsim/bitsim_types.h"
#include "bitsim/utils/io/json_file_reader.h"

#include <filesystem>
#include <string>

namespace simulated_and_real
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
    // where the trace of each run goes
    std::filesystem::path guessed_trace;
    std::filesystem::path real_trace;
    std::filesystem::path measured_trace;
};

inline ExampleConfig::ExampleConfig(const JSONFileReader &file,
                                    const std::filesystem::path &directory)
    : seed(file.get_not_negative<uint_t>("seed")), duration(file.get_positive<real_t>("duration")),
      stack(directory / file.get("stack").get<std::string>()),
      guessed_trace(file.get("traces").at("guessed").get<std::string>()),
      real_trace(file.get("traces").at("real").get<std::string>()),
      measured_trace(file.get("traces").at("measured").get<std::string>())
{
}

inline ExampleConfig ExampleConfig::read_from_file(const std::filesystem::path &path)
{
    JSONFileReader file(path);
    file.open();
    return ExampleConfig(file, path.parent_path());
}

} // namespace simulated_and_real
#endif // BITSIM_EXAMPLES_SIMULATED_AND_REAL_CONFIG_H
