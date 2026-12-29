#ifndef BITSIM_RUNTIME_STACK_LAUNCHER_H
#define BITSIM_RUNTIME_STACK_LAUNCHER_H

#include "bitsim/bitsim_types.h"
#include "bitsim/extern/nlohmann/json/json.hpp"
#include "bitsim/runtime/stack_context.h"
#include "bitsim/runtime/stack_report.h"
#include "bitsim/runtime/stack_runner.h"

#include <filesystem>
#include <functional>
#include <string>

namespace bitsim
{
namespace runtime
{

namespace impl
{
class LaunchedProcesses;
} // namespace impl

///
/// @ingroup bitsim_runtime
/// @brief Runs a stack for real, each of its processes as one of the operating system: a crash
/// ends one process, and nothing is shared but messages
///
/// @details It reads a stack file, starts a process for each of the file's, in which a StackRunner
/// runs that process's tasks, and gives one report. The topics that cross processes go over the
/// "transport" of the stack file, MQTT if it names none, and their types need to be in the
/// MessageRegistry; inside a process a message stays a pointer. What is real of a StackRunner is
/// real here, and the latencies of these topics too.
///
/// @code
/// register_my_types();
/// const auto launcher = StackLauncher::from_file("stack.json", make_context);
/// const auto report = launcher.run(10.0);
/// @endcode
///
/// - **The processes are copies of this program**, made with fork() when run() is called. They have
///   the task and message types it registered. The program must have no other threads then. An MQTT
///   client starts some, and so do the matrix products of a build with OpenMP, as one with Chrono
///   is: launch a stack before simulating one in the same program.
/// - **The robot is made in the process that uses it.** The function that makes a context is
///   called in each process, with its name: give the drivers the robot, and the others nothing.
///   What the tasks keep is in their processes too, and is gone when run() returns: the report, and
///   the files they write, are what is left.
/// - **They start together**: once every process has set up its tasks, each gets the same time 0.
/// - **One report**, as a StackRunner's of the whole stack, with the trace in the order things
///   happened and chains across processes. TopicStats::n_lost counts the messages lost between two
///   processes, but for the last of a run, which no later one shows to be missing.
/// - **When a process fails**, by an exception or a crash, the others are stopped and run() throws,
///   saying which and why. One that has not ended 5 s after the run, or after it was told to stop,
///   is killed. If this program ends, so do its processes.
/// - **Ctrl-C** during a run ends it early, with a report; the program goes on.
///
class StackLauncher
{
  public:
    ///
    /// @brief Makes the objects a process of the stack runs with, from the process's name
    ///
    using ContextMaker = std::function<StackContext(const std::string &process)>;

    ///
    /// @brief The stack a JSON object describes, as StackRunner::from_json() reads it
    /// @param stack The stack
    /// @param make_context Makes the context of each process; none for a stack that needs none
    /// @param options How each process runs, but for the process, which is each in turn. Each draws
    /// from a seed of its own, made from the one given
    /// @throws std::invalid_argument as StackRunner::from_json(), or for options that name a
    /// process
    ///
    static StackLauncher from_json(const nlohmann::json &stack, ContextMaker make_context = {},
                                   const StackRunnerOptions &options = {});

    ///
    /// @brief The stack the JSON file describes, as from_json()
    /// @throws as StackRunner::from_file()
    ///
    static StackLauncher from_file(const std::filesystem::path &file,
                                   ContextMaker make_context = {},
                                   const StackRunnerOptions &options = {});

    ///
    /// @brief Start the processes, run them for duration seconds, and report. Each call starts new
    /// ones
    /// @throws std::invalid_argument for a duration that is not positive; or, once the tasks are
    /// set up, for two that use a topic with different types of message, or a chain that cannot be
    /// followed
    /// @throws std::logic_error if the program has more than one thread
    /// @throws std::runtime_error if a process fails, with what it threw or what ended it; or if
    /// Ctrl-C came before the run started
    ///
    StackReport run(real_t duration) const;

  private:
    StackLauncher(nlohmann::json stack, ContextMaker make_context,
                  const StackRunnerOptions &options);

    StackReport run_in_(const std::string &world, real_t duration) const;
    void launch_(impl::LaunchedProcesses &processes, const std::string &world) const;

    nlohmann::json stack_;
    ContextMaker make_context_;
    StackRunnerOptions options_;
};

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_STACK_LAUNCHER_H
