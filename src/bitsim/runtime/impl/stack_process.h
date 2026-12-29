#ifndef BITSIM_RUNTIME_IMPL_STACK_PROCESS_H
#define BITSIM_RUNTIME_IMPL_STACK_PROCESS_H

#include "bitsim/extern/nlohmann/json/json.hpp"
#include "bitsim/runtime/impl/process_channel.h"
#include "bitsim/runtime/stack_context.h"
#include "bitsim/runtime/stack_launcher.h"
#include "bitsim/runtime/stack_runner.h"

#include <boost/noncopyable.hpp>

#include <string>
#include <utility>

namespace bitsim
{
namespace runtime
{
namespace impl
{

// What the launcher and its processes tell each other: the keys of the values they send
namespace said
{
// from a process: its tasks are set up, and what they publish and read
inline const std::string READY = "ready";
// to all: the time 0, how long to run and the topics that cross
inline const std::string START = "start";
inline const std::string DURATION = "duration";
inline const std::string TOPICS = "topics";
// from a process, once its run has ended: the report, and what its chains are counted from
inline const std::string CHAIN_EVENTS = "chain_events";
inline const std::string REPORT = "report";
} // namespace said

///
/// @brief What a process that a StackLauncher started does: it runs the tasks of one of the stack's
/// processes
///
/// @details It sets the tasks up, tells the launcher what they publish and read, waits to be told
/// when to start, runs, and sends its report. Told to stop, it ends the run early.
///
class StackProcess : private boost::noncopyable
{
  public:
    ///
    /// @param launcher The channel to the launcher
    /// @param stack The whole stack, as a stack file has it
    /// @param world The name the stack's processes have in common on their transport
    /// @param options How to run, with the process to run
    ///
    StackProcess(ProcessChannel &launcher, const nlohmann::json &stack, std::string world,
                 const StackRunnerOptions &options);

    ///
    /// @brief Do it all; what is thrown goes to the launcher
    /// @return The exit code of the process
    ///
    int run(const StackLauncher::ContextMaker &make_context);

  private:
    void run_(const StackLauncher::ContextMaker &make_context);
    StackReport run_from_(StackRunner &runner, const nlohmann::json &order);

    ProcessChannel &launcher_;
    const nlohmann::json &stack_;
    std::string world_;
    StackRunnerOptions options_;
};

} // namespace impl
} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_IMPL_STACK_PROCESS_H
