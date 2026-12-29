#ifndef BITSIM_RUNTIME_STACK_RUNNER_H
#define BITSIM_RUNTIME_STACK_RUNNER_H

#include "bitsim/bitsim_types.h"
#include "bitsim/distributed/transport.h"
#include "bitsim/extern/nlohmann/json/json.hpp"
#include "bitsim/runtime/chain_config.h"
#include "bitsim/runtime/core_config.h"
#include "bitsim/runtime/process_config.h"
#include "bitsim/runtime/stack_context.h"
#include "bitsim/runtime/stack_report.h"
#include "bitsim/runtime/task_base.h"
#include "bitsim/runtime/task_config.h"
#include "bitsim/runtime/topic_config.h"

#include <boost/noncopyable.hpp>

#include <chrono>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace bitsim
{
namespace runtime
{

namespace impl
{
class StackProcess;
struct ChainEvent;
struct TopicUse;
} // namespace impl

///
/// @ingroup bitsim_runtime
/// @brief How a StackRunner runs
///
struct StackRunnerOptions
{
    /// @brief The seed of the execution times it emulates
    uint_t seed{42};

    /// @brief Keep a trace of every event; without it only the statistics are kept
    bool trace{true};

    /// @brief Keep a task's thread computing, after its code, until the job has used the time its
    /// execution time model gives. For stand-in tasks, whose code takes less time than the real
    /// one will. A task without code always does
    bool emulate_execution{false};

    /// @brief Give the threads the CPUs, policies, priorities and nice values of the stack. Then
    /// every core with a process needs a CoreConfig::cpu, and the user the rights: a run that
    /// cannot apply them all does not start. Without it the operating system runs the threads where
    /// it likes, with the policy this program has
    bool apply_scheduling{false};

    /// @brief The one process of the stack to run, the others being run by other programs; empty to
    /// run them all here. The tasks of the others are checked and left out. See
    /// StackRunner::connect()
    std::string process{};
};

///
/// @ingroup bitsim_runtime
/// @brief Runs a stack for real: the tasks of a StackSimulation, unchanged, on threads and in real
/// time
///
/// @details The stack is described as for a StackSimulation, in C++ or by the same stack file, and
/// the report is the same, so a real and a simulated run can be compared. A job's code runs when
/// the job gets its thread, for as long as it takes; what it publishes leaves when it finishes.
///
/// All the processes of the stack run in this program. Each runs its tasks by its Executor: on a
/// thread per task, or on one thread, in the order their jobs were released. A thread sleeps until
/// a job is released; a job released while its thread is busy waits for it.
///
/// What a StackSimulation models and here is real:
/// - **execution times** are measured, as the time the job had the CPU: TaskStats::execution_times.
///   The model of a TaskConfig is used only to emulate, see StackRunnerOptions;
/// - **topics** are queues in memory: their depth is kept, their latencies and losses are not used;
/// - **clocks**: the processes share the computer's steady clock, which is 0 when the run starts,
/// so
///   the offset, drift and jitter of a ClockConfig are not used. A task can still correct its
///   process's clock, for that process alone;
/// - **scheduling** is the operating system's. With StackRunnerOptions::apply_scheduling it gives
///   the threads the CPUs, policies, priorities and nice values of the stack; the ROUND_ROBIN slice
///   and the settings of the NORMAL policy in a CoreConfig stay the kernel's own. Without, it runs
///   them on any CPU, and the report's cores are the stack's, not those the threads ran on: the
///   load of one, the CPU time of its tasks, can then pass 1. A core's context switches are those
///   the system counted for its threads, and a trace has no preemptions.
///
/// Linux keeps real-time threads from taking a CPU whole: by default they get 0.95 s of each
/// second.
///
/// Each thread is named after its task, or its process if that is SINGLE_THREADED, for top -H.
///
/// A task's code runs on its thread, at the same time as the others': tasks that share something
/// other than topics must protect it.
///
/// **One process of the stack.** With StackRunnerOptions::process it runs that process's tasks, and
/// connect() joins its topics to those of the other processes, each run by a StackRunner of its own
/// in another program. Inside the process a message stays a pointer; between two it goes over the
/// transport, as the MessageRegistry writes it. One more thread, with the highest priority of the
/// process's, receives the messages. Then:
/// - Message::sequence, and TopicStats::n_published, count the messages of one process on a topic;
/// - TopicStats::n_lost counts the messages missing between those that arrived, for each
///   subscriber. The last ones of a run, with none after them, are not noticed;
/// - TopicStats::latencies has the real latencies, from leaving one process to arriving in the
///   other. The processes must start together, see run();
/// - the report has the process's own tasks and topics, and no chains: a chain that crosses
///   processes cannot be counted in one of them.
///
/// A StackLauncher does all this: it starts every process of a stack, and gives one report.
///
class StackRunner : private boost::noncopyable
{
  public:
    explicit StackRunner(const StackRunnerOptions &options = {});
    ~StackRunner();

    ///
    /// @brief The stack a JSON object describes, as StackSimulation::from_json() reads it. Its
    /// "plant_step" is not used: the robot is real
    /// @throws std::invalid_argument for a context with a plant, or a stack that is "ideal"; or as
    /// StackSimulation::from_json()
    ///
    static std::unique_ptr<StackRunner> from_json(const nlohmann::json &stack,
                                                  const StackContext &context,
                                                  const StackRunnerOptions &options);

    ///
    /// @brief The stack the JSON file describes, as from_json()
    /// @throws as StackSimulation::from_file()
    ///
    static std::unique_ptr<StackRunner> from_file(const std::filesystem::path &file,
                                                  const StackContext &context,
                                                  const StackRunnerOptions &options);

    ///
    /// @brief Add to the stack, as the methods of StackSimulation of the same names
    /// @throws as they do
    ///
    StackRunner &add_core(const CoreConfig &config);
    StackRunner &add_cores(const std::vector<std::string> &names);
    StackRunner &add_process(const ProcessConfig &config);
    StackRunner &add_topic(const TopicConfig &config);
    StackRunner &add_task(const TaskConfig &config, std::shared_ptr<TaskBase> code = nullptr);
    StackRunner &add_chain(const ChainConfig &config);

    ///
    /// @brief Join the process it runs to the others of the stack, before run()
    /// @param transport What the stack's processes, and nothing else, publish to
    /// @param topics The topics with a publisher and a subscriber in different processes. Those the
    /// process does not use are ignored, so every process can be given the same
    /// @throws std::invalid_argument for no transport
    /// @throws std::logic_error without StackRunnerOptions::process, or if it ran already
    ///
    StackRunner &connect(std::unique_ptr<distributed::Transport> transport,
                         const std::vector<std::string> &topics);

    ///
    /// @brief Set up the tasks, run them for duration seconds, and report. It returns when the jobs
    /// that were running at the end have finished; jobs still waiting then are not started. A
    /// runner runs once
    /// @throws std::invalid_argument for a duration that is not positive, or as
    /// StackSimulation::run_until()
    /// @throws std::logic_error if it ran already
    /// @throws std::invalid_argument, when it applies the scheduling, for a core with a process
    /// that has no CPU, that of another core, or one this program may not run on
    /// @throws std::runtime_error, when it applies the scheduling, if the operating system does not
    /// allow it. Both are checked before the tasks are set up
    /// @throws std::invalid_argument for a StackRunnerOptions::process the stack does not have, or
    /// for a topic of connect() whose type of message the MessageRegistry does not have
    /// @throws std::invalid_argument when a message arrives that is not one of the stack's, or is
    /// of another type than its topic's here; or what the transport throws. Both end the run
    /// @throws what a task's code throws, once every thread has stopped
    ///
    StackReport run(real_t duration);

    ///
    /// @brief run(), with the time 0 at start: the same for every process of a stack, and far
    /// enough ahead for all of them to set up their tasks
    /// @throws as run(), and std::runtime_error if start had passed before the tasks were ready
    ///
    StackReport run(real_t duration, std::chrono::steady_clock::time_point start);

    ///
    /// @brief End the run now: from another thread, or from a task. A run that has not started yet
    /// ends as it starts
    ///
    void stop();

    ///
    /// @brief The code of a task, as StackSimulation::task()
    /// @throws std::out_of_range for a task the stack does not have
    ///
    std::shared_ptr<TaskBase> task(const std::string &name) const;

    ///
    /// @brief The code of a task, as task(), of the type T; none if it is not a T
    /// @throws as task()
    ///
    template <typename T> std::shared_ptr<T> task(const std::string &name) const
    {
        return std::dynamic_pointer_cast<T>(task(name));
    }

  private:
    // A process of a StackLauncher, which sets the tasks up before it knows when the run starts
    friend class impl::StackProcess;
    void set_up_();
    std::vector<impl::TopicUse> topic_uses_() const;
    const std::vector<impl::ChainEvent> &chain_events_() const;

    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_STACK_RUNNER_H
