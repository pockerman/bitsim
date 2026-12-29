#include "bitsim/runtime/stack_launcher.h"
#include "bitsim/distributed/unix_socket_transport.h"
#include "bitsim/runtime/impl/launched_processes.h"
#include "bitsim/runtime/impl/merged_report.h"
#include "bitsim/runtime/impl/stack_chains.h"
#include "bitsim/runtime/impl/stack_process.h"
#include "bitsim/runtime/impl/stack_time.h"
#include "bitsim/runtime/impl/topic_use.h"
#include "bitsim/runtime/stack_file.h"
#include "bitsim/utils/concurrency/parallel.h"

#include <chrono>
#include <stdexcept>
#include <system_error>
#include <utility>
#include <vector>

#include <unistd.h>

namespace bitsim
{
namespace runtime
{

namespace
{

using json = nlohmann::json;
using std::chrono::nanoseconds;
using std::chrono::steady_clock;

// How far ahead the time 0 is when the processes are told it: enough to start their threads
constexpr auto START_AHEAD = std::chrono::milliseconds(200);

// How long after the run its processes may take to end: a job that was running is finished
constexpr auto END_TIMEOUT = std::chrono::seconds(5);

void check_duration(real_t duration)
{
    if (impl::to_time(duration) <= 0)
    {
        throw std::invalid_argument("StackLauncher: a run needs a positive duration");
    }
}

void check_options(const StackRunnerOptions &options)
{
    if (!options.process.empty())
    {
        throw std::invalid_argument("StackLauncher: it runs all the processes of the stack, not "
                                    "only " +
                                    options.process);
    }
}

// The names of the entries of a list of the stack
std::vector<std::string> names_in(const json &stack, const std::string &list)
{
    std::vector<std::string> names;
    for (const auto &entry : stack.at(list))
    {
        names.push_back(entry.at("name").get<std::string>());
    }
    return names;
}

std::vector<ChainConfig> chains_in(const json &stack)
{
    std::vector<ChainConfig> chains;
    if (stack.contains("chains"))
    {
        for (const auto &chain : stack.at("chains"))
        {
            chains.push_back(read_chain_config(chain));
        }
    }
    return chains;
}

// A name of this run's own on the transport, so that two runs do not hear each other: brokers are
// shared by computers, whose process numbers may be the same
std::string new_world()
{
    return "stack-" + std::to_string(getpid()) + "-" +
           std::to_string(std::chrono::system_clock::now().time_since_epoch().count());
}

// What each process sent, in one list
template <typename T> std::vector<T> read_all(const std::vector<json> &lists)
{
    std::vector<T> values;
    for (const auto &list : lists)
    {
        for (const auto &value : list)
        {
            values.push_back(T::from_json(value));
        }
    }
    return values;
}

// What a StackRunner of the whole stack checks when its tasks are set up
void check_uses(const std::vector<impl::TopicUse> &uses, const std::vector<ChainConfig> &chains)
{
    impl::check_topic_types(uses);
    for (const auto &chain : chains)
    {
        impl::check_chain_links(chain, uses);
    }
}

// Give every process the same time 0, a little ahead
void start(impl::LaunchedProcesses &processes, real_t duration,
           const std::vector<impl::TopicUse> &uses)
{
    const auto start = steady_clock::now() + START_AHEAD;
    processes.tell({{impl::said::START,
                     std::chrono::duration_cast<nanoseconds>(start.time_since_epoch()).count()},
                    {impl::said::DURATION, duration},
                    {impl::said::TOPICS, impl::crossing_topics(uses)}});
    processes.set_deadline(start + nanoseconds(impl::to_time(duration)) + END_TIMEOUT);
}

// A process that crashed leaves its socket in the world's directory, and the directory. There is
// none of the world with another transport
void remove_sockets(const std::string &world)
{
    std::error_code ignored;
    std::filesystem::remove_all(distributed::UnixSocketTransport::directory(world), ignored);
}

} // namespace

StackLauncher::StackLauncher(json stack, ContextMaker make_context,
                             const StackRunnerOptions &options)
    : stack_(std::move(stack)), make_context_(std::move(make_context)), options_(options)
{
    check_options(options);
}

StackReport StackLauncher::run(real_t duration) const
{
    check_duration(duration);
    impl::check_single_threaded();
    const auto world = new_world();
    try
    {
        auto report = run_in_(world, duration);
        remove_sockets(world);
        return report;
    }
    catch (...)
    {
        remove_sockets(world);
        throw;
    }
}

// Run the processes; all have ended when it returns or throws
StackReport StackLauncher::run_in_(const std::string &world, real_t duration) const
{
    const auto chains = chains_in(stack_);
    impl::LaunchedProcesses processes(impl::said::REPORT);
    launch_(processes, world);

    const auto uses = read_all<impl::TopicUse>(processes.gather(impl::said::READY));
    if (processes.interrupted())
    {
        processes.wait();
        throw std::runtime_error("StackLauncher: interrupted before the run started");
    }
    try
    {
        check_uses(uses, chains);
    }
    catch (const std::invalid_argument &)
    {
        // Each ends by itself, so that one with a robot can leave it as it should be left
        processes.stop();
        processes.wait();
        throw;
    }
    start(processes, duration, uses);

    std::vector<StackReport> reports;
    for (const auto &report : processes.gather(impl::said::REPORT))
    {
        reports.push_back(StackReport::from_json(report));
    }
    const auto events = read_all<impl::ChainEvent>(processes.gather(impl::said::CHAIN_EVENTS));
    processes.wait();
    auto report = impl::merged_report(reports, names_in(stack_, "tasks"));
    report.chains = impl::chain_stats(chains, events);
    return report;
}

void StackLauncher::launch_(impl::LaunchedProcesses &processes, const std::string &world) const
{
    uint_t index = 0;
    for (const auto &name : names_in(stack_, "processes"))
    {
        auto options = options_;
        options.process = name;
        options.seed = utils::concurrency::task_seed(options_.seed, index++);
        processes.launch(
            name, [&](impl::ProcessChannel &launcher)
            { return impl::StackProcess(launcher, stack_, world, options).run(make_context_); });
    }
}

} // namespace runtime
} // namespace bitsim
