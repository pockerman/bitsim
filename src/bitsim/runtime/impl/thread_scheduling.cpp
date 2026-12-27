#include "bitsim/runtime/impl/thread_scheduling.h"

#include <array>
#include <cerrno>
#include <exception>
#include <map>
#include <stdexcept>
#include <system_error>
#include <thread>

#include <pthread.h>
#include <sched.h>
#include <sys/resource.h>

namespace bitsim
{
namespace runtime
{
namespace impl
{

namespace
{

// Linux keeps 16 bytes for a thread's name, the last a 0
constexpr uint_t MAX_THREAD_NAME = 15;

// For sched_setaffinity(), sched_setscheduler() and setpriority(): on Linux, the calling thread
constexpr int CALLING_THREAD = 0;

// Linux's policies, in the order of SchedulingPolicy
constexpr std::array<int, 3> LINUX_POLICIES{SCHED_FIFO, SCHED_RR, SCHED_OTHER};

[[noreturn]] void refuse(const ThreadScheduling &scheduling, const std::string &what,
                         const std::string &needs)
{
    const auto reason = std::generic_category().message(errno);
    throw std::runtime_error("StackRunner: cannot give the threads of process " +
                             scheduling.process + " " + what + ": " + reason + ". " + needs);
}

// The CPUs this program may run on
cpu_set_t allowed_cpus()
{
    cpu_set_t cpus;
    CPU_ZERO(&cpus);
    if (sched_getaffinity(CALLING_THREAD, sizeof(cpus), &cpus) != 0)
    {
        throw std::runtime_error("StackRunner: cannot read which CPUs this program may run on: " +
                                 std::generic_category().message(errno));
    }
    return cpus;
}

// Check the CPU of a core that has a process; used are those of the cores before it, by CPU
void check_cpu(const CoreConfig &core, const cpu_set_t &allowed,
               const std::map<uint_t, std::string> &used)
{
    const auto fail = [&](const std::string &what)
    { throw std::invalid_argument("StackRunner: core " + core.name + " " + what); };
    if (!core.cpu)
    {
        fail("has no \"cpu\", which applying the stack's scheduling needs");
    }
    if (*core.cpu >= CPU_SETSIZE || !CPU_ISSET(*core.cpu, &allowed))
    {
        fail("is CPU " + std::to_string(*core.cpu) + ", which this program may not run on");
    }
    const auto found = used.find(*core.cpu);
    if (found != used.end() && found->second != core.name)
    {
        fail("is CPU " + std::to_string(*core.cpu) + ", as core " + found->second + " is");
    }
}

void set_cpu(const ThreadScheduling &scheduling)
{
    cpu_set_t cpus;
    CPU_ZERO(&cpus);
    CPU_SET(scheduling.cpu, &cpus);
    if (sched_setaffinity(CALLING_THREAD, sizeof(cpus), &cpus) != 0)
    {
        refuse(scheduling, "CPU " + std::to_string(scheduling.cpu), "It needs a CPU it may run on");
    }
}

void set_policy(const ThreadScheduling &scheduling)
{
    const bool real_time = is_real_time(scheduling.policy);
    sched_param parameters{};
    parameters.sched_priority = real_time ? static_cast<int>(scheduling.priority) : 0;
    const int policy = LINUX_POLICIES.at(static_cast<uint_t>(scheduling.policy));
    if (sched_setscheduler(CALLING_THREAD, policy, &parameters) != 0)
    {
        refuse(scheduling,
               real_time ? "the real-time priority " + std::to_string(scheduling.priority)
                         : "the normal policy",
               "It needs a limit of real-time priorities, RLIMIT_RTPRIO (ulimit -r), of at least "
               "that: an rtprio line for this user in /etc/security/limits.d, and a new login");
    }
}

void set_nice(const ThreadScheduling &scheduling)
{
    if (setpriority(PRIO_PROCESS, CALLING_THREAD, static_cast<int>(scheduling.nice)) != 0)
    {
        refuse(scheduling, "the nice value " + std::to_string(scheduling.nice),
               "A value below the program's own needs a limit, RLIMIT_NICE (ulimit -e), of at "
               "least " +
                   std::to_string(MAX_NICE + 1 - scheduling.nice) +
                   ": a nice line for this user in /etc/security/limits.d, and a new login");
    }
}

} // namespace

ThreadScheduling::ThreadScheduling(const Thread &thread, const Process &process, const Core &core)
    : process(process.config.name), cpu(core.config.cpu.value()), policy(thread.policy),
      priority(thread.priority), nice(process.config.nice)
{
}

std::vector<ThreadScheduling> read_scheduling(const std::vector<Thread> &threads,
                                              const std::vector<Process> &processes,
                                              const std::vector<Core> &cores)
{
    const auto allowed = allowed_cpus();
    std::map<uint_t, std::string> used;
    for (const auto &process : processes)
    {
        const auto &core = element(cores, process.core).config;
        check_cpu(core, allowed, used);
        used.emplace(*core.cpu, core.name);
    }
    std::vector<ThreadScheduling> schedulings;
    for (const auto &thread : threads)
    {
        schedulings.emplace_back(thread, element(processes, thread.process),
                                 element(cores, thread.core));
    }
    return schedulings;
}

void apply_scheduling(const ThreadScheduling &scheduling)
{
    set_cpu(scheduling);
    set_policy(scheduling);
    if (!is_real_time(scheduling.policy))
    {
        set_nice(scheduling);
    }
}

void check_scheduling_allowed(const std::vector<ThreadScheduling> &schedulings)
{
    for (const auto &scheduling : schedulings)
    {
        std::exception_ptr error;
        std::thread probe(
            [&]
            {
                try
                {
                    apply_scheduling(scheduling);
                }
                catch (...)
                {
                    error = std::current_exception();
                }
            });
        probe.join();
        if (error)
        {
            std::rethrow_exception(error);
        }
    }
}

void name_thread(const std::string &name)
{
    // It only helps to read top and the debugger: a name that cannot be set is no error
    pthread_setname_np(pthread_self(), name.substr(0, MAX_THREAD_NAME).c_str());
}

} // namespace impl
} // namespace runtime
} // namespace bitsim
